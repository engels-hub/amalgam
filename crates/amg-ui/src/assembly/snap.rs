//! Joint-origin snap picking for the Joint and Joint Origin dialogs (S06 §7, ASM-11).
//!
//! Hovering a face, edge or vertex lists its keypoints ([`amg_features::assembly::keypoints`]:
//! vertex, edge start / middle / end, circle centre, face centre, axis start / middle / end)
//! in the same frame the hover answer arrives, and marks the one the cursor snaps to:
//!
//! - a **point** keypoint (vertex, edge ends and middle, axis ends) wins when it is within
//!   [`KEYPOINT_SNAP_PT`] of the cursor (the nearest one);
//! - otherwise the **centre** keypoint (circle centre, face centre, axis middle) is taken, as
//!   Fusion offers the centre of a hovered circular edge or face;
//! - otherwise the nearest keypoint.
//!
//! A click picks again at the click position and keeps the chosen keypoint as a [`Snap`].

use amg_core::{Point3, Transform};
use amg_doc::{EntityRef, OccPath};
use amg_features::assembly::{AxisPos, JointOrigin, OriginAt, keypoints};
use amg_render::{DepthMode, LineStyle, OverlayList, PointStyle};

use crate::app::CmdEnv;
use crate::input::CameraView;
use crate::pick::{PickHitUi, PickMode, PickTarget, PickTicket};
use crate::select::{EntityFilter, SelItem};
use crate::tool::ToolCx;

/// A point keypoint within this distance of the cursor (points) wins over the centre.
pub const KEYPOINT_SNAP_PT: f32 = 10.0;

/// What the snap tools pick: faces, edges, vertices, construction geometry.
pub const SNAP_FILTER: EntityFilter = EntityFilter::FACE
    .union(EntityFilter::EDGE)
    .union(EntityFilter::VERTEX)
    .union(EntityFilter::CONSTRUCTION);

/// Colours (linear RGBA).
const KEYPOINT_COLOR: [f32; 4] = [0.95, 0.95, 0.95, 1.0];
const CHOSEN_COLOR: [f32; 4] = [1.0, 0.62, 0.05, 1.0];

/// A picked joint origin: the keypoint on the geometry of the occurrence `path` (from the
/// root), without alignment.
#[derive(Clone, Debug, PartialEq)]
pub struct Snap {
    /// Occurrence path from the root to the occurrence whose geometry was picked (empty:
    /// the root component).
    pub path: OccPath,
    /// The keypoint.
    pub at: OriginAt,
    /// Its frame in world space, when it was picked.
    pub frame: Transform,
}

impl Snap {
    /// The origin on the root's terms (path from the root), with no alignment.
    pub fn origin(&self) -> JointOrigin {
        JointOrigin::new(self.path.clone(), self.at.clone())
    }
}

/// The keypoints of one hovered entity.
#[derive(Clone, Debug, PartialEq)]
struct Hovered {
    target: PickTarget,
    path: OccPath,
    entity: EntityRef,
    keypoints: Vec<(OriginAt, Transform)>,
}

/// Whether a keypoint is a centre (taken by default) rather than a point on the geometry.
fn is_centre(at: &OriginAt) -> bool {
    matches!(
        at,
        OriginAt::CircleCenter(_)
            | OriginAt::FaceCenter(_)
            | OriginAt::AxisPoint {
                at: AxisPos::Mid,
                ..
            }
            | OriginAt::Construction(_)
            | OriginAt::ComponentOrigin
    )
}

/// The keypoint the cursor at `cursor` snaps to (see the module docs), as an index into
/// `kps`. `None` if there are none.
pub fn choose_keypoint(
    kps: &[(OriginAt, Transform)],
    cursor: egui::Pos2,
    cam: &CameraView,
) -> Option<usize> {
    let dist = |f: &Transform| {
        cam.project(f.translation)
            .map_or(f32::INFINITY, |p| p.distance(cursor))
    };
    let nearest = |centres: bool| {
        kps.iter()
            .enumerate()
            .filter(|(_, (at, _))| is_centre(at) == centres)
            .map(|(i, (_, f))| (i, dist(f)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    };
    if let Some((i, d)) = nearest(false)
        && d <= KEYPOINT_SNAP_PT
    {
        return Some(i);
    }
    if let Some((i, _)) = nearest(true) {
        return Some(i);
    }
    nearest(false).map(|(i, _)| i)
}

/// The occurrence path (from the root) and document entity of a picked target.
fn picked(env: &CmdEnv<'_>, item: &SelItem) -> Option<(OccPath, EntityRef)> {
    match item.target {
        PickTarget::Body {
            instance,
            sub: Some(_),
            ..
        } => {
            let path = env.instance_paths.get(instance as usize)?.clone();
            Some((path, item.entity.clone()))
        }
        PickTarget::Construction(_) | PickTarget::Origin(_) => {
            Some((Vec::new(), item.entity.clone()))
        }
        _ => None,
    }
}

/// Hover keypoints and click picks of one snap selection (see the module docs).
#[derive(Debug, Default)]
pub struct SnapPicker {
    hovered: Option<Hovered>,
    /// Index into the hovered keypoints the cursor snaps to.
    chosen: Option<usize>,
    /// Cursor position of the hover answer.
    cursor: Option<egui::Pos2>,
    click: Option<(PickTicket, egui::Pos2)>,
    /// Number of keypoint lists computed (tests: hover latency).
    computed: u64,
}

impl SnapPicker {
    /// The hovered entity's keypoints (world frames), in [`keypoints`] order.
    pub fn keypoints(&self) -> &[(OriginAt, Transform)] {
        self.hovered.as_ref().map_or(&[], |h| &h.keypoints)
    }

    /// The keypoint the cursor snaps to now.
    pub fn chosen(&self) -> Option<&(OriginAt, Transform)> {
        self.keypoints().get(self.chosen?)
    }

    /// The hovered pick target the keypoints belong to.
    pub fn hovered_target(&self) -> Option<PickTarget> {
        self.hovered.as_ref().map(|h| h.target)
    }

    /// How many keypoint lists were computed so far.
    pub fn computed(&self) -> u64 {
        self.computed
    }

    /// Drops the hover state (the tool is not picking).
    pub fn clear(&mut self) {
        self.hovered = None;
        self.chosen = None;
        self.click = None;
    }

    /// Follows the newest hover answer: recomputes the keypoints when the hovered entity
    /// changed and re-chooses the snapped one for the cursor. Returns true if anything shown
    /// changed.
    pub fn update_hover(&mut self, cx: &ToolCx<'_>) -> bool {
        let env = cx.env();
        let hover = cx.hover().and_then(|h| {
            let (path, entity) = picked(&env, &h.item)?;
            Some((h.item.target, path, entity, h.at))
        });
        let Some((target, path, entity, at)) = hover else {
            let changed = self.hovered.is_some();
            self.hovered = None;
            self.chosen = None;
            return changed;
        };
        let mut changed = false;
        let same = self
            .hovered
            .as_ref()
            .is_some_and(|h| h.target == target && h.path == path && h.entity == entity);
        if !same {
            let _span = tracing::debug_span!("amg_ui.assembly.keypoints").entered();
            let keypoints = keypoints(env.design, env.evaluated, &path, &entity);
            self.computed += 1;
            self.hovered = Some(Hovered {
                target,
                path,
                entity,
                keypoints,
            });
            changed = true;
        }
        let chosen = match (cx.camera(), self.hovered.as_ref()) {
            (Some(cam), Some(h)) => choose_keypoint(&h.keypoints, at, cam),
            _ => None,
        };
        if chosen != self.chosen || self.cursor != Some(at) {
            changed = true;
        }
        self.chosen = chosen;
        self.cursor = Some(at);
        changed
    }

    /// Starts a click pick at `pos`.
    pub fn click(&mut self, cx: &mut ToolCx<'_>, pos: egui::Pos2) {
        let t = cx.pick_point(pos, PickMode::Nearest);
        self.click = Some((t, pos));
    }

    /// The snap of a finished click pick (once), or `None` while it runs or when the click
    /// hit nothing with keypoints.
    pub fn poll_click(&mut self, cx: &mut ToolCx<'_>) -> Option<Option<Snap>> {
        let (t, pos) = self.click?;
        let hits = cx.poll_pick(t)?;
        self.click = None;
        Some(self.snap_of_hits(cx, &hits, pos))
    }

    fn snap_of_hits(
        &mut self,
        cx: &ToolCx<'_>,
        hits: &[PickHitUi],
        pos: egui::Pos2,
    ) -> Option<Snap> {
        let env = cx.env();
        let cam = cx.camera()?;
        hits.iter().find_map(|h| {
            let item = cx.item_for(h.target)?;
            let (path, entity) = picked(&env, &item)?;
            let kps = keypoints(env.design, env.evaluated, &path, &entity);
            let i = choose_keypoint(&kps, pos, cam)?;
            let (at, frame) = kps.into_iter().nth(i)?;
            Some(Snap { path, at, frame })
        })
    }

    /// The hovered keypoints as points, the snapped one larger with its frame.
    pub fn draw(&self, out: &mut OverlayList) {
        let Some(h) = &self.hovered else { return };
        let pts: Vec<Point3> = h.keypoints.iter().map(|(_, f)| f.translation).collect();
        out.points(
            &pts,
            PointStyle {
                size_px: 7.0,
                color: KEYPOINT_COLOR,
                depth: DepthMode::AlwaysOnTop,
            },
            None,
        );
        if let Some((_, f)) = self.chosen() {
            out.points(
                &[f.translation],
                PointStyle {
                    size_px: 11.0,
                    color: CHOSEN_COLOR,
                    depth: DepthMode::AlwaysOnTop,
                },
                None,
            );
            out.triad(f, 40.0, None);
        }
    }
}

/// Draws a picked origin: a ring about its z and its triad.
pub fn draw_snap(out: &mut OverlayList, frame: &Transform) {
    out.ring(
        frame.translation,
        amg_core::Dir3::new_unchecked(frame.matrix3.z_axis.normalize()),
        10.0,
        LineStyle {
            width_px: 2.0,
            color: CHOSEN_COLOR,
            dash: None,
            depth: DepthMode::AlwaysOnTop,
        },
        None,
    );
    out.triad(frame, 32.0, None);
}
