//! Joint glyphs in the viewport (S06 §7, ASM-11; RND-07 overlays).
//!
//! Every joint with an evaluated assembly item shows one glyph at its origin (the "to" frame
//! A, where both sides meet): a dot plus a pictogram of its type drawn from constant-size
//! RND-07 primitives, so it reads the same at any zoom:
//!
//! | type | pictogram |
//! |---|---|
//! | rigid | a small square ring (locked) |
//! | revolute | a ring about the motion axis |
//! | slider | arrows both ways along the motion axis |
//! | cylindrical | ring + arrows along the motion axis |
//! | pin-slot | ring about the motion axis + arrows along the slide axis |
//! | planar | ring about the motion axis + arrows along both in-plane axes |
//! | ball | three rings |
//!
//! The sprite path of RND-07 (icon atlas images) is not reachable from `amg-ui`'s scene
//! adapter, so the type pictogram is vector-drawn; the dialog shows the same pictograms as
//! SVG icons.
//!
//! While a component is dragged (ASM-12) the glyphs follow the moving parts and every dragged
//! joint also shows its **DOF arrows** ([`JointGlyph::draw_dof`]): a pair of tangent arrows
//! on a ring for each free rotation, a pair of long arrows for each free slide; green while
//! free, red for the value a limit stopped.

use amg_core::{Dir3, Transform, Vec3};
use amg_doc::joints::{AsmItem, JointAxis, JointKind, ValueSel};
use amg_doc::{FeatureId, Placements};
use amg_render::{DepthMode, LineStyle, OverlayList, PointStyle};

/// Glyph colour (linear RGBA): Fusion's joint blue.
const GLYPH_COLOR: [f32; 4] = [0.06, 0.38, 0.95, 1.0];
/// Ring radius, px.
const RING_PX: f32 = 11.0;
/// Arrow length, px.
const ARROW_PX: f32 = 24.0;
/// DOF arrow colour while free (linear RGBA).
pub const DOF_FREE: [f32; 4] = [0.10, 0.72, 0.28, 1.0];
/// DOF arrow colour of a value stopped at a limit (linear RGBA).
pub const DOF_STOPPED: [f32; 4] = [0.92, 0.18, 0.12, 1.0];
/// Radius of the rotation DOF ring, px (outside the type pictogram's ring).
const DOF_RING_PX: f64 = 17.0;
/// Rotation DOF arrow length, px.
const DOF_TURN_PX: f32 = 12.0;
/// Slide DOF arrow length, px.
const DOF_SLIDE_PX: f32 = 38.0;

/// One joint's glyph: where and what.
#[derive(Clone, Debug, PartialEq)]
pub struct JointGlyph {
    /// The joint feature.
    pub feature: FeatureId,
    /// Its type.
    pub kind: JointKind,
    /// The joint origin (A) in world space.
    pub frame: Transform,
    /// Rotation / slide axis of A.
    pub motion_axis: JointAxis,
    /// Pin-slot slide axis.
    pub slide_axis: Option<JointAxis>,
}

impl JointGlyph {
    /// Number of overlay primitives [`JointGlyph::draw`] adds for `kind`.
    pub fn primitives(kind: JointKind) -> usize {
        // The dot, then the pictogram.
        1 + match kind {
            JointKind::Rigid | JointKind::Revolute => 1,
            JointKind::Slider => 2,
            JointKind::Cylindrical | JointKind::PinSlot | JointKind::Ball => 3,
            JointKind::Planar => 5,
        }
    }

    /// Draws the glyph (always on top).
    pub fn draw(&self, out: &mut OverlayList) {
        let style = LineStyle {
            width_px: 2.0,
            color: GLYPH_COLOR,
            dash: None,
            depth: DepthMode::AlwaysOnTop,
        };
        let o = self.frame.translation;
        let axis = |a: JointAxis| Dir3::new_unchecked((self.frame.matrix3 * a.unit()).normalize());
        let m = axis(self.motion_axis);
        out.points(
            &[o],
            PointStyle {
                size_px: 7.0,
                color: GLYPH_COLOR,
                depth: DepthMode::AlwaysOnTop,
            },
            None,
        );
        let ring = |out: &mut OverlayList, n: Dir3, r: f32| out.ring(o, n, r, style, None);
        let arrows = |out: &mut OverlayList, d: Dir3| {
            out.arrow(o, d, ARROW_PX, style, None);
            out.arrow(o, Dir3::new_unchecked(-d.get()), ARROW_PX, style, None);
        };
        match self.kind {
            JointKind::Rigid => ring(out, m, RING_PX * 0.55),
            JointKind::Revolute => ring(out, m, RING_PX),
            JointKind::Slider => arrows(out, m),
            JointKind::Cylindrical => {
                ring(out, m, RING_PX);
                arrows(out, m);
            }
            JointKind::PinSlot => {
                ring(out, m, RING_PX);
                arrows(out, axis(self.slide_axis.unwrap_or(JointAxis::X)));
            }
            JointKind::Planar => {
                ring(out, m, RING_PX);
                let (u, v) = in_plane(self.motion_axis);
                arrows(out, axis(u));
                arrows(out, axis(v));
            }
            JointKind::Ball => {
                for a in [JointAxis::X, JointAxis::Y, JointAxis::Z] {
                    ring(out, axis(a), RING_PX);
                }
            }
        }
    }
}

impl JointGlyph {
    /// Number of overlay primitives [`JointGlyph::draw_dof`] adds for `kind`: two arrows per
    /// free value.
    pub fn dof_primitives(kind: JointKind) -> usize {
        2 * kind.values().len()
    }

    /// The world direction of joint axis `a`.
    fn world_axis(&self, a: JointAxis) -> Vec3 {
        (self.frame.matrix3 * a.unit()).normalize()
    }

    /// The axis a joint value moves about (rotations) or along (slides), in A's axes.
    pub fn value_axis(&self, sel: ValueSel) -> JointAxis {
        let (u, v) = in_plane(self.motion_axis);
        match sel {
            ValueSel::Rotation => self.motion_axis,
            ValueSel::Slide => match self.kind {
                JointKind::PinSlot => self.slide_axis.unwrap_or(u),
                _ => self.motion_axis,
            },
            ValueSel::SlideX => u,
            ValueSel::SlideY => v,
            ValueSel::Roll => JointAxis::X,
            ValueSel::Pitch => JointAxis::Y,
            ValueSel::Yaw => JointAxis::Z,
        }
    }

    /// Draws the DOF arrows of every free value (ASM-12): `world_per_px` is the view's world
    /// size of one point at the glyph, `stopped` the value a limit stopped (drawn red).
    pub fn draw_dof(&self, out: &mut OverlayList, world_per_px: f64, stopped: Option<ValueSel>) {
        let o = self.frame.translation;
        for &sel in self.kind.values() {
            let color = if stopped == Some(sel) {
                DOF_STOPPED
            } else {
                DOF_FREE
            };
            let style = LineStyle {
                width_px: 2.5,
                color,
                dash: None,
                depth: DepthMode::AlwaysOnTop,
            };
            let axis = self.world_axis(self.value_axis(sel));
            if sel.is_angle() {
                // Tangent arrows both ways at a point of a ring about the axis.
                let radial = axis.any_orthonormal_vector();
                let at = o + radial * (DOF_RING_PX * world_per_px);
                let tangent = axis.cross(radial).normalize();
                out.arrow(at, Dir3::new_unchecked(tangent), DOF_TURN_PX, style, None);
                out.arrow(at, Dir3::new_unchecked(-tangent), DOF_TURN_PX, style, None);
            } else {
                out.arrow(o, Dir3::new_unchecked(axis), DOF_SLIDE_PX, style, None);
                out.arrow(o, Dir3::new_unchecked(-axis), DOF_SLIDE_PX, style, None);
            }
        }
    }
}

/// The two axes ⊥ `m`.
fn in_plane(m: JointAxis) -> (JointAxis, JointAxis) {
    match m {
        JointAxis::X => (JointAxis::Y, JointAxis::Z),
        JointAxis::Y => (JointAxis::Z, JointAxis::X),
        JointAxis::Z => (JointAxis::X, JointAxis::Y),
    }
}

/// The glyphs of every evaluated joint, in timeline order of the items. A joint whose
/// context or "to" path is not placed shows none.
pub fn joint_glyphs<'a>(
    items: impl Iterator<Item = (FeatureId, amg_doc::ComponentId, &'a AsmItem)>,
    placements: &Placements,
) -> Vec<JointGlyph> {
    let mut out = Vec::new();
    for (feature, context, item) in items {
        let AsmItem::Joint(j) = item else { continue };
        let Some(mut path) = placements.paths_of(context).into_iter().next() else {
            continue;
        };
        path.extend_from_slice(&j.a_path);
        let Some(world) = placements.world(&path) else {
            continue;
        };
        out.push(JointGlyph {
            feature,
            kind: j.kind,
            frame: world * j.a,
            motion_axis: j.motion_axis,
            slide_axis: j.slide_axis,
        });
    }
    out
}

/// Draws `glyphs`.
pub fn draw_glyphs(out: &mut OverlayList, glyphs: &[JointGlyph]) {
    for g in glyphs {
        g.draw(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::Vec3;

    #[test]
    fn each_kind_draws_the_primitives_it_announces() {
        for kind in JointKind::ALL {
            let g = JointGlyph {
                feature: FeatureId(1),
                kind,
                frame: Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
                motion_axis: JointAxis::Z,
                slide_axis: (kind == JointKind::PinSlot).then_some(JointAxis::X),
            };
            let mut out = OverlayList::new();
            g.draw(&mut out);
            assert_eq!(
                out.primitive_count(),
                JointGlyph::primitives(kind),
                "{kind:?}"
            );
            let mut dof = OverlayList::new();
            g.draw_dof(&mut dof, 0.1, kind.values().first().copied());
            assert_eq!(
                dof.primitive_count(),
                JointGlyph::dof_primitives(kind),
                "{kind:?} DOF"
            );
        }
    }
}
