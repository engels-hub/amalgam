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
//! SVG icons. DOF arrows that follow drags are ASM-12.

use amg_core::{Dir3, Transform};
use amg_doc::joints::{AsmItem, JointAxis, JointKind};
use amg_doc::{FeatureId, Placements};
use amg_render::{DepthMode, LineStyle, OverlayList, PointStyle};

/// Glyph colour (linear RGBA): Fusion's joint blue.
const GLYPH_COLOR: [f32; 4] = [0.06, 0.38, 0.95, 1.0];
/// Ring radius, px.
const RING_PX: f32 = 11.0;
/// Arrow length, px.
const ARROW_PX: f32 = 24.0;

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
        }
    }
}
