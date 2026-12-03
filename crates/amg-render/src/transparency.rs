//! Transparency (RND-05, design note §9): weighted blended order-independent transparency
//! (McGuire & Bavoil, JCGT 2013), per-instance opacity (`Material::base_color[3]`), the
//! [`Layer::Ghost`] layer and the x-ray view style.
//!
//! An instance is drawn translucent in a view when the view shades faces, the instance uses its
//! material ([`Shading::Material`]) and either its opacity is below 1, it is on the ghost layer,
//! or the view is in x-ray ([`crate::ViewStyle::xray`]) and it is on the model layer. Its faces
//! then skip the opaque pass and go through the transparency pass:
//!
//! 1. **Accumulation** into `accum` (Rgba16Float, blend One/One) and `reveal` (R8Unorm, blend
//!    Zero/OneMinusSrc), both at the view's sample count, depth tested against the opaque depth
//!    without writing it. Faces are drawn without culling, so the far side of a translucent body
//!    shows through its near side. Each fragment adds `(c·a·w, a·w)` and multiplies `reveal` by
//!    `1 − a`; both are sums and products, so the result does not depend on the draw order.
//! 2. **Translucent depth** (only when something is drawn after the composite): a copy of the
//!    opaque depth plus the translucent faces' depth, so the edges of translucent bodies can tell
//!    their visible from their hidden parts.
//! 3. **Composite**, per sample, over the opaque colour before the MSAA resolve:
//!    `rgb = accum.rgb / accum.a` with coverage `α = 1 − reveal`. In the same pass the edges and
//!    points of translucent instances are drawn against the translucent depth (x-ray instances
//!    draw their hidden parts solid at [`crate::ViewStyle::xray_edge_alpha`]), and face-range
//!    highlights of translucent instances are redrawn opaque on their nearest face.
//!
//! When no instance of a view is translucent, none of this is recorded and no target is made:
//! the frame is the one of RND-02/03/12.
//!
//! **Weight.** Design note §9 gives eq. 9 of the paper with depth normalised to the scene. At CAD
//! scale that curve sits on its 1e-2 clamp for every surface of a part seen from a few part
//! sizes away, so it degenerates to the plain average. The weight here is relative to the
//! translucent depth range of the frame instead: with `t ∈ [0, 1]` from the nearest to the
//! farthest translucent point, `w = a · (1 + 15 (1 − t)²)`, so the nearest surface counts up to
//! 16 times the farthest ([`wboit_weight`]). Coverage (`reveal`) is exact whatever the weight.

use crate::analysis::Shading;
use crate::scene::{Instance, Layer};

/// Opacity of a [`Layer::Ghost`] instance whose base colour is opaque (a lower
/// `base_color[3]` is kept).
pub const GHOST_ALPHA: f32 = 0.3;
/// Default opacity of model bodies in the x-ray style ([`crate::ViewStyle::xray_alpha`]).
pub const XRAY_ALPHA: f32 = 0.25;
/// Default alpha factor of the hidden parts of edges and points in the x-ray style
/// ([`crate::ViewStyle::xray_edge_alpha`]; design note §9: 60 %).
pub const XRAY_EDGE_ALPHA: f32 = 0.6;

/// How an instance's faces are drawn in a view.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) enum Blend {
    /// The opaque pass.
    #[default]
    Opaque,
    /// The transparency pass with the instance's own opacity.
    Translucent,
    /// The transparency pass with the opacity capped at the view's x-ray alpha.
    XRay,
}

impl Blend {
    /// Whether the faces go through the transparency pass.
    pub fn is_translucent(self) -> bool {
        self != Blend::Opaque
    }
}

/// The opacity the instance record carries: `base_color[3]`, or [`GHOST_ALPHA`] for an opaque
/// ghost.
pub(crate) fn record_alpha(inst: &Instance) -> f32 {
    let a = inst.material.base_color[3];
    // NaN counts as opaque, like in `blend_of`.
    if inst.layer == Layer::Ghost && (a >= 1.0 || a.is_nan()) {
        GHOST_ALPHA
    } else {
        a
    }
}

/// How `inst` is drawn in a view that shades faces (`shades`) and is in x-ray (`xray`) or not.
/// Analysis and field shading stay opaque (their programmes have no transparency variant).
pub(crate) fn blend_of(inst: &Instance, shades: bool, xray: bool) -> Blend {
    if !shades || !matches!(inst.shading, Shading::Material) {
        return Blend::Opaque;
    }
    if xray && inst.layer == Layer::Model {
        Blend::XRay
    } else if record_alpha(inst) < 1.0 {
        Blend::Translucent
    } else {
        Blend::Opaque
    }
}

/// The accumulation weight of a fragment of opacity `alpha` at `t` ∈ [0, 1] along the frame's
/// translucent depth range (0 = nearest): `alpha · (1 + 15 (1 − t)²)`. The CPU reference of
/// `wboit_weight` in `shaders/mesh.wgsl`.
pub fn wboit_weight(alpha: f32, t: f32) -> f32 {
    let near = 1.0 - t.clamp(0.0, 1.0);
    alpha * (1.0 + 15.0 * near * near)
}

/// The WBOIT and x-ray parameters of a view (`StyleUniform::wboit`): the nearest translucent
/// view depth, `1 / (far − near)`, the x-ray body alpha and the x-ray hidden-edge alpha.
pub(crate) fn wboit_params(
    range: Option<(f64, f64)>,
    xray_alpha: f32,
    edge_alpha: f32,
) -> [f32; 4] {
    let (near, far) = range.unwrap_or((0.0, 1.0));
    let span = (far - near).max(1e-9);
    [
        near as f32,
        (1.0 / span) as f32,
        xray_alpha.clamp(0.0, 1.0),
        edge_alpha.clamp(0.0, 1.0),
    ]
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact constants")]
mod tests {
    use super::*;
    use crate::MeshKey;
    use amg_core::{SlotMap, Transform};

    fn inst(alpha: f32, layer: Layer) -> Instance {
        let key = SlotMap::<MeshKey, ()>::with_key().insert(());
        let mut i = Instance::new(key, Transform::IDENTITY);
        i.material.base_color[3] = alpha;
        i.layer = layer;
        i
    }

    #[test]
    fn opaque_model_instances_stay_opaque_unless_x_ray() {
        let i = inst(1.0, Layer::Model);
        assert_eq!(blend_of(&i, true, false), Blend::Opaque);
        assert_eq!(blend_of(&i, true, true), Blend::XRay);
        // Wireframe styles draw no faces: nothing is translucent.
        assert_eq!(blend_of(&i, false, true), Blend::Opaque);
    }

    #[test]
    fn opacity_below_one_and_ghosts_are_translucent() {
        assert_eq!(
            blend_of(&inst(0.5, Layer::Model), true, false),
            Blend::Translucent
        );
        assert_eq!(
            blend_of(&inst(0.5, Layer::Preview), true, true),
            Blend::Translucent
        );
        assert_eq!(
            blend_of(&inst(1.0, Layer::Preview), true, true),
            Blend::Opaque
        );
        let ghost = inst(1.0, Layer::Ghost);
        assert_eq!(blend_of(&ghost, true, false), Blend::Translucent);
        assert_eq!(record_alpha(&ghost), GHOST_ALPHA);
        assert_eq!(record_alpha(&inst(0.1, Layer::Ghost)), 0.1);
        // NaN opacity is not "below one": drawn opaque.
        assert_eq!(
            blend_of(&inst(f32::NAN, Layer::Model), true, false),
            Blend::Opaque
        );
    }

    #[test]
    fn analysis_shading_stays_opaque() {
        let mut i = inst(0.5, Layer::Model);
        i.shading = Shading::Analysis(crate::Analysis::Zebra {
            stripes: 8,
            vertical: false,
            world_locked: false,
        });
        assert_eq!(blend_of(&i, true, true), Blend::Opaque);
    }

    #[test]
    fn weight_favours_the_near_side_by_sixteen() {
        assert_eq!(wboit_weight(1.0, 0.0), 16.0);
        assert_eq!(wboit_weight(1.0, 1.0), 1.0);
        assert_eq!(wboit_weight(0.5, 2.0), 0.5);
        assert!(wboit_weight(0.25, 0.3) > wboit_weight(0.25, 0.7));
    }

    #[test]
    fn params_clamp_and_invert_the_range() {
        let p = wboit_params(Some((10.0, 30.0)), 2.0, -1.0);
        assert_eq!(p, [10.0, 0.05, 1.0, 0.0]);
        assert_eq!(wboit_params(None, 0.25, 0.6), [0.0, 1.0, 0.25, 0.6]);
    }
}
