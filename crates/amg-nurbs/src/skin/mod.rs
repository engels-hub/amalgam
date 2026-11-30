//! Curve compatibility and skinning (KH-14; P&T §10.3, nurbs note §5).
//!
//! - [`make_compatible`] brings a set of curves onto one degree, one domain `[0, 1]` and one
//!   knot vector, exactly (degree elevation + knot union) while the union stays small, or by
//!   approximation onto a shared knot vector within `fit_tol` (note §5.2).
//! - [`loft_surfaces`] skins matched sections: one patch per segment index, one global
//!   v-parametrisation, shared section-vertex columns (bit-identical patch boundaries) and the
//!   end conditions of note §5.3 ([`EndCondition`], [`CrossBoundaryField`]).
//!
//! Patch layout: u runs along the section segment (domain `[0, 1]`), v across the sections
//! (domain = the v-parameters). Grid index `(i, j)` = (section pole, v pole).

mod compat;
mod loft;

pub use compat::make_compatible;
pub use loft::loft_surfaces;

use crate::{CtrlPt, Dir3, NurbsCurve, NurbsCurve3, NurbsSurface3, Point3, Vec3};

/// Options of [`make_compatible`] (nurbs note §5.2).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CompatOpts {
    /// Approximation tolerance of the approximated path, mm. Default 1e-5.
    pub fit_tol: f64,
    /// Largest pole count of the approximated path. Default 200.
    pub max_poles: usize,
    /// Exact path allowed while the union has <= this many poles; default max(64, 2 × max input).
    pub exact_pole_limit: Option<usize>,
}

impl Default for CompatOpts {
    fn default() -> Self {
        CompatOpts {
            fit_tol: 1e-5,
            max_poles: 200,
            exact_pole_limit: None,
        }
    }
}

/// How [`make_compatible`] made the curves compatible.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum CompatMethod {
    /// Degree elevation + knot union: every output is its input (to rounding).
    Exact,
    /// Re-approximated onto a shared knot vector (non-rational).
    Approximated {
        /// Largest distance between an input and its output, mm.
        max_error: f64,
    },
}

/// Result of [`make_compatible`]: same degree, same knot vector (bit-identical), domain
/// `[0, 1]`, one output per input in input order.
#[derive(Clone, Debug)]
pub struct Compatible<P: CtrlPt> {
    /// The compatible curves.
    pub curves: Vec<NurbsCurve<P>>,
    /// Exact or approximated.
    pub method: CompatMethod,
}

/// Desired cross-boundary derivatives along a section (implemented by amg-brep for faces).
pub trait CrossBoundaryField: Sync {
    /// Unit direction of dS/dv at section point `p` with section tangent `du`
    /// (in the target tangent plane, perpendicular to `du`, toward the loft interior).
    ///
    /// "Toward the loft interior" means toward the neighbouring section: at the first
    /// section the skin's `S_v` is `+magnitude · direction`, at the last section
    /// `−magnitude · direction`. `None` where the field is undefined (the loft fails with
    /// `Degenerate`).
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3>;
    /// Normal curvature of the target surface along `dir` at `p`, with the target normal (G2).
    ///
    /// The curvature is signed with respect to the returned normal
    /// (`κ_n = S_dd · n` for a unit-speed curve on the target in direction `dir`).
    fn normal_curvature(&self, p: Point3, dir: Dir3) -> Option<(f64, Dir3)> {
        let _ = (p, dir);
        None
    }
}

/// Boundary condition of the first or last section (nurbs note §5.3).
///
/// Magnitudes: `weight · L / Δv`, where `L` is the mean distance between the control points
/// of the end section and its neighbour and `Δv` the end gap of the v-parameters (so weight 1
/// is the natural speed of the skin; for two sections on `[0, 1]` it is `weight · L`).
/// Directions point toward the loft interior (see [`CrossBoundaryField::direction`]).
#[derive(Clone, Copy)]
pub enum EndCondition<'a> {
    /// Natural interpolation.
    Free,
    /// Leave the section along `dir` (Fusion "Direction").
    Direction {
        /// Direction toward the loft interior.
        dir: Dir3,
        /// Magnitude factor (> 0).
        weight: f64,
    },
    /// G1 to an adjacent face (curve sections only).
    Tangent {
        /// Target cross-boundary directions.
        field: &'a dyn CrossBoundaryField,
        /// Magnitude factor (> 0).
        weight: f64,
    }, // G1
    /// G2 to an adjacent face (curve sections only; the field must give normal curvatures).
    Smooth {
        /// Target cross-boundary directions and normal curvatures.
        field: &'a dyn CrossBoundaryField,
        /// Magnitude factor (> 0).
        weight: f64,
    }, // G2
    /// Dome-like apex tangent to the plane ⊥ `normal` (point sections only).
    PointTangent {
        /// Normal of the apex tangent plane.
        normal: Dir3,
        /// Magnitude factor (> 0).
        weight: f64,
    }, // apex sections only
}

impl std::fmt::Debug for EndCondition<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            EndCondition::Free => f.write_str("Free"),
            EndCondition::Direction { dir, weight } => f
                .debug_struct("Direction")
                .field("dir", dir)
                .field("weight", weight)
                .finish(),
            EndCondition::Tangent { weight, .. } => f
                .debug_struct("Tangent")
                .field("weight", weight)
                .finish_non_exhaustive(),
            EndCondition::Smooth { weight, .. } => f
                .debug_struct("Smooth")
                .field("weight", weight)
                .finish_non_exhaustive(),
            EndCondition::PointTangent { normal, weight } => f
                .debug_struct("PointTangent")
                .field("normal", normal)
                .field("weight", weight)
                .finish(),
        }
    }
}

/// A loft section: a matched curve chain (KH-06) or an apex point (first or last only).
#[derive(Clone, Debug, PartialEq)]
pub enum Section {
    /// Segments in order; segment `k` of every chain section forms patch `k`.
    Chain(Vec<NurbsCurve3>),
    /// Apex point.
    Point(Point3),
}

/// v-parametrisation of the sections.
#[derive(Clone, Debug, PartialEq)]
pub enum VParams {
    /// Centripetal, averaged over all control-point columns (default).
    Centripetal,
    /// Chord length, averaged over all control-point columns.
    ChordLength,
    /// Equally spaced on `[0, 1]`.
    Uniform,
    /// Given values, strictly increasing: one per section, plus the closing value when
    /// `closed`.
    Explicit(Vec<f64>),
}

/// Options of [`loft_surfaces`].
#[derive(Clone, Copy, Debug)]
pub struct SkinOpts<'a> {
    /// Degree in v; default 3; reduced to fit the section count.
    pub degree_v: usize,
    /// v-parametrisation.
    pub v_params: &'a VParams,
    /// Condition at the first section.
    pub start: EndCondition<'a>,
    /// Condition at the last section.
    pub end: EndCondition<'a>,
    /// Loop back to the first section (periodic in v, clamped at the first section).
    pub closed: bool,
    /// degree_v = 1.
    pub ruled: bool,
    /// Compatibility options per patch.
    pub compat: &'a CompatOpts,
}

/// Result of [`loft_surfaces`].
#[derive(Clone, Debug)]
pub struct LoftSurfaces {
    /// One per matched segment index.
    pub patches: Vec<NurbsSurface3>,
    /// The v-parameter of every section (plus the closing value when `closed`).
    pub v_params: Vec<f64>,
    /// Per patch.
    pub compat: Vec<CompatMethod>,
    /// Largest distance between an input section and the skin at its v-parameter, mm.
    pub max_section_error: f64,
}
