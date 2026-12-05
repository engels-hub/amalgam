//! Symmetry map of a cage (data only; the operations `set_internal`, `duplicate`, `clear`,
//! `isolate` and `propagate` arrive with FRM-05).

use amg_core::{Plane, Ray3};

use crate::cage::VertId;

/// The symmetry group of a cage.
#[derive(Clone, Debug, PartialEq)]
pub enum SymmetryKind {
    /// Reflection in a plane.
    Mirror(Plane),
    /// Rotation about an axis in `segments` equal steps.
    Circular {
        /// Rotation axis.
        axis: Ray3,
        /// Number of segments (≥ 2).
        segments: u32,
    },
}

/// Vertex map closed under the symmetry group; vertices on a mirror plane map to themselves.
///
/// Stored as orbits: each orbit lists the vertices that are images of each other, in
/// group order (for a mirror: `[v, mirror(v)]`, or `[v]` on the plane).
#[derive(Clone, Debug, PartialEq)]
pub struct Symmetry {
    /// The symmetry group.
    pub kind: SymmetryKind,
    pub(crate) orbits: Vec<Vec<VertId>>,
}

impl Symmetry {
    /// Builds a map from orbits (FRM-05 builds these from positions).
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn new(kind: SymmetryKind, orbits: Vec<Vec<VertId>>) -> Symmetry {
        Symmetry { kind, orbits }
    }

    /// The orbits of the vertex map.
    pub fn orbits(&self) -> &[Vec<VertId>] {
        &self.orbits
    }
}
