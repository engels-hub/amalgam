//! Topology and shape optimization (generative design).
//!
//! Spec: S14. Lane: F. Design note: `docs/notes/generative-design.md`.
//!
//! The crate is document-agnostic, like `amg-fem`: it takes triangle meshes, load cases and
//! targets and returns outcomes. The document side (the `gen.study` record, BC resolution, jobs,
//! the outcome body feature) is `amg_features::sim::generative`.
//!
//! What is here so far (GEN-01): the serialized data types the study record stores
//! ([`Axis`], [`AxisDir`], [`grid::Resolution`], [`grid::GridFrame`], [`fe::FeSettings`],
//! [`opt`]'s objective, limits, manufacturing methods, settings and outcome metrics), the grid
//! sizing and memory estimate the study precheck uses, and [`TopoptError`]. GEN-02 added the
//! design-space voxelisation ([`grid::build_grid`]). GEN-14 added the CPU f64 voxel FE
//! reference ([`fe::VoxelFe`], [`fe::h8_stiffness`], [`bc::NodeConstraint`],
//! [`bc::VoxelCase`]); GEN-03 the GPU backend; GEN-04 the SIMP loop ([`opt::optimize`],
//! [`opt::filter`], [`mma`]); GEN-07 the outcome → body conversion ([`convert`]); GEN-06 the additive overhang filter
//! ([`am`]). Later WPs add the rest without changing the serde shapes of
//! these types: a shape change needs a `gen.study` version bump and a migration
//! step in `amg_features::sim::generative`.
//!
//! Units are the `amg-core` canonical system: mm, t, s → N, MPa, mJ; angles in radians.

pub mod am;
pub mod bc;
pub mod convert;
pub mod fe;
pub mod grid;
pub mod mma;
pub mod opt;
mod par;

use serde::{Deserialize, Serialize};

/// A world axis.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Axis {
    /// The X axis.
    X,
    /// The Y axis.
    Y,
    /// The Z axis.
    Z,
}

impl Axis {
    /// All three, in order.
    pub const ALL: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];

    /// Component index (X = 0, Y = 1, Z = 2).
    pub fn index(self) -> usize {
        match self {
            Axis::X => 0,
            Axis::Y => 1,
            Axis::Z => 2,
        }
    }

    /// The unit vector along the axis.
    pub fn unit(self) -> amg_core::Vec3 {
        let mut v = amg_core::Vec3::ZERO;
        v[self.index()] = 1.0;
        v
    }

    /// `"X"`, `"Y"` or `"Z"`.
    pub fn name(self) -> &'static str {
        match self {
            Axis::X => "X",
            Axis::Y => "Y",
            Axis::Z => "Z",
        }
    }
}

/// A world axis with a sign: build directions and symmetry normals.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct AxisDir {
    /// The axis.
    pub axis: Axis,
    /// `true` for +axis.
    pub positive: bool,
}

impl AxisDir {
    /// +Z, the default build direction.
    pub const PLUS_Z: AxisDir = AxisDir {
        axis: Axis::Z,
        positive: true,
    };

    /// The six directions ±X, ±Y, ±Z (Fusion's "all directions" set, one outcome each).
    pub const ALL: [AxisDir; 6] = [
        AxisDir {
            axis: Axis::X,
            positive: true,
        },
        AxisDir {
            axis: Axis::X,
            positive: false,
        },
        AxisDir {
            axis: Axis::Y,
            positive: true,
        },
        AxisDir {
            axis: Axis::Y,
            positive: false,
        },
        AxisDir {
            axis: Axis::Z,
            positive: true,
        },
        AxisDir {
            axis: Axis::Z,
            positive: false,
        },
    ];

    /// The unit vector.
    pub fn unit(self) -> amg_core::Vec3 {
        if self.positive {
            self.axis.unit()
        } else {
            -self.axis.unit()
        }
    }

    /// `"+Z"`, `"-X"`, ...
    pub fn label(self) -> String {
        format!(
            "{}{}",
            if self.positive { '+' } else { '-' },
            self.axis.name()
        )
    }
}

/// Errors of the topology-optimisation core.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum TopoptError {
    /// The design space has no cell to optimise.
    #[error("design space is empty: {0}")]
    EmptySpace(String),
    /// A preserve region lies inside an obstacle.
    #[error("preserve `{preserve}` overlaps obstacle `{obstacle}`")]
    PreserveInObstacle {
        /// Label of the preserve body.
        preserve: String,
        /// Label of the obstacle body.
        obstacle: String,
    },
    /// A load case has no constraint on the grid.
    #[error("load case `{0}` has no constraint on the grid")]
    Unconstrained(String),
    /// Overhang angle outside the supported range, degrees.
    #[error("overhang angle {0:.1}° outside 30°..60°")]
    AngleRange(f64),
    /// The model does not fit the memory budget.
    #[error("model needs about {need} bytes, {have} available")]
    OutOfMemory {
        /// Estimated bytes.
        need: u64,
        /// Available bytes.
        have: u64,
    },
    /// An input value is out of range (resolution, bounds, settings).
    #[error("invalid input: {0}")]
    Invalid(String),
    /// The linear solver did not converge.
    #[error("solver did not converge: {0}")]
    NoConvergence(String),
    /// GPU failure (device loss, wraps `amg_compute` errors).
    #[error("GPU: {0}")]
    Gpu(String),
    /// Outcome conversion failure (wraps `amg_implicit` errors).
    #[error("conversion: {0}")]
    Convert(String),
    /// Outcome blob failure.
    #[error("outcome file: {0}")]
    Store(String),
    /// The job was cancelled.
    #[error("operation cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for TopoptError {
    fn from(_: amg_core::Cancelled) -> Self {
        TopoptError::Cancelled
    }
}

impl amg_core::Diagnostic for TopoptError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axis_dirs_are_unit_and_distinct() {
        let mut seen = std::collections::BTreeSet::new();
        for d in AxisDir::ALL {
            assert!((d.unit().length() - 1.0).abs() < 1e-15);
            assert!(seen.insert(d.label()));
        }
        assert_eq!(AxisDir::PLUS_Z.label(), "+Z");
        assert_eq!(Axis::Y.unit(), amg_core::Vec3::Y);
    }

    #[test]
    fn cancelled_converts() {
        assert!(matches!(
            TopoptError::from(amg_core::Cancelled),
            TopoptError::Cancelled
        ));
    }
}
