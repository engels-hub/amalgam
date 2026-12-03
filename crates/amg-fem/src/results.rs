//! Result vocabulary stored in the study's results header (FEM-01 data; fields are FEM-06).

use amg_core::Vec3;
use serde::{Deserialize, Serialize};

/// Safety-factor criterion (note §9.2).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SafetyCriterion {
    /// σ_y / σ_vM (ductile; default).
    #[default]
    VonMisesYield,
    /// Ultimate over max principal (brittle, resins).
    MaxPrincipalUltimate,
    /// Tsai-Wu (printed materials, FEM-22).
    TsaiWu,
}

/// Reaction of one constraint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Reaction {
    /// Index of the constraint in its load case.
    pub constraint: usize,
    /// Force, N.
    pub force: Vec3,
    /// Moment about the region centroid, N·mm.
    pub moment: Vec3,
}
