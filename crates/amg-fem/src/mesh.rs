//! Tet-mesh settings and quality report (FEM-01 data; meshing itself is FEM-02 and FEM-14).

use serde::{Deserialize, Serialize};

use crate::{BodyIx, PatchId};

/// Mesh settings of a study. Defaults copy Fusion (note §2, §4.3).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeshSettings {
    /// Global element size.
    pub size: SizeMode,
    /// Smallest element size as a fraction of the global size (0.2).
    pub min_size_ratio: f64,
    /// Size ratio of adjacent elements (1.5).
    pub growth: f64,
    /// Curvature refinement: max angle per element on curved patches, rad (30°); `None` = off.
    pub curvature: Option<f64>,
    /// Local sizes on patches (FEM-14).
    pub local: Vec<LocalSize>,
    /// Element order (quadratic by default).
    pub order: ElementOrder,
    /// Which mesher to run.
    pub mesher: MesherChoice,
}

impl Default for MeshSettings {
    fn default() -> Self {
        MeshSettings {
            size: SizeMode::ModelBased { percent: 10.0 },
            min_size_ratio: 0.2,
            growth: 1.5,
            curvature: Some(std::f64::consts::FRAC_PI_6),
            local: Vec::new(),
            order: ElementOrder::Quadratic,
            mesher: MesherChoice::Auto,
        }
    }
}

/// How the global element size is given.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SizeMode {
    /// Percent of the largest bounding-box side of the study bodies (Fusion's slider, 10 %).
    ModelBased {
        /// Percent (0..100].
        percent: f64,
    },
    /// Absolute size.
    Absolute {
        /// Element size, mm.
        mm: f64,
    },
}

/// A local element size on some patches.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalSize {
    /// The patches.
    pub patches: Vec<(BodyIx, PatchId)>,
    /// Element size, mm.
    pub size: f64,
}

/// Element order.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ElementOrder {
    /// TET4.
    Linear,
    /// TET10 (default).
    Quadratic,
}

/// Mesher selection (QUESTIONS #71).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MesherChoice {
    /// TetGen for clean closed input (if built in), fTetWild otherwise.
    Auto,
    /// fTetWild.
    FTetWild,
    /// TetGen (cargo feature `tetgen`).
    TetGen,
}

/// Mesh quality summary (stored in the results header; filled by FEM-14).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct QualityReport {
    /// Element count.
    pub elements: usize,
    /// Node count.
    pub nodes: usize,
    /// Structural DOF count.
    pub dofs: usize,
    /// Smallest radius ratio.
    pub radius_ratio_min: f64,
    /// Median radius ratio.
    pub radius_ratio_median: f64,
    /// Smallest dihedral angle, rad.
    pub dihedral_min: f64,
    /// Largest aspect ratio.
    pub aspect_max: f64,
    /// Histogram of the Jacobian ratio in bins of 0.1.
    pub jacobian_ratio_hist: [u32; 10],
    /// Elements with radius ratio < 0.1 or dihedral < 5°.
    pub poor: usize,
    /// Elements with det J ≤ 0 anywhere (the solver refuses if > 0).
    pub inverted: usize,
    /// Curved (snapped) elements.
    pub curved: usize,
    /// Elements straightened after snapping.
    pub straightened: usize,
    /// Boundary facets whose patch tag was ambiguous.
    pub ambiguous_tags: usize,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_follow_fusion() {
        let s = MeshSettings::default();
        assert_eq!(s.size, SizeMode::ModelBased { percent: 10.0 });
        assert_eq!(s.order, ElementOrder::Quadratic);
        assert_eq!(s.mesher, MesherChoice::Auto);
        let json = serde_json::to_string(&s).unwrap();
        assert_eq!(serde_json::from_str::<MeshSettings>(&json).unwrap(), s);
        let q = QualityReport::default();
        let json = serde_json::to_string(&q).unwrap();
        assert_eq!(serde_json::from_str::<QualityReport>(&json).unwrap(), q);
    }
}
