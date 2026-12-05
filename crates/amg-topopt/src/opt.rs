//! Optimisation problem description and outcome metrics (note §6).
//!
//! GEN-01 adds the serialized types the `gen.study` record stores: objective, limits,
//! manufacturing methods, settings, and the outcome status and metrics. GEN-04 adds the SIMP
//! loop: [`Problem`], [`optimize`], [`Outcome`], [`Preview`], the density filter and the
//! Heaviside projection ([`filter`]); the optimisers are OC (here) and MMA ([`crate::mma`]).

mod chain;
pub mod filter;
mod run;

pub use run::{Outcome, Preview, Problem, codes, optimize};

use serde::{Deserialize, Serialize};

use crate::AxisDir;
use crate::fe::FeSettings;

/// Smallest supported overhang angle, degrees (note §7.2: voxel aspect 0.58).
pub const MIN_OVERHANG_DEG: f64 = 30.0;
/// Largest supported overhang angle, degrees (voxel aspect 1.73).
pub const MAX_OVERHANG_DEG: f64 = 60.0;
/// Fusion's default overhang angle, degrees.
pub const DEFAULT_OVERHANG_DEG: f64 = 45.0;
/// Default minimum thickness of additive outcomes, mm (our choice; Fusion asks for one).
pub const DEFAULT_MIN_THICKNESS: f64 = 2.0;
/// Default safety factor (Autodesk tutorials use 2; no documented default).
pub const DEFAULT_SAFETY_FACTOR: f64 = 2.0;

/// Mass target of a max-stiffness study.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum MassTarget {
    /// Absolute mass, t.
    Absolute(f64),
    /// Fraction of the design-space mass, `0 < f ≤ 1`.
    Fraction(f64),
}

impl MassTarget {
    /// True if the value is usable (absolute: finite and positive; fraction: in `(0, 1]`).
    pub fn is_valid(&self) -> bool {
        match *self {
            MassTarget::Absolute(m) => m.is_finite() && m > 0.0,
            MassTarget::Fraction(f) => f.is_finite() && f > 0.0 && f <= 1.0,
        }
    }
}

/// What the optimisation minimises.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Objective {
    /// Maximise stiffness (minimise weighted compliance) at a mass target.
    MaxStiffness {
        /// The mass target.
        mass_target: MassTarget,
    },
    /// Minimise mass subject to the limits (safety factor required).
    MinMass,
}

impl Default for Objective {
    /// Fusion's default objective.
    fn default() -> Self {
        Objective::MinMass
    }
}

/// Limits of a study.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Limits {
    /// Safety factor against the material yield strength (2.0 default; required for MinMass).
    pub safety_factor: Option<f64>,
    /// Displacement limit, mm (p-norm over preserve and loaded nodes).
    pub max_displacement: Option<f64>,
    /// First eigenfrequency lower limit, Hz (GEN-19, P2).
    pub min_frequency_hz: Option<f64>,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            safety_factor: Some(DEFAULT_SAFETY_FACTOR),
            max_displacement: None,
            min_frequency_hz: None,
        }
    }
}

/// Manufacturing method of an outcome.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Manufacturing {
    /// No manufacturing constraint.
    Unrestricted {
        /// Minimum member thickness, mm (sets the filter radius).
        min_thickness: Option<f64>,
    },
    /// Additive: self-supporting along `build` at `overhang` (S16 convention: slope from
    /// horizontal), 30°..60°.
    Additive {
        /// Build direction.
        build: AxisDir,
        /// Overhang angle, radians.
        overhang: f64,
        /// Minimum member thickness, mm.
        min_thickness: f64,
    },
    // GEN-12 (P3): Milling { .. }, TwoAxis { .. }, DieCasting { .. }
}

impl Manufacturing {
    /// Fusion's default additive method: +Z, 45°, [`DEFAULT_MIN_THICKNESS`].
    pub fn additive_default() -> Manufacturing {
        Manufacturing::Additive {
            build: AxisDir::PLUS_Z,
            overhang: DEFAULT_OVERHANG_DEG.to_radians(),
            min_thickness: DEFAULT_MIN_THICKNESS,
        }
    }

    /// Build direction and overhang angle of additive methods.
    pub fn build(&self) -> Option<(AxisDir, f64)> {
        match *self {
            Manufacturing::Additive {
                build, overhang, ..
            } => Some((build, overhang)),
            Manufacturing::Unrestricted { .. } => None,
        }
    }

    /// The minimum thickness, if set.
    pub fn min_thickness(&self) -> Option<f64> {
        match *self {
            Manufacturing::Additive { min_thickness, .. } => Some(min_thickness),
            Manufacturing::Unrestricted { min_thickness } => min_thickness,
        }
    }

    /// Short label ("Unrestricted", "Additive +Z 45°").
    pub fn label(&self) -> String {
        match self {
            Manufacturing::Unrestricted { .. } => "Unrestricted".to_owned(),
            Manufacturing::Additive {
                build, overhang, ..
            } => format!("Additive {} {:.0}°", build.label(), overhang.to_degrees()),
        }
    }
}

/// Optimiser choice.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Optimizer {
    /// OC for max stiffness with one mass constraint, MMA otherwise and for every additive
    /// study (GEN-06: OC oscillates with the AM filter).
    #[default]
    Auto,
    /// Optimality criteria.
    Oc,
    /// Method of moving asymptotes.
    Mma,
}

/// Robust (eroded/intermediate/dilated) formulation, GEN-09 (P2).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Robust {
    /// Threshold shift of the eroded and dilated designs (0.1).
    pub eta_delta: f64,
    /// Maximum member size, mm.
    pub max_member: Option<f64>,
}

/// Optimisation settings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OptSettings {
    /// SIMP penalty (3.0).
    pub penal: f64,
    /// Density filter radius, mm; `None` = `max(1.5 h, t_min / 2)`.
    pub filter_radius: Option<f64>,
    /// Final Heaviside sharpness (16); `≤ 0` switches the projection off (`x̄ = x̃`, the
    /// classic density-filter scheme of `top88`/`top3d`).
    pub beta_max: f64,
    /// β doubles every this many iterations (20), or earlier once the largest design change
    /// drops below `change_tol`.
    pub beta_every: u32,
    /// Iteration limit (100).
    pub max_iter: u32,
    /// Convergence: largest density change (0.01).
    pub change_tol: f64,
    /// Optimiser.
    pub optimizer: Optimizer,
    /// Robust formulation (GEN-09, P2).
    pub robust: Option<Robust>,
    /// Linear-solver settings.
    pub fe: FeSettings,
    /// A live preview every this many iterations (5); 0 = none.
    pub preview_every: u32,
}

impl Default for OptSettings {
    fn default() -> Self {
        OptSettings {
            penal: 3.0,
            filter_radius: None,
            beta_max: 16.0,
            beta_every: 20,
            max_iter: 100,
            change_tol: 0.01,
            optimizer: Optimizer::Auto,
            robust: None,
            fe: FeSettings::default(),
            preview_every: 5,
        }
    }
}

/// One optimisation iteration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct IterationSummary {
    /// Iteration number, from 1.
    pub iter: u32,
    /// Objective value.
    pub objective: f64,
    /// Mass, t.
    pub mass: f64,
    /// Largest constraint value (≤ 0 is feasible).
    pub max_constraint: f64,
    /// Largest density change.
    pub change: f64,
    /// Heaviside β.
    pub beta: f64,
    /// Grey measure (share of intermediate densities).
    pub grey: f64,
    /// Wall time of the iteration, s.
    pub seconds: f64,
}

/// How an optimisation ended (note §6.7).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum OutcomeStatus {
    /// Converged with all constraints satisfied.
    Converged,
    /// Iteration limit reached (the outcome is usable; Fusion shows "Completed").
    IterationLimit,
    /// Constraints still violated at the limit; `worst` names the worst one.
    Infeasible {
        /// The worst violated constraint.
        worst: String,
    },
}

/// Headline numbers of an outcome (voxel model).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct OutcomeMetrics {
    /// Mass, t.
    pub mass: f64,
    /// Volume, mm³.
    pub volume: f64,
    /// Compliance per load case, mJ.
    pub compliance: Vec<f64>,
    /// Largest von Mises stress per load case, MPa.
    pub max_von_mises: Vec<f64>,
    /// Smallest safety factor over all cases.
    pub min_safety_factor: f64,
    /// Largest displacement per load case, mm.
    pub max_displacement: Vec<f64>,
    /// First eigenfrequency, Hz (GEN-19).
    pub first_frequency_hz: Option<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Axis;

    #[test]
    fn defaults_and_helpers() {
        let m = Manufacturing::additive_default();
        let (dir, a) = m.build().unwrap();
        assert_eq!(dir.axis, Axis::Z);
        assert!((a.to_degrees() - 45.0).abs() < 1e-12);
        assert_eq!(m.min_thickness(), Some(DEFAULT_MIN_THICKNESS));
        assert_eq!(m.label(), "Additive +Z 45°");
        let u = Manufacturing::Unrestricted {
            min_thickness: None,
        };
        assert_eq!((u.build(), u.min_thickness()), (None, None));
        assert_eq!(Limits::default().safety_factor, Some(2.0));
        assert_eq!(Objective::default(), Objective::MinMass);
        assert_eq!(OptSettings::default().max_iter, 100);
        assert!(MassTarget::Fraction(0.3).is_valid());
        assert!(!MassTarget::Fraction(1.5).is_valid());
        assert!(!MassTarget::Absolute(0.0).is_valid());
    }
}
