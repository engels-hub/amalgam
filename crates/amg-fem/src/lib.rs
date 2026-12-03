//! Finite elements: tet meshing, assembly, solvers and result fields.
//!
//! Spec: S13. Lane: F.
//!
//! `amg-fem` is document-agnostic: it works on surface meshes whose triangles carry
//! [`PatchId`]s, tet meshes and finite-element models; `amg-features::sim` turns document
//! bodies and references into those (S13 Design, note §3).
//!
//! As of FEM-01 the crate holds the plain data types a study record stores (mesh and solver
//! settings, constraints, loads, contacts, thermal cases, result-header pieces, diagnostics and
//! errors). Meshing (FEM-02, FEM-14), discretisation (FEM-15) and the solvers (FEM-04 on) add
//! behaviour to these modules without changing the serialized shapes.

pub mod mesh;
pub mod model;
pub mod results;
pub mod solve;
pub mod thermal;

use serde::{Deserialize, Serialize};

/// Patch of the analysis surface: one (body, B-rep face) or (body, mesh face group).
/// Assigned by the caller; `amg-fem` never interprets it beyond equality.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct PatchId(pub u32);

/// Index of a study body inside one model (0..n).
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct BodyIx(pub u16);

/// A finding of a check (pre-check, model validation, solver), shown to the user.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FemDiagnostic {
    /// How bad it is; any `Error` blocks the solve.
    pub severity: Severity,
    /// Stable machine-readable name (`"no-bodies"`, `"unassigned-material"`, ...), for tests,
    /// UI icons and scripting. The message may change; the code does not.
    pub code: String,
    /// Sentence for the user.
    pub message: String,
    /// What it is about (a body, load case or BC label), for highlighting.
    pub target: Option<String>,
}

impl FemDiagnostic {
    /// A diagnostic with `severity`, `code` and `message` and no target.
    pub fn new(severity: Severity, code: &str, message: impl Into<String>) -> FemDiagnostic {
        FemDiagnostic {
            severity,
            code: code.to_owned(),
            message: message.into(),
            target: None,
        }
    }

    /// The same diagnostic about `target`.
    #[must_use]
    pub fn with_target(mut self, target: impl Into<String>) -> FemDiagnostic {
        self.target = Some(target.into());
        self
    }

    /// True for `Severity::Error`.
    pub fn is_error(&self) -> bool {
        self.severity == Severity::Error
    }
}

/// Severity of a [`FemDiagnostic`].
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Severity {
    /// For information only.
    Info,
    /// The solve runs, but the result may not be what the user expects.
    Warning,
    /// The solve cannot run.
    Error,
}

/// Errors of meshing, model building and solving.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum FemError {
    /// The tet mesher failed.
    #[error("mesher `{mesher}` failed: {reason}")]
    Mesher {
        /// Mesher name.
        mesher: &'static str,
        /// What it reported.
        reason: String,
    },
    /// The mesher input or settings are unusable (empty surface, bad size, missing body).
    #[error("invalid mesher input: {0}")]
    InvalidInput(String),
    /// The requested mesher is not compiled in.
    #[error("mesher `{0}` is not built in (cargo feature)")]
    MesherUnavailable(&'static str),
    /// TET10 promotion left inverted elements.
    #[error("{0} inverted elements after promotion")]
    Inverted(usize),
    /// A body is not held by any constraint (zero pivot).
    #[error("body {body:?} can move freely (zero pivot at dof {dof})")]
    Unconstrained {
        /// The body.
        body: BodyIx,
        /// The first zero-pivot DOF.
        dof: usize,
    },
    /// A constraint maps to no mesh entities.
    #[error("constraint {index} has no mesh entities")]
    EmptyTarget {
        /// Index of the constraint in its load case.
        index: usize,
    },
    /// A pin constraint is not on a cylindrical face.
    #[error("pin constraint {index} is not on a cylindrical face")]
    NotCylinder {
        /// Index of the constraint in its load case.
        index: usize,
    },
    /// A symmetry constraint is not on a planar face.
    #[error("symmetry constraint {index} is not on a planar face")]
    NotPlanar {
        /// Index of the constraint in its load case.
        index: usize,
    },
    /// A body's material cannot be used by the solver.
    #[error("body {0:?} has no usable material: {1}")]
    Material(BodyIx, String),
    /// The model does not fit in memory.
    #[error("model needs about {need} bytes, {have} available")]
    OutOfMemory {
        /// Estimated need.
        need: u64,
        /// Available.
        have: u64,
    },
    /// An iterative solve did not converge.
    #[error("solver did not converge: {0}")]
    NoConvergence(String),
    /// The result file is unreadable.
    #[error("result file: {0}")]
    Store(String),
    /// Other solver failure (wraps `amg-compute` errors).
    #[error("solver: {0}")]
    Solver(String),
    /// The job was cancelled.
    #[error("operation cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for FemError {
    fn from(_: amg_core::Cancelled) -> Self {
        FemError::Cancelled
    }
}

impl amg_core::Diagnostic for FemError {
    fn hint(&self) -> Option<String> {
        match self {
            FemError::Unconstrained { body, .. } => Some(format!(
                "add a fixed or pin constraint to body {}",
                body.0 + 1
            )),
            FemError::OutOfMemory { .. } => Some("use a coarser mesh or the GPU solver".to_owned()),
            FemError::NotCylinder { .. } => Some("pick a cylindrical face".to_owned()),
            FemError::NotPlanar { .. } => Some("pick a planar face".to_owned()),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagnostic_builders_and_serde() {
        let d = FemDiagnostic::new(Severity::Error, "no-bodies", "Study has no bodies")
            .with_target("Study 1");
        assert!(d.is_error());
        assert_eq!(d.target.as_deref(), Some("Study 1"));
        let json = serde_json::to_string(&d).unwrap();
        assert_eq!(serde_json::from_str::<FemDiagnostic>(&json).unwrap(), d);
        assert!(Severity::Info < Severity::Warning && Severity::Warning < Severity::Error);
    }

    #[test]
    fn error_hints() {
        use amg_core::Diagnostic as _;
        let e = FemError::Unconstrained {
            body: BodyIx(1),
            dof: 7,
        };
        assert_eq!(e.hint().unwrap(), "add a fixed or pin constraint to body 2");
        assert!(matches!(
            FemError::from(amg_core::Cancelled),
            FemError::Cancelled
        ));
    }
}
