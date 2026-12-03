//! Constraints, loads, load cases and contacts in patch terms (shared with S14).
//!
//! FEM-01 defines the serialized shapes that the study record stores; FEM-13 adds the
//! constraint key and the resolver, FEM-15 the discretisation, FEM-16 contact detection.

use amg_core::glam::DMat3;
use amg_core::{Point3, Vec3};
use serde::{Deserialize, Serialize};

use crate::{BodyIx, PatchId};

/// Geometric target of a BC or load, in patch terms.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Target {
    /// Faces (patches) of bodies.
    Faces(Vec<(BodyIx, PatchId)>),
    /// Edge between two patches (both on the same body).
    Edge {
        /// The body.
        body: BodyIx,
        /// One side.
        a: PatchId,
        /// The other side.
        b: PatchId,
    },
    /// Point (snapped to the nearest edge node, or any boundary node).
    Vertex {
        /// The body.
        body: BodyIx,
        /// Position, mm.
        at: Point3,
    },
    /// Whole bodies (body loads).
    Bodies(Vec<BodyIx>),
}

impl Target {
    /// The placeholder a document-side item stores until it is resolved (FEM-13).
    pub fn unresolved() -> Target {
        Target::Faces(Vec::new())
    }
}

/// Bit mask of constrained axes: 1 = x/radial, 2 = y/tangential, 4 = z/axial.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Axes(pub u8);

impl Axes {
    /// All three axes.
    pub const ALL: Axes = Axes(0b111);
}

/// Frame of a per-axis constraint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Frame {
    /// World axes.
    Global,
    /// Custom axes (columns).
    Custom(DMat3),
}

/// A structural constraint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Constraint {
    /// Fixed displacement (zero) on some axes.
    Fixed {
        /// Where.
        target: Target,
        /// Which axes.
        axes: Axes,
        /// In which frame.
        frame: Frame,
    },
    /// Cylindrical face; frame from `PatchInfo::Cylinder` (FEM-15).
    Pin {
        /// Where.
        target: Target,
        /// Radial motion fixed.
        radial: bool,
        /// Rotation about the axis fixed.
        tangential: bool,
        /// Axial motion fixed.
        axial: bool,
    },
    /// No motion along the face normal.
    Frictionless {
        /// Where.
        target: Target,
    },
    /// Planar faces only (frictionless on a symmetry plane).
    Symmetry {
        /// Where.
        target: Target,
    },
    /// Prescribed displacement, mm (`None`: free).
    Prescribed {
        /// Where.
        target: Target,
        /// In which frame.
        frame: Frame,
        /// Per axis, mm.
        value: [Option<f64>; 3],
    },
}

impl Constraint {
    /// The constraint's target.
    pub fn target(&self) -> &Target {
        match self {
            Constraint::Fixed { target, .. }
            | Constraint::Pin { target, .. }
            | Constraint::Frictionless { target }
            | Constraint::Symmetry { target }
            | Constraint::Prescribed { target, .. } => target,
        }
    }

    /// Mutable access to the target (filled by the resolver).
    pub fn target_mut(&mut self) -> &mut Target {
        match self {
            Constraint::Fixed { target, .. }
            | Constraint::Pin { target, .. }
            | Constraint::Frictionless { target }
            | Constraint::Symmetry { target }
            | Constraint::Prescribed { target, .. } => target,
        }
    }
}

/// Direction of a force.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Direction {
    /// A fixed vector (normalised by the discretisation).
    Vector(Vec3),
    /// Along the outward face normal (force only).
    Normal,
}

/// A structural load. Units: N, MPa, N·mm, mm/s², rad/s, K.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Load {
    /// Total force on a region, N.
    Force {
        /// Where.
        target: Target,
        /// Magnitude, N.
        total: f64,
        /// Direction.
        dir: Direction,
    },
    /// Pressure, MPa (positive pushes in).
    Pressure {
        /// Where.
        target: Target,
        /// MPa.
        p: f64,
    },
    /// Bearing load on a cylindrical face (cosine distribution on the loaded half).
    Bearing {
        /// Where.
        target: Target,
        /// Magnitude, N.
        total: f64,
        /// Direction.
        dir: Vec3,
    },
    /// Remote force and moment through a distributing coupling.
    RemoteForce {
        /// Coupled region.
        target: Target,
        /// Point of application, mm.
        point: Point3,
        /// Force, N.
        force: Vec3,
        /// Moment, N·mm.
        moment: Vec3,
    },
    /// Moment about the region centroid, N·mm.
    Moment {
        /// Where.
        target: Target,
        /// N·mm.
        moment: Vec3,
    },
    /// Gravity, mm/s² (default (0, 0, −9806.65)).
    Gravity {
        /// Acceleration.
        accel: Vec3,
    },
    /// Linear acceleration of the whole model, mm/s².
    LinearAccel {
        /// Acceleration.
        accel: Vec3,
    },
    /// Rigid rotation (centrifugal and angular-acceleration loads).
    Rotation {
        /// A point on the axis, mm.
        origin: Point3,
        /// Axis direction.
        axis: Vec3,
        /// Angular velocity, rad/s.
        omega: f64,
        /// Angular acceleration, rad/s².
        alpha: f64,
    },
    /// Uniform temperature change of bodies, K (FEM-20).
    Temperature {
        /// The bodies.
        bodies: Vec<BodyIx>,
        /// ΔT, K.
        delta: f64,
    },
}

impl Load {
    /// Standard gravity along −Z, mm/s².
    pub const STANDARD_GRAVITY: f64 = 9806.65;

    /// The load's region, if it has one (body loads such as gravity act on every body).
    pub fn target(&self) -> Option<&Target> {
        match self {
            Load::Force { target, .. }
            | Load::Pressure { target, .. }
            | Load::Bearing { target, .. }
            | Load::RemoteForce { target, .. }
            | Load::Moment { target, .. } => Some(target),
            Load::Gravity { .. }
            | Load::LinearAccel { .. }
            | Load::Rotation { .. }
            | Load::Temperature { .. } => None,
        }
    }

    /// Mutable access to the region (filled by the resolver).
    pub fn target_mut(&mut self) -> Option<&mut Target> {
        match self {
            Load::Force { target, .. }
            | Load::Pressure { target, .. }
            | Load::Bearing { target, .. }
            | Load::RemoteForce { target, .. }
            | Load::Moment { target, .. } => Some(target),
            Load::Gravity { .. }
            | Load::LinearAccel { .. }
            | Load::Rotation { .. }
            | Load::Temperature { .. } => None,
        }
    }

    /// True if the load needs a picked region (face, edge or vertex) to act on.
    pub fn needs_target(&self) -> bool {
        self.target().is_some()
    }
}

/// One load case in patch terms (what the solver sees).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoadCase {
    /// Display name.
    pub name: String,
    /// Constraints.
    pub constraints: Vec<Constraint>,
    /// Loads.
    pub loads: Vec<Load>,
}

/// Contact behaviour (P1: `Bonded` only; the others are FEM-21).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ContactKind {
    /// Tied surfaces.
    Bonded,
    /// May open, no friction.
    Separation,
    /// Frictionless sliding, no opening.
    Sliding,
    /// Coulomb friction.
    Frictional {
        /// Friction coefficient.
        mu: f64,
    },
}

/// A contact between two regions of different bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContactPair {
    /// One side.
    pub a: Target,
    /// The other side.
    pub b: Target,
    /// Behaviour.
    pub kind: ContactKind,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn targets_and_serde() {
        let mut c = Constraint::Fixed {
            target: Target::unresolved(),
            axes: Axes::ALL,
            frame: Frame::Custom(DMat3::IDENTITY),
        };
        *c.target_mut() = Target::Faces(vec![(BodyIx(0), PatchId(3))]);
        assert_eq!(c.target(), &Target::Faces(vec![(BodyIx(0), PatchId(3))]));
        let g = Load::Gravity {
            accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
        };
        assert!(!g.needs_target());
        let f = Load::Force {
            target: Target::unresolved(),
            total: 100.0,
            dir: Direction::Normal,
        };
        assert!(f.needs_target());
        let case = LoadCase {
            name: "Case".into(),
            constraints: vec![c],
            loads: vec![g, f],
        };
        let json = serde_json::to_string(&case).unwrap();
        assert_eq!(serde_json::from_str::<LoadCase>(&json).unwrap(), case);
    }
}
