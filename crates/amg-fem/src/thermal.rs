//! Thermal boundary conditions (FEM-01 data; the thermal solver is FEM-09).

use serde::{Deserialize, Serialize};

use crate::BodyIx;
use crate::model::Target;

/// A thermal boundary condition. Units: K, mW/mm², mW, mW/(mm²·K).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ThermalBc {
    /// Fixed temperature.
    Temperature {
        /// Where.
        target: Target,
        /// K.
        t: f64,
    },
    /// Heat flux into the face.
    HeatFlux {
        /// Where.
        target: Target,
        /// mW/mm².
        q: f64,
    },
    /// Internal heat generation.
    HeatSource {
        /// The bodies.
        bodies: Vec<BodyIx>,
        /// Total power, mW.
        power: f64,
    },
    /// Convection to ambient.
    Convection {
        /// Where.
        target: Target,
        /// Film coefficient, mW/(mm²·K).
        h: f64,
        /// Ambient temperature, K.
        t_ambient: f64,
    },
    /// Radiation to ambient.
    Radiation {
        /// Where.
        target: Target,
        /// Emissivity 0..1.
        emissivity: f64,
        /// Ambient temperature, K.
        t_ambient: f64,
    },
}

/// One thermal load case.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThermalCase {
    /// Display name.
    pub name: String,
    /// Boundary conditions.
    pub bcs: Vec<ThermalBc>,
}
