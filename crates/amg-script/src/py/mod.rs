//! `amalgam._native`: the pyo3 layer of the Python API (S18 SCR-01, feature `python`).
//!
//! This module only converts values and calls [`crate::host`] and [`crate::ops`]; no geometry
//! logic lives here (S18 Design 1). The pure-Python package `amalgam` (`python/amalgam/`)
//! re-exports these classes.
//!
//! - Units: floats are internal units (mm, mm², mm³, rad, g, s); strings are expressions with
//!   explicit units (S18 Design 9).
//! - Every call that can compute (open, save, recompute, evaluated reads, export, properties)
//!   runs with the GIL released and polls Ctrl+C every 50 ms ([`blocking::run`]): a
//!   `KeyboardInterrupt` cancels the work and is raised; the document stays usable.
//! - Errors map to one hierarchy rooted at `amalgam.AmalgamError` ([`errors`]).

mod blocking;
mod bodies;
mod convert;
mod doc;
mod errors;
mod features;
mod params;
mod select;
mod sketch;
mod timeline;

use pyo3::prelude::*;

pub use doc::PyDocument;

/// `amalgam.api_level`: bumped on any breaking change of the Python API.
pub const API_LEVEL: u32 = 1;

/// Fills the `amalgam._native` module. Used by the wheel ([`native`]) and, later, by the
/// embedded interpreter (SCR-03).
///
/// # Errors
/// A broken feature registry (a build error), or a failure to add an attribute.
pub fn init_module(m: &Bound<'_, PyModule>) -> PyResult<()> {
    crate::link().map_err(|e| errors::AmalgamError::new_err(e.to_string()))?;
    m.add("API_LEVEL", API_LEVEL)?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    errors::register(m)?;
    m.add_class::<PyDocument>()?;
    m.add_class::<doc::PyTransaction>()?;
    m.add_class::<params::PyParams>()?;
    m.add_class::<params::PyParam>()?;
    m.add_class::<timeline::PyTimeline>()?;
    m.add_class::<timeline::PyFeature>()?;
    m.add_class::<features::PyFeatures>()?;
    m.add_class::<features::PyCreator>()?;
    m.add_class::<bodies::PyBodies>()?;
    m.add_class::<bodies::PyBody>()?;
    m.add_class::<select::PySelection>()?;
    m.add_class::<select::PyEntity>()?;
    m.add_class::<select::PyFace>()?;
    m.add_class::<select::PyEdge>()?;
    m.add_class::<select::PyVertex>()?;
    m.add_class::<select::PyFaceGroup>()?;
    m.add_class::<sketch::PySketches>()?;
    m.add_class::<sketch::PySketch>()?;
    m.add_class::<sketch::PySketchEdit>()?;
    m.add_class::<sketch::PySketchEntity>()?;
    m.add_class::<sketch::PySketchConstraint>()?;
    m.add_class::<sketch::PyDimension>()?;
    m.add_class::<sketch::PyShape>()?;
    m.add_class::<sketch::PyProfile>()?;
    m.add_function(wrap_pyfunction!(registered_kinds, m)?)?;
    m.add_function(wrap_pyfunction!(units, m)?)?;
    m.add_function(wrap_pyfunction!(select::measure, m)?)?;
    Ok(())
}

/// The registered feature kinds (`"solid.box"`, `"mesh.shell"`, ...), sorted: what
/// `{"AddFeature": {"feature": {"kind": ...}}}` accepts.
#[pyfunction]
fn registered_kinds() -> Vec<String> {
    let mut kinds: Vec<String> = amg_doc::registry().kinds().map(str::to_owned).collect();
    kinds.sort_unstable();
    kinds
}

/// The unit symbols parameters accept (`"mm"`, `"deg"`, ...).
#[pyfunction]
fn units() -> Vec<&'static str> {
    amg_core::units::Unit::all()
        .iter()
        .map(|u| u.symbol())
        .collect()
}

/// The extension module of the wheel (`amalgam/_native.pyd`).
#[pymodule]
#[pyo3(name = "_native")]
fn native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    init_module(m)
}
