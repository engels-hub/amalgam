//! 2D export of sketches and planar faces to DXF and SVG (IO-08, S12 §10).
//!
//! A [`Drawing2d`] is a list of named layers holding sketch curves ([`Curve2`]). Build one from a
//! sketch ([`sketch_drawing`]) or, with cargo feature `brep`, from a planar B-rep face
//! (`face_drawing`), then write it with [`write_dxf`] or [`write_svg`].
//!
//! Coordinates in a [`Drawing2d`] are always **mm** (the project convention), y up.
//! [`Drawing2d::unit`] is the unit a DXF file is written in (and declares in `$INSUNITS`); SVG
//! files are always in mm.
//!
//! Output is deterministic: the same drawing gives the same bytes.

mod dxf;
mod flatten;
mod source;
mod svg;

use amg_core::units::LengthUnit;
use amg_mesh::Rgba8;
use amg_sketch::geom::Curve2;

use crate::error::IoError;

pub use dxf::write_dxf;
#[cfg(feature = "brep")]
pub use source::face_drawing;
pub use source::{CONSTRUCTION_LAYER, HOLES_LAYER, OUTLINE_LAYER, SKETCH_LAYER, sketch_drawing};
pub use svg::write_svg;

/// Largest distance, mm, between a curve and the polyline written where a format cannot hold the
/// curve itself (S12 §10 allows 1e-3 mm; half of it is used).
const FLATTEN_TOL_MM: f64 = 5e-4;

/// DXF file version.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DxfVersion {
    /// AutoCAD R12 (`AC1009`): ellipses and splines become polylines.
    R12,
    /// AutoCAD 2000 (`AC1015`): native `ELLIPSE` and `SPLINE`.
    R2000,
}

/// One layer of a drawing.
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// Layer name (DXF layer, SVG group id). Characters a format does not allow become `_`.
    pub name: String,
    /// Display colour. DXF gets the nearest AutoCAD Color Index colour.
    pub color: Rgba8,
    /// Construction (reference) geometry; SVG draws it dashed.
    pub construction: bool,
    /// The curves, in mm, in drawing order.
    pub curves: Vec<Curve2>,
}

/// A 2D drawing.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing2d {
    /// The unit DXF files are written in. The curves are in mm whatever this says.
    pub unit: LengthUnit,
    /// The layers.
    pub layers: Vec<Layer>,
}

impl Drawing2d {
    /// An error unless there is at least one curve and every curve is finite and
    /// non-degenerate enough to be written.
    fn validate(&self) -> Result<(), IoError> {
        if self.layers.iter().all(|l| l.curves.is_empty()) {
            return Err(invalid("the drawing has no curves"));
        }
        for layer in &self.layers {
            for (i, curve) in layer.curves.iter().enumerate() {
                if !writable(curve) {
                    return Err(invalid(format!(
                        "curve {i} of layer \"{}\" is degenerate or not finite",
                        layer.name
                    )));
                }
            }
        }
        Ok(())
    }
}

fn invalid(message: impl Into<String>) -> IoError {
    IoError::InvalidScene {
        message: message.into(),
    }
}

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

fn writable(curve: &Curve2) -> bool {
    match curve {
        Curve2::Line(s) => s.a.is_finite() && s.b.is_finite(),
        Curve2::Circle(c) => c.center.is_finite() && positive(c.radius),
        Curve2::Arc(a) => {
            a.center.is_finite()
                && positive(a.radius)
                && a.start_angle.is_finite()
                && a.sweep.is_finite()
                && a.sweep != 0.0
        }
        Curve2::Ellipse(e) => {
            e.center.is_finite()
                && e.major.is_finite()
                && positive(e.semi_major())
                && positive(e.minor_radius)
                && e.t0.is_finite()
                && e.t1.is_finite()
                && e.span() > 0.0
        }
        // `BSpline2` is validated when it is built.
        Curve2::BSpline(b) => positive(b.span()),
    }
}

/// `base` itself, or `base_2`, `base_3`, … (cut to `max` bytes; `base` is ASCII when `max` is
/// set) so that it differs from every name in `used`, ignoring ASCII case.
fn unique_name(base: &str, used: &mut Vec<String>, max: Option<usize>) -> String {
    let mut n = 1usize;
    loop {
        let suffix = if n == 1 {
            String::new()
        } else {
            format!("_{n}")
        };
        let keep = max.map_or(base.len(), |m| base.len().min(m - suffix.len()));
        let name = format!("{}{suffix}", &base[..keep]);
        if !used.iter().any(|u| u.eq_ignore_ascii_case(&name)) {
            used.push(name.clone());
            return name;
        }
        n += 1;
    }
}
