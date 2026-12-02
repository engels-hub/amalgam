//! `solid.thread` (S04 SOL-25): Fusion's Thread command on cylindrical faces.
//!
//! - **Faces.** Any cylindrical face: a rod (convex: an external thread, cut into the rod) or a
//!   hole (concave: an internal thread, cut into the hole's wall). Several faces make one
//!   feature, one thread each.
//! - **Size.** A table size ([`ThreadSize`]: ISO metric coarse / fine, UNC, UNF), or `None` =
//!   the size that fits the face's diameter ([`standards::infer`]; searched in `standard` when
//!   set, else in every table). A rod goes by its major diameter, a hole by its minor diameter
//!   (a tap-drill hole fits).
//! - **Extent.** `full_length` threads the whole face. Otherwise the thread starts `offset`
//!   from the face's start end and runs `length` (clamped to the face, with a warning). The
//!   start end is a free end of the face (the tip of a rod, a hole's entry), the upper end along
//!   the cylinder's axis when both or neither are free; `flip` takes the other end.
//! - **Cosmetic** (default): no geometry; [`super::cosmetic_threads`] lists the face with its
//!   size and length, as for tapped holes. **Modeled:** the BREP-11 groove
//!   ([`amg_brep::thread`], the same helper tapped holes use) is cut from the face's body. A
//!   free end lets the groove run out past it (`Through`); a closed end (a shoulder, a blind
//!   hole's bottom) stops the groove half a pitch before it (`Blind`), so nothing past the face
//!   is cut. When the face is not at the thread's blank diameter (a rod larger than the major
//!   diameter, a hole smaller than the minor diameter, or any print `clearance`), the thread's
//!   length is first turned to the blank diameter (the "blank" tool, fused with the groove), so
//!   the crests are the standard's. A larger hole or a thinner rod keeps its own diameter
//!   (truncated crests, as a real tap or die gives).
//! - **Clearance** (QUESTIONS #53): radial mm; an internal thread grows by it, an external one
//!   shrinks by it (`ThreadSpec::offset` = ±clearance), so every diameter moves by 2 ×
//!   clearance.
//! - **Handedness:** `right_handed` (default) or left.
//! - **Naming** (naming note §5.2): `Thread#k` (k = groove profile edge 0..3, caps 4/5) and
//!   `ThreadBlank#0`, from `Selection(key)` of the picked face.

mod build;
pub(crate) mod dialog;

use amg_brep::FaceId;
use amg_doc::{
    BodyGeom, BodyId, Dependency, Design, Dim, Evaluated, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, TopoRef, register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{SolidTool, ToolBody, apply_body_op};
use super::error::SolidError;
use super::face_ops::face_inputs;
use super::hole::CosmeticThread;
use super::standards::{self, ThreadSize, ThreadStandard};

pub use build::{FaceAxis, face_axis};

/// `solid.thread`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Thread {
    /// Cylindrical faces (rods or holes).
    pub faces: Vec<TopoRef>,
    /// The size; `None` = from each face's diameter.
    #[serde(default)]
    pub size: Option<ThreadSize>,
    /// The table to infer the size from when `size` is `None`; `None` = every table.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standard: Option<ThreadStandard>,
    /// Model the thread geometry instead of a cosmetic thread.
    #[serde(default)]
    pub modeled: bool,
    /// Thread the whole face (`length` and `offset` unused).
    #[serde(default = "yes")]
    pub full_length: bool,
    /// Thread length (mm) when not full length.
    pub length: Expr,
    /// Distance of the thread's start from the face's start end (mm) when not full length.
    pub offset: Expr,
    /// Right-handed (default) or left-handed.
    #[serde(default = "yes")]
    pub right_handed: bool,
    /// Radial print allowance (mm, ≥ 0; QUESTIONS #53).
    #[serde(default = "zero_mm")]
    pub clearance: Expr,
    /// Start from the face's other end.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip: bool,
}

fn yes() -> bool {
    true
}

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn zero_mm() -> Expr {
    ex("0 mm")
}

impl Thread {
    /// A cosmetic, full-length, right-handed thread on `faces`, its size from each face's
    /// diameter.
    #[must_use]
    pub fn new(faces: Vec<TopoRef>) -> Thread {
        Thread {
            faces,
            size: None,
            standard: None,
            modeled: false,
            full_length: true,
            length: ex("10 mm"),
            offset: zero_mm(),
            right_handed: true,
            clearance: zero_mm(),
            flip: false,
        }
    }

    /// The same thread, modeled.
    #[must_use]
    pub fn modeled(mut self) -> Thread {
        self.modeled = true;
        self
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

impl SolidTool for Thread {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        if !self.modeled {
            return Err(invalid(
                "modeled",
                "a cosmetic thread has no geometry to copy; model it first",
            ));
        }
        let mut scratch = FeatureOutput::default();
        build::tool(ctx, self, &mut scratch)
    }
}

impl Feature for Thread {
    fn inputs(&self) -> Vec<Dependency> {
        face_inputs(&self.faces)
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.length, &self.offset, &self.clearance]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        vec![
            (&mut self.length, Dim::LENGTH),
            (&mut self.offset, Dim::LENGTH),
            (&mut self.clearance, Dim::LENGTH),
        ]
    }

    /// An empty face list is valid data (the dialog's defaults before the first pick) and fails
    /// in compute.
    fn validate(&self) -> Result<(), FeatureError> {
        if let Some(size) = &self.size
            && standards::lookup(size).is_none()
        {
            return Err(SolidError::UnknownThread(size.designation.clone()).into());
        }
        if self.faces.iter().any(|f| f.kind != amg_doc::TopoKind::Face) {
            return Err(invalid("faces", "select cylindrical faces"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        if !self.modeled {
            // Cosmetic: check the faces and sizes now (so a bad pick shows on the feature), but
            // change no geometry.
            build::sites(ctx, self, &mut out)?;
            return Ok(out);
        }
        for tool in build::tools_per_body(ctx, self, &mut out)? {
            apply_body_op(ctx, tool, &mut out)?;
        }
        Ok(out)
    }
}

register_feature!(Thread, "solid.thread", version = 1);
crate::register_tool!(Thread, "solid.thread");

// ---- cosmetic threads ------------------------------------------------------------------------

/// The cosmetic threads of the `solid.thread` features of `eval` (appended to `out`): every
/// picked face that still resolves, with its (inferred) size and threaded length.
pub(crate) fn cosmetic(design: &Design, eval: &Evaluated, out: &mut Vec<CosmeticThread>) {
    let k = amg_doc::naming::default_kernel();
    let tol = amg_core::Tolerance::default();
    let units = &design.meta().default_units;
    let length = |e: &Expr| {
        design
            .params()
            .resolve(e, amg_core::Dimension::LENGTH, units)
            .ok()
            .map(|r| r.value)
    };
    for node in design.timeline().nodes() {
        let Some(t) = node.feature.downcast_ref::<Thread>() else {
            continue;
        };
        if t.modeled {
            continue;
        }
        for r in &t.faces {
            let rec = amg_doc::naming::resolve(eval, k, &tol, r);
            let Some(res) = rec.result.ok().and_then(|v| v.first().copied()) else {
                continue;
            };
            let Some(BodyGeom::Solid(s)) = eval.body(res.body).map(|b| &b.geom) else {
                continue;
            };
            let Some(shape) = s.brep() else { continue };
            let Ok(axis) = face_axis(k, shape, FaceId(res.index)) else {
                continue;
            };
            let size = match &t.size {
                Some(s) => Some(s.clone()),
                None => standards::infer(2.0 * axis.radius, axis.internal, t.standard),
            };
            let Some(size) = size else { continue };
            let span = axis.hi - axis.lo;
            let len = if t.full_length {
                span
            } else {
                let off = length(&t.offset).unwrap_or(0.0).max(0.0);
                length(&t.length).unwrap_or(span).min(span - off).max(0.0)
            };
            out.push(CosmeticThread {
                body: res.body,
                face: FaceId(res.index),
                size,
                length: len,
                feature: node.id,
            });
        }
    }
}

/// The picked faces of `t` that resolve in `eval`, as `(body, face)`.
#[must_use]
pub fn thread_faces(t: &Thread, eval: &Evaluated) -> Vec<(BodyId, FaceId)> {
    let k = amg_doc::naming::default_kernel();
    let tol = amg_core::Tolerance::default();
    t.faces
        .iter()
        .filter_map(|r| {
            amg_doc::naming::resolve(eval, k, &tol, r)
                .result
                .ok()
                .and_then(|v| v.first().copied())
                .map(|x| (x.body, FaceId(x.index)))
        })
        .collect()
}
