//! `amalgam.Sketches`, `Sketch`, `SketchEdit` and the sketch handles (S18 SCR-10).
//!
//! Thin conversions over [`crate::sketch`]: `doc.sketches.add(plane)` creates a sketch;
//! `with sketch.edit() as e:` opens a [`SketchEditor`] whose calls change a working copy at once
//! (so they return handles) and whose exit issues one `EditFeature` (one undo entry). If the
//! block raises, nothing is applied; if the edited sketch does not solve, `__exit__` raises
//! `SketchError` with the solver's diagnosis and nothing is applied.

use std::sync::Arc;

use amg_core::Point2;
use amg_doc::{Expr, ExprSrc, FeatureId, SketchId, stub::SketchGeom};
use amg_sketch::{
    ConstraintId, DimensionKind, End, EntityId, EntityKind, Profile, Quantity, Sketch,
};
use pyo3::exceptions::{PyIndexError, PyKeyError, PyTypeError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyFloat, PyInt, PyList, PyString, PyTuple, PyType};

use super::blocking::run;
use super::convert::{to_json, to_py};
use super::doc::PyDocument;
use super::errors::{AmalgamError, ScriptResultExt, field, not_found};
use super::params::PyParam;
use super::select::PyEntity;
use super::timeline::PyFeature;
use crate::ScriptError;
use crate::sketch::{self as sk, CommitReport, PlaneInput, PointArg, SketchEditor, SketchFeature};

/// Name of a solve status.
pub(crate) fn status_name(s: amg_sketch::solve::SolveStatus) -> &'static str {
    use amg_sketch::solve::SolveStatus as S;
    match s {
        S::Converged => "converged",
        S::ConvergedRedundant => "redundant",
        S::Inconsistent => "inconsistent",
        S::DidNotConverge => "did_not_converge",
        S::Cancelled => "cancelled",
    }
}

fn to_pyobj<'py, T: serde::Serialize>(py: Python<'py>, v: &T) -> PyResult<Bound<'py, PyAny>> {
    let v = serde_json::to_value(v).map_err(|e| AmalgamError::new_err(e.to_string()))?;
    to_py(py, &v)
}

// ---- doc.sketches ------------------------------------------------------------------------

/// The sketches of a document (`doc.sketches`), in timeline order. `doc.sketches[0]` is the
/// first sketch, `doc.sketches["Sketch1"]` the one with that name.
#[pyclass(module = "amalgam", name = "Sketches", frozen)]
#[derive(Debug)]
pub struct PySketches {
    pub(crate) doc: Py<PyDocument>,
}

impl PySketches {
    fn ids(&self, py: Python<'_>) -> Vec<FeatureId> {
        let doc = self.doc.bind(py).borrow();
        doc.design()
            .timeline()
            .nodes()
            .filter(|n| n.feature.downcast_ref::<SketchFeature>().is_some())
            .map(|n| n.id)
            .collect()
    }
}

/// The plane of a new sketch from Python: `"xy"`, `"yz"`, `"xz"`, a planar `Face`, or an
/// `EntityRef` dict (a construction plane, an origin plane or a face reference).
fn plane_input(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    plane: &Bound<'_, PyAny>,
) -> PyResult<PlaneInput> {
    if let Ok(s) = plane.cast::<PyString>() {
        let name = s.to_str()?.trim().to_ascii_lowercase();
        return match name.trim_end_matches(" plane") {
            "xy" => Ok(PlaneInput::OriginXY),
            "yz" => Ok(PlaneInput::OriginYZ),
            "xz" | "zx" => Ok(PlaneInput::OriginXZ),
            _ => Err(field(
                py,
                "plane",
                format!("`{name}` is not an origin plane; use \"xy\", \"yz\" or \"xz\""),
            )),
        };
    }
    if let Ok(face) = plane.cast::<PyEntity>() {
        let e = face.get();
        if !e.doc.is(doc) {
            return Err(field(py, "plane", "the face belongs to another document"));
        }
        let h = e.h;
        let r = doc
            .bind(py)
            .borrow_mut()
            .select(py, &[h.revision], move |v| {
                crate::select::to_entity_ref(v, &h)
            })?;
        return Ok(PlaneInput::Ref(r));
    }
    if plane.cast::<PyDict>().is_ok() {
        let r: amg_doc::EntityRef = serde_json::from_value(to_json(plane)?)
            .map_err(|e| field(py, "plane", format!("not an entity reference: {e}")))?;
        return Ok(PlaneInput::Ref(r));
    }
    Err(PyTypeError::new_err(format!(
        "plane must be \"xy\", \"yz\", \"xz\", a Face or a reference dict, not {}",
        plane.get_type().name()?
    )))
}

#[pymethods]
impl PySketches {
    fn __len__(&self, py: Python<'_>) -> usize {
        self.ids(py).len()
    }

    /// The sketch at an index (negative counts from the end) or with a name.
    fn __getitem__(&self, py: Python<'_>, key: &Bound<'_, PyAny>) -> PyResult<PySketch> {
        let ids = self.ids(py);
        if let Ok(name) = key.cast::<PyString>() {
            let name = name.to_str()?;
            let doc = self.doc.bind(py).borrow();
            let timeline = doc.design().timeline();
            return ids
                .iter()
                .find(|id| {
                    timeline
                        .node(**id)
                        .is_some_and(|(_, n)| n.name.as_deref() == Some(name))
                })
                .map(|id| PySketch::new(self.doc.clone_ref(py), *id))
                .ok_or_else(|| PyKeyError::new_err(name.to_owned()));
        }
        let i: isize = key.extract()?;
        let n = ids.len() as isize;
        let at = if i < 0 { i + n } else { i };
        if !(0..n).contains(&at) {
            return Err(PyIndexError::new_err("sketch index out of range"));
        }
        Ok(PySketch::new(self.doc.clone_ref(py), ids[at as usize]))
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyList::new(py, self.all(py))?
            .try_iter()?
            .into_any()
            .unbind())
    }

    /// Every sketch, in timeline order.
    fn all(&self, py: Python<'_>) -> Vec<PySketch> {
        self.ids(py)
            .into_iter()
            .map(|id| PySketch::new(self.doc.clone_ref(py), id))
            .collect()
    }

    /// Adds an empty sketch (one undo entry) on `plane`: `"xy"`, `"yz"`, `"xz"`, a planar
    /// `Face`, or a reference dict. Returns the new `Sketch`.
    #[pyo3(signature = (plane = None, *, name = None))]
    fn add(
        &self,
        py: Python<'_>,
        plane: Option<&Bound<'_, PyAny>>,
        name: Option<String>,
    ) -> PyResult<PySketch> {
        let input = match plane.filter(|p| !p.is_none()) {
            Some(p) => plane_input(py, &self.doc, p)?,
            None => PlaneInput::OriginXY,
        };
        let mut doc = self.doc.bind(py).borrow_mut();
        let context = doc.design().root();
        let out = doc.apply_one(py, sk::new_command(input, context, name))?;
        let id = out
            .created
            .iter()
            .find_map(|c| match c {
                amg_doc::CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .ok_or_else(|| AmalgamError::new_err("the sketch was not created"))?;
        Ok(PySketch::new(self.doc.clone_ref(py), id))
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        format!("<amalgam.Sketches ({})>", self.ids(py).len())
    }
}

// ---- Sketch --------------------------------------------------------------------------------

/// A sketch feature (live handle). Edit it in blocks:
///
/// ```python
/// s = doc.sketches.add("xy")
/// with s.edit() as e:
///     r = e.rectangle((0, 0), (40, 20))
///     e.dimension(r.lines[0], "40 mm")
/// print([p.area for p in s.profiles])
/// ```
///
/// Reads of solved geometry (`profiles`, `status`, `dof`, entity positions) recompute first.
#[pyclass(module = "amalgam", name = "Sketch", frozen)]
#[derive(Debug)]
pub struct PySketch {
    pub(crate) doc: Py<PyDocument>,
    pub(crate) id: FeatureId,
}

impl PySketch {
    pub(crate) fn new(doc: Py<PyDocument>, id: FeatureId) -> PySketch {
        PySketch { doc, id }
    }

    /// Runs `f` on the stored (committed) sketch feature.
    fn with_feature<R>(&self, py: Python<'_>, f: impl FnOnce(&SketchFeature) -> R) -> PyResult<R> {
        let doc = self.doc.bind(py).borrow();
        let (feat, _) = sk::sketch_feature(doc.design(), self.id).py_err(py)?;
        Ok(f(feat))
    }

    /// The solved geometry of the current revision (recomputes first).
    fn geom(&self, py: Python<'_>) -> PyResult<Arc<SketchGeom>> {
        solved(py, &self.doc, self.id)
    }
}

/// The solved geometry of sketch `id` (recomputing first).
fn solved(py: Python<'_>, doc: &Py<PyDocument>, id: FeatureId) -> PyResult<Arc<SketchGeom>> {
    let eval = doc.bind(py).borrow_mut().evaluated(py)?;
    eval.sketch(SketchId(id)).cloned().ok_or_else(|| {
        not_found(
            py,
            "solved sketch (is it rolled back, suppressed or failing?)",
            format!("#{}", id.0),
        )
    })
}

#[pymethods]
impl PySketch {
    /// The feature id.
    #[getter]
    fn id(&self) -> u64 {
        self.id.0
    }

    /// The timeline feature.
    #[getter]
    fn feature(&self, py: Python<'_>) -> PyFeature {
        PyFeature::new(self.doc.clone_ref(py), self.id)
    }

    /// The feature name (as `feature.name`).
    #[getter]
    fn name(&self, py: Python<'_>) -> PyResult<String> {
        let doc = self.doc.bind(py).borrow();
        doc.design()
            .timeline()
            .node(self.id)
            .map(|(_, n)| {
                n.name
                    .clone()
                    .unwrap_or_else(|| n.feature.kind().to_owned())
            })
            .ok_or_else(|| not_found(py, "sketch", format!("#{}", self.id.0)))
    }

    /// The plane input: `"xy"`, `"yz"`, `"xz"`, or the reference dict.
    #[getter]
    fn plane<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let plane = self.with_feature(py, |f| f.plane.clone())?;
        match plane {
            PlaneInput::OriginXY => Ok(PyString::new(py, "xy").into_any()),
            PlaneInput::OriginYZ => Ok(PyString::new(py, "yz").into_any()),
            PlaneInput::OriginXZ => Ok(PyString::new(py, "xz").into_any()),
            PlaneInput::Ref(r) => to_pyobj(py, &r),
        }
    }

    /// Opens an edit block: `with sketch.edit() as e: ...`. Every call inside changes a
    /// working copy at once; leaving the block applies it as one undo entry `label`. If the
    /// block raises nothing is applied; if the edited sketch does not solve, leaving it raises
    /// `SketchError` (with the solver's diagnosis) and nothing is applied.
    #[pyo3(signature = (label = "Edit Sketch"))]
    fn edit(&self, py: Python<'_>, label: &str) -> PySketchEdit {
        PySketchEdit {
            doc: self.doc.clone_ref(py),
            id: self.id,
            label: label.to_owned(),
            editor: None,
            report: None,
            used: false,
        }
    }

    /// Every entity of the committed sketch, in id order.
    #[getter]
    fn entities(&self, py: Python<'_>) -> PyResult<Vec<PySketchEntity>> {
        let doc = self.doc.clone_ref(py);
        let id = self.id;
        self.with_feature(py, |f| {
            f.sketch
                .entities()
                .map(|(e, _)| PySketchEntity::of(&doc, py, id, &f.sketch, e))
                .collect::<Option<Vec<_>>>()
                .unwrap_or_default()
        })
    }

    /// The points of the committed sketch.
    #[getter]
    fn points(&self, py: Python<'_>) -> PyResult<Vec<PySketchEntity>> {
        Ok(self
            .entities(py)?
            .into_iter()
            .filter(|e| e.kind == "point")
            .collect())
    }

    /// The curves (everything but points) of the committed sketch.
    #[getter]
    fn curves(&self, py: Python<'_>) -> PyResult<Vec<PySketchEntity>> {
        Ok(self
            .entities(py)?
            .into_iter()
            .filter(|e| e.kind != "point")
            .collect())
    }

    /// Every constraint and dimension of the committed sketch, in id order.
    #[getter]
    fn constraints(&self, py: Python<'_>) -> PyResult<Vec<PySketchConstraint>> {
        let doc = self.doc.clone_ref(py);
        let id = self.id;
        self.with_feature(py, |f| {
            f.sketch
                .constraints()
                .map(|(c, k)| PySketchConstraint {
                    doc: doc.clone_ref(py),
                    sketch: id,
                    id: c,
                    kind: k.kind.name(),
                    dimension: k.kind.as_dimension().is_some(),
                })
                .collect()
        })
    }

    /// The dimensions (driving and driven) of the committed sketch, in id order.
    #[getter]
    fn dimensions(&self, py: Python<'_>) -> PyResult<Vec<PyDimension>> {
        let doc = self.doc.clone_ref(py);
        let id = self.id;
        self.with_feature(py, |f| {
            f.sketch
                .constraints()
                .filter_map(|(c, k)| {
                    let d = k.kind.as_dimension()?;
                    Some(PyDimension {
                        doc: doc.clone_ref(py),
                        sketch: id,
                        id: c,
                        kind: d.kind.name(),
                    })
                })
                .collect()
        })
    }

    /// The closed regions of the solved sketch (recomputes first), in profile order.
    #[getter]
    fn profiles(&self, py: Python<'_>) -> PyResult<Vec<PyProfile>> {
        let g = self.geom(py)?;
        Ok(g.profiles
            .profiles
            .iter()
            .map(|p| PyProfile::new(&self.doc, py, self.id, &g, p))
            .collect())
    }

    /// Outcome of the last solve: "converged", "redundant", "inconsistent" or
    /// "did_not_converge" (recomputes first). A sketch that does not solve keeps its last
    /// good geometry; `feature.messages` has the diagnosis.
    #[getter]
    fn status(&self, py: Python<'_>) -> PyResult<&'static str> {
        Ok(status_name(self.geom(py)?.report.status))
    }

    /// Remaining degrees of freedom of the solved sketch (0: fully constrained).
    #[getter]
    fn dof(&self, py: Python<'_>) -> PyResult<u32> {
        let g = self.geom(py)?;
        let s = Arc::clone(&g.sketch);
        run(py, move |_| {
            sk::dof(&s).ok_or(ScriptError::NotFound {
                what: "DOF analysis",
                name: "sketch".to_owned(),
            })
        })
    }

    /// True if the sketch solves cleanly and has no degree of freedom left.
    #[getter]
    fn fully_constrained(&self, py: Python<'_>) -> PyResult<bool> {
        Ok(self.status(py)? == "converged" && self.dof(py)? == 0)
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other
            .cast::<PySketch>()
            .is_ok_and(|o| o.get().doc.is(&self.doc) && o.get().id == self.id)
    }

    fn __hash__(&self) -> u64 {
        self.id.0
    }

    fn __repr__(&self) -> String {
        format!("<amalgam.Sketch #{}>", self.id.0)
    }
}

// ---- SketchEdit ------------------------------------------------------------------------------

/// An edit block (`with sketch.edit() as e:`). Coordinates are sketch-plane millimetres;
/// points are `(x, y)` tuples or point handles. Every method returns handles at once.
#[pyclass(module = "amalgam", name = "SketchEdit")]
#[derive(Debug)]
pub struct PySketchEdit {
    doc: Py<PyDocument>,
    id: FeatureId,
    label: String,
    editor: Option<SketchEditor>,
    report: Option<CommitReport>,
    used: bool,
}

fn point2(py: Python<'_>, what: &str, o: &Bound<'_, PyAny>) -> PyResult<Point2> {
    let (x, y): (f64, f64) = o
        .extract()
        .map_err(|_| field(py, what, "expected an (x, y) pair of numbers"))?;
    Ok(Point2::new(x, y))
}

impl PySketchEdit {
    fn editor(&mut self) -> PyResult<&mut SketchEditor> {
        self.editor.as_mut().ok_or_else(|| {
            AmalgamError::new_err("the edit block is not open; use `with sketch.edit() as e:`")
        })
    }

    /// An entity id of this sketch from a handle.
    fn entity(&self, py: Python<'_>, what: &str, o: &Bound<'_, PyAny>) -> PyResult<EntityId> {
        let e = o.cast::<PySketchEntity>().map_err(|_| {
            field(
                py,
                what,
                format!("expected a sketch entity, got {}", type_name(o)),
            )
        })?;
        let e = e.get();
        if !e.doc.is(&self.doc) || e.sketch != self.id {
            return Err(field(py, what, "the entity belongs to another sketch"));
        }
        Ok(e.id)
    }

    fn point_arg(&self, py: Python<'_>, what: &str, o: &Bound<'_, PyAny>) -> PyResult<PointArg> {
        if o.cast::<PySketchEntity>().is_ok() {
            Ok(PointArg::Entity(self.entity(py, what, o)?))
        } else {
            Ok(PointArg::At(point2(py, what, o)?))
        }
    }

    fn handle(&self, py: Python<'_>, id: EntityId) -> PyResult<PySketchEntity> {
        let ed = self
            .editor
            .as_ref()
            .ok_or_else(|| AmalgamError::new_err("closed"))?;
        PySketchEntity::of(&self.doc, py, self.id, ed.sketch(), id)
            .ok_or_else(|| AmalgamError::new_err("the new entity is missing"))
    }

    fn shape(
        &self,
        py: Python<'_>,
        built: &amg_sketch::Built,
        center: Option<EntityId>,
    ) -> PyResult<PyShape> {
        let ed = self
            .editor
            .as_ref()
            .ok_or_else(|| AmalgamError::new_err("closed"))?;
        let s = ed.sketch();
        let entities = built
            .entities
            .iter()
            .map(|&e| self.handle(py, e))
            .collect::<PyResult<Vec<_>>>()?;
        let constraints = built
            .constraints
            .iter()
            .filter_map(|&c| {
                let k = s.constraint(c)?;
                Some(PySketchConstraint {
                    doc: self.doc.clone_ref(py),
                    sketch: self.id,
                    id: c,
                    kind: k.kind.name(),
                    dimension: k.kind.as_dimension().is_some(),
                })
            })
            .collect();
        let center = center.map(|c| self.handle(py, c)).transpose()?;
        Ok(PyShape {
            entities,
            constraints,
            center,
        })
    }

    fn constraint_handle(&self, py: Python<'_>, c: ConstraintId) -> PyResult<PySketchConstraint> {
        let ed = self
            .editor
            .as_ref()
            .ok_or_else(|| AmalgamError::new_err("closed"))?;
        let k = ed
            .sketch()
            .constraint(c)
            .ok_or_else(|| AmalgamError::new_err("the new constraint is missing"))?;
        Ok(PySketchConstraint {
            doc: self.doc.clone_ref(py),
            sketch: self.id,
            id: c,
            kind: k.kind.name(),
            dimension: k.kind.as_dimension().is_some(),
        })
    }
}

fn type_name(o: &Bound<'_, PyAny>) -> String {
    o.get_type()
        .name()
        .map_or_else(|_| "?".to_owned(), |n| n.to_string())
}

/// A dimension value from Python: `None` (the current value), a `str` expression, a number
/// (mm or rad, written as a literal with that unit), or a `Param`.
fn dim_expr(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    value: Option<&Bound<'_, PyAny>>,
    q: Quantity,
) -> PyResult<Option<Expr>> {
    let Some(v) = value.filter(|v| !v.is_none()) else {
        return Ok(None);
    };
    if let Ok(s) = v.cast::<PyString>() {
        return Ok(Some(Expr::Inline(ExprSrc(s.to_str()?.to_owned()))));
    }
    if let Ok(p) = v.cast::<PyParam>() {
        let p = p.borrow();
        if !p.doc_is(doc) {
            return Err(field(
                py,
                "expr",
                "the parameter belongs to another document",
            ));
        }
        return Ok(Some(Expr::Param(p.id)));
    }
    if v.cast::<PyFloat>().is_ok() || v.cast::<PyInt>().is_ok() {
        let x: f64 = v.extract()?;
        if !x.is_finite() {
            return Err(field(py, "expr", format!("{x} is not a finite number")));
        }
        return Ok(Some(sk::literal(x, q)));
    }
    Err(field(
        py,
        "expr",
        format!(
            "expected an expression string, a number or a Param, got {}",
            type_name(v)
        ),
    ))
}

#[pymethods]
impl PySketchEdit {
    fn __enter__<'py>(
        mut slf: PyRefMut<'py, Self>,
        py: Python<'py>,
    ) -> PyResult<PyRefMut<'py, Self>> {
        if slf.used {
            return Err(AmalgamError::new_err(
                "an edit block can be used once; call sketch.edit() again",
            ));
        }
        let editor = {
            let doc = slf.doc.bind(py).borrow();
            SketchEditor::open(doc.design(), slf.id).py_err(py)?
        };
        slf.editor = Some(editor);
        slf.used = true;
        Ok(slf)
    }

    /// Applies the block (one undo entry) unless it raised. Never suppresses the exception.
    #[pyo3(signature = (exc_type = None, _exc = None, _tb = None))]
    fn __exit__(
        &mut self,
        py: Python<'_>,
        exc_type: Option<&Bound<'_, PyType>>,
        _exc: Option<&Bound<'_, PyAny>>,
        _tb: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<bool> {
        let Some(editor) = self.editor.take() else {
            return Ok(false);
        };
        if exc_type.is_some_and(|t| !t.is_none()) {
            return Ok(false);
        }
        let label = self.label.clone();
        let mut doc = self.doc.bind(py).borrow_mut();
        let inner = &mut doc.doc;
        let report = run(py, move |_| editor.commit(inner, &label))?;
        self.report = Some(report);
        Ok(false)
    }

    /// The sketch being edited.
    #[getter]
    fn sketch(&self, py: Python<'_>) -> PySketch {
        PySketch::new(self.doc.clone_ref(py), self.id)
    }

    /// After the block: `{"committed", "status", "solve_ms", "commit_ms", "edits",
    /// "entities", "constraints"}` (`committed` is False for a block that changed nothing).
    /// `None` before the block ends.
    #[getter]
    fn report<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let Some(r) = &self.report else {
            return Ok(None);
        };
        let d = PyDict::new(py);
        d.set_item("committed", r.committed)?;
        d.set_item("status", r.status.map(status_name))?;
        d.set_item("solve_ms", r.solve_ms)?;
        d.set_item("commit_ms", r.commit_ms)?;
        d.set_item("edits", r.edits)?;
        d.set_item("entities", r.entities)?;
        d.set_item("constraints", r.constraints)?;
        Ok(Some(d))
    }

    /// A free point at `at` = `(x, y)`.
    #[pyo3(signature = (at, *, construction = false))]
    fn point(
        &mut self,
        py: Python<'_>,
        at: &Bound<'_, PyAny>,
        construction: bool,
    ) -> PyResult<PySketchEntity> {
        let p = point2(py, "at", at)?;
        let id = self.editor()?.point(p, construction).py_err(py)?;
        self.handle(py, id)
    }

    /// A line from `a` to `b`, each an `(x, y)` pair (a new point) or a point handle.
    #[pyo3(signature = (a, b, *, construction = false))]
    fn line(
        &mut self,
        py: Python<'_>,
        a: &Bound<'_, PyAny>,
        b: &Bound<'_, PyAny>,
        construction: bool,
    ) -> PyResult<PySketchEntity> {
        let (a, b) = (self.point_arg(py, "a", a)?, self.point_arg(py, "b", b)?);
        let built = self.editor()?.line(a, b, construction).py_err(py)?;
        let id = *built
            .entities
            .last()
            .ok_or_else(|| AmalgamError::new_err("no line"))?;
        self.handle(py, id)
    }

    /// A circle of `radius` about `center` (an `(x, y)` pair or a point handle).
    #[pyo3(signature = (center, radius, *, construction = false))]
    fn circle(
        &mut self,
        py: Python<'_>,
        center: &Bound<'_, PyAny>,
        radius: f64,
        construction: bool,
    ) -> PyResult<PySketchEntity> {
        let c = self.point_arg(py, "center", center)?;
        let built = self.editor()?.circle(c, radius, construction).py_err(py)?;
        let id = *built
            .entities
            .last()
            .ok_or_else(|| AmalgamError::new_err("no circle"))?;
        self.handle(py, id)
    }

    /// An arc from `a` through `through` to `b` (three `(x, y)` pairs). Returns the arc.
    #[pyo3(signature = (a, through, b, *, construction = false))]
    fn arc_3pt(
        &mut self,
        py: Python<'_>,
        a: &Bound<'_, PyAny>,
        through: &Bound<'_, PyAny>,
        b: &Bound<'_, PyAny>,
        construction: bool,
    ) -> PyResult<PySketchEntity> {
        let (a, m, b) = (
            point2(py, "a", a)?,
            point2(py, "through", through)?,
            point2(py, "b", b)?,
        );
        let built = self.editor()?.arc_3pt(a, m, b, construction).py_err(py)?;
        let id = *built
            .entities
            .last()
            .ok_or_else(|| AmalgamError::new_err("no arc"))?;
        self.handle(py, id)
    }

    /// An axis-aligned rectangle from corner `a` to the opposite corner `b`, with horizontal
    /// and vertical constraints. Returns a `SketchShape` (`lines`: bottom, right, top, left
    /// for `a` below-left of `b`).
    #[pyo3(signature = (a, b, *, construction = false))]
    fn rectangle(
        &mut self,
        py: Python<'_>,
        a: &Bound<'_, PyAny>,
        b: &Bound<'_, PyAny>,
        construction: bool,
    ) -> PyResult<PyShape> {
        let (a, b) = (point2(py, "a", a)?, point2(py, "b", b)?);
        let built = self.editor()?.rectangle(a, b, construction).py_err(py)?;
        self.shape(py, &built, None)
    }

    /// An axis-aligned rectangle of `width` × `height` about `center`: corners, lines, H/V
    /// constraints, a construction diagonal and a centre point at its midpoint (`center`).
    #[pyo3(signature = (center, width, height, *, construction = false))]
    fn center_rectangle(
        &mut self,
        py: Python<'_>,
        center: &Bound<'_, PyAny>,
        width: f64,
        height: f64,
        construction: bool,
    ) -> PyResult<PyShape> {
        let c = point2(py, "center", center)?;
        let built = self
            .editor()?
            .center_rectangle(c, width, height, construction)
            .py_err(py)?;
        let center = built.entities.last().copied();
        self.shape(py, &built, center)
    }

    /// A regular polygon with `sides` sides about `center`; its first vertex (`inscribed`) or
    /// first side midpoint (circumscribed) at `center + (radius, 0)`.
    #[pyo3(signature = (center, radius, sides, *, inscribed = true, construction = false))]
    fn polygon(
        &mut self,
        py: Python<'_>,
        center: &Bound<'_, PyAny>,
        radius: f64,
        sides: u32,
        inscribed: bool,
        construction: bool,
    ) -> PyResult<PyShape> {
        let c = point2(py, "center", center)?;
        let built = self
            .editor()?
            .polygon(c, radius, sides, inscribed, construction)
            .py_err(py)?;
        let ed = self.editor()?;
        let center =
            built
                .entities
                .iter()
                .find_map(|&e| match ed.sketch().entity(e).map(|x| &x.kind) {
                    Some(EntityKind::Circle { center, .. }) => Some(*center),
                    _ => None,
                });
        self.shape(py, &built, center)
    }

    /// A geometric constraint: `kind` is "coincident", "point_on", "midpoint",
    /// "horizontal", "vertical", "parallel", "perpendicular", "collinear", "tangent",
    /// "concentric", "equal", "symmetric" (a, b, axis) or "fix"; then its entities. Tangency
    /// and horizontal/vertical variants follow the current geometry.
    #[pyo3(signature = (kind, *entities))]
    fn constraint(
        &mut self,
        py: Python<'_>,
        kind: &str,
        entities: &Bound<'_, PyTuple>,
    ) -> PyResult<PySketchConstraint> {
        let ids = entities
            .iter()
            .map(|e| self.entity(py, "entities", &e))
            .collect::<PyResult<Vec<_>>>()?;
        let ed = self.editor()?;
        let k = sk::constraint_kind(ed.sketch(), kind, &ids).py_err(py)?;
        let c = ed.constraint(k).py_err(py)?;
        self.constraint_handle(py, c)
    }

    /// A driving dimension of `entity` (or of `entity` and `to`), valued `expr`: a string
    /// expression ("8 mm", "d", "w / 2"), a number (mm, or rad for angles), a `Param`, or
    /// `None` for the current value. `kind` overrides the choice ("distance", "horizontal",
    /// "vertical", "length", "angle", "radius", "diameter", "arc_length", "major",
    /// "minor"); by default a line gets its length, a circle its diameter, an arc its radius,
    /// two entities their distance (two non-parallel lines their angle). `entity` may also be
    /// a pair `(a, b)`.
    #[pyo3(signature = (entity, expr = None, *, to = None, kind = None))]
    fn dimension(
        &mut self,
        py: Python<'_>,
        entity: &Bound<'_, PyAny>,
        expr: Option<&Bound<'_, PyAny>>,
        to: Option<&Bound<'_, PyAny>>,
        kind: Option<&str>,
    ) -> PyResult<PyDimension> {
        let (a, b) = if let Ok(t) = entity.cast::<PyTuple>() {
            if t.len() != 2 || to.is_some_and(|t| !t.is_none()) {
                return Err(field(py, "entity", "give one entity, or a pair (a, b)"));
            }
            (
                self.entity(py, "entity", &t.get_item(0)?)?,
                Some(self.entity(py, "entity", &t.get_item(1)?)?),
            )
        } else {
            let b = match to.filter(|t| !t.is_none()) {
                Some(t) => Some(self.entity(py, "to", t)?),
                None => None,
            };
            (self.entity(py, "entity", entity)?, b)
        };
        let doc = self.doc.clone_ref(py);
        let ed = self.editor()?;
        let k: DimensionKind = sk::dimension_kind(ed.sketch(), kind, a, b).py_err(py)?;
        let e = dim_expr(py, &doc, expr, k.quantity())?;
        let ed = self.editor()?;
        let c = ed.dimension(k, e).py_err(py)?;
        let name = ed
            .sketch()
            .constraint(c)
            .and_then(|k| k.kind.as_dimension())
            .map_or("dimension", |d| d.kind.name());
        Ok(PyDimension {
            doc,
            sketch: self.id,
            id: c,
            kind: name,
        })
    }

    /// Makes `entity` construction geometry (excluded from profiles), or normal again.
    #[pyo3(signature = (entity, on = true))]
    fn construction(
        &mut self,
        py: Python<'_>,
        entity: &Bound<'_, PyAny>,
        on: bool,
    ) -> PyResult<()> {
        let id = self.entity(py, "entity", entity)?;
        self.editor()?.set_construction(id, on).py_err(py)
    }

    fn __repr__(&self) -> String {
        format!(
            "<amalgam.SketchEdit of sketch #{} ({})>",
            self.id.0,
            if self.editor.is_some() {
                "open"
            } else {
                "closed"
            }
        )
    }
}

// ---- Handles ---------------------------------------------------------------------------------

/// A sketch point or curve (`kind`: "point", "line", "circle", "arc", "ellipse",
/// "elliptical arc", "spline", "conic"). Topology (`start`, `end`, `center`) is known at once;
/// positions and sizes are read from the solved sketch (recomputing first), so they are
/// available after the edit block.
#[pyclass(module = "amalgam", name = "SketchEntity", frozen)]
#[derive(Debug)]
pub struct PySketchEntity {
    doc: Py<PyDocument>,
    sketch: FeatureId,
    id: EntityId,
    kind: &'static str,
    start: Option<EntityId>,
    end: Option<EntityId>,
    center: Option<EntityId>,
}

impl PySketchEntity {
    fn of(
        doc: &Py<PyDocument>,
        py: Python<'_>,
        sketch: FeatureId,
        s: &Sketch,
        id: EntityId,
    ) -> Option<PySketchEntity> {
        let e = s.entity(id)?;
        let center = match e.kind {
            EntityKind::Circle { center, .. }
            | EntityKind::Arc { center, .. }
            | EntityKind::Ellipse { center, .. }
            | EntityKind::EllipticArc { center, .. } => Some(center),
            _ => None,
        };
        Some(PySketchEntity {
            doc: doc.clone_ref(py),
            sketch,
            id,
            kind: e.kind.name(),
            start: e.kind.endpoint(End::Start),
            end: e.kind.endpoint(End::End),
            center,
        })
    }

    fn point_handle(&self, py: Python<'_>, id: Option<EntityId>) -> Option<PySketchEntity> {
        id.map(|id| PySketchEntity {
            doc: self.doc.clone_ref(py),
            sketch: self.sketch,
            id,
            kind: "point",
            start: None,
            end: None,
            center: None,
        })
    }

    /// Runs `f` on the solved sketch and this entity's existence there.
    fn solved<R>(&self, py: Python<'_>, f: impl FnOnce(&SketchGeom) -> Option<R>) -> PyResult<R> {
        let g = solved(py, &self.doc, self.sketch)?;
        if g.sketch.entity(self.id).is_none() {
            return Err(not_found(
                py,
                "sketch entity in the solved sketch (leave the edit block first)",
                format!("e{}", self.id.0),
            ));
        }
        f(&g).ok_or_else(|| AmalgamError::new_err(format!("e{} has no such value", self.id.0)))
    }
}

#[pymethods]
impl PySketchEntity {
    /// The entity id within its sketch.
    #[getter]
    fn id(&self) -> u32 {
        self.id.0
    }

    /// "point", "line", "circle", "arc", ...
    #[getter]
    fn kind(&self) -> &'static str {
        self.kind
    }

    /// The sketch.
    #[getter]
    fn sketch(&self, py: Python<'_>) -> PySketch {
        PySketch::new(self.doc.clone_ref(py), self.sketch)
    }

    /// Start point of a line, arc or open curve (`None` otherwise).
    #[getter]
    fn start(&self, py: Python<'_>) -> Option<PySketchEntity> {
        self.point_handle(py, self.start)
    }

    /// End point of a line, arc or open curve (`None` otherwise).
    #[getter]
    fn end(&self, py: Python<'_>) -> Option<PySketchEntity> {
        self.point_handle(py, self.end)
    }

    /// Centre point of a circle, arc or ellipse (`None` otherwise).
    #[getter]
    fn center(&self, py: Python<'_>) -> Option<PySketchEntity> {
        self.point_handle(py, self.center)
    }

    /// Solved position `(x, y)` of a point, in sketch-plane mm.
    #[getter]
    fn position(&self, py: Python<'_>) -> PyResult<(f64, f64)> {
        self.solved(py, |g| g.sketch.point(self.id).map(|p| (p.x, p.y)))
    }

    /// Solved position of a point in world coordinates `(x, y, z)`.
    #[getter]
    fn world(&self, py: Python<'_>) -> PyResult<(f64, f64, f64)> {
        self.solved(py, |g| {
            let w = g.plane.to_world(g.sketch.point(self.id)?);
            Some((w.x, w.y, w.z))
        })
    }

    /// Solved radius of a circle or arc, mm.
    #[getter]
    fn radius(&self, py: Python<'_>) -> PyResult<f64> {
        self.solved(py, |g| match g.sketch.entity(self.id)?.kind {
            EntityKind::Circle { radius, .. } => Some(g.sketch.params().get(radius)),
            EntityKind::Arc { center, start, .. } => {
                Some(g.sketch.point(center)?.distance(g.sketch.point(start)?))
            }
            _ => None,
        })
    }

    /// Solved length of a line, mm.
    #[getter]
    fn length(&self, py: Python<'_>) -> PyResult<f64> {
        self.solved(py, |g| match g.sketch.entity(self.id)?.kind {
            EntityKind::Line { start, end } => {
                Some(g.sketch.point(start)?.distance(g.sketch.point(end)?))
            }
            _ => None,
        })
    }

    /// True for construction geometry (in the committed sketch).
    #[getter]
    fn construction(&self, py: Python<'_>) -> PyResult<bool> {
        let doc = self.doc.bind(py).borrow();
        let (f, _) = sk::sketch_feature(doc.design(), self.sketch).py_err(py)?;
        f.sketch
            .entity(self.id)
            .map(|e| e.construction)
            .ok_or_else(|| not_found(py, "sketch entity", format!("e{}", self.id.0)))
    }

    /// The persistent reference (`{"SketchPoint": ...}` or `{"SketchCurve": ...}`) for
    /// feature inputs.
    fn to_ref<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let key = amg_doc::stub::SketchEntityKey(u64::from(self.id.0));
        let sketch = SketchId(self.sketch);
        let r = if self.kind == "point" {
            amg_doc::EntityRef::SketchPoint { sketch, point: key }
        } else {
            amg_doc::EntityRef::SketchCurve { sketch, curve: key }
        };
        to_pyobj(py, &r)
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other.cast::<PySketchEntity>().is_ok_and(|o| {
            let o = o.get();
            o.doc.is(&self.doc) && o.sketch == self.sketch && o.id == self.id
        })
    }

    fn __hash__(&self) -> u64 {
        (self.sketch.0 << 32) ^ u64::from(self.id.0)
    }

    fn __repr__(&self) -> String {
        format!("<amalgam.SketchEntity {} e{}>", self.kind, self.id.0)
    }
}

/// A sketch constraint (or dimension) handle.
#[pyclass(module = "amalgam", name = "SketchConstraint", frozen)]
#[derive(Debug)]
pub struct PySketchConstraint {
    doc: Py<PyDocument>,
    sketch: FeatureId,
    id: ConstraintId,
    kind: &'static str,
    dimension: bool,
}

#[pymethods]
impl PySketchConstraint {
    /// The constraint id within its sketch (`c<id>` in solver diagnoses).
    #[getter]
    fn id(&self) -> u32 {
        self.id.0
    }

    /// "coincident", "horizontal", ..., or the dimension kind ("distance", "diameter", ...).
    #[getter]
    fn kind(&self) -> &'static str {
        self.kind
    }

    /// True for a dimension.
    #[getter]
    fn is_dimension(&self) -> bool {
        self.dimension
    }

    /// The sketch.
    #[getter]
    fn sketch(&self, py: Python<'_>) -> PySketch {
        PySketch::new(self.doc.clone_ref(py), self.sketch)
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other.cast::<PySketchConstraint>().is_ok_and(|o| {
            let o = o.get();
            o.doc.is(&self.doc) && o.sketch == self.sketch && o.id == self.id
        })
    }

    fn __hash__(&self) -> u64 {
        (self.sketch.0 << 32) ^ u64::from(self.id.0)
    }

    fn __repr__(&self) -> String {
        format!("<amalgam.SketchConstraint {} c{}>", self.kind, self.id.0)
    }
}

/// A sketch dimension: its expression (settable: one undo entry), solved value and
/// parameter.
#[pyclass(module = "amalgam", name = "Dimension", frozen)]
#[derive(Debug)]
pub struct PyDimension {
    doc: Py<PyDocument>,
    sketch: FeatureId,
    id: ConstraintId,
    kind: &'static str,
}

impl PyDimension {
    fn expr(&self, py: Python<'_>) -> PyResult<Option<Expr>> {
        let doc = self.doc.bind(py).borrow();
        let (f, _) = sk::sketch_feature(doc.design(), self.sketch).py_err(py)?;
        if f.sketch.constraint(self.id).is_none() {
            return Err(not_found(py, "dimension", format!("c{}", self.id.0)));
        }
        Ok(f.dims.get(&self.id).cloned())
    }
}

#[pymethods]
impl PyDimension {
    /// The constraint id within its sketch.
    #[getter]
    fn id(&self) -> u32 {
        self.id.0
    }

    /// "distance", "length", "diameter", "radius", "angle", ...
    #[getter]
    fn kind(&self) -> &'static str {
        self.kind
    }

    /// The sketch.
    #[getter]
    fn sketch(&self, py: Python<'_>) -> PySketch {
        PySketch::new(self.doc.clone_ref(py), self.sketch)
    }

    /// The value expression: the parameter name (`"d1"`, or a user parameter such as `"d"`),
    /// an inline expression, or `None` for a driven dimension. Setting it is one undo entry.
    #[getter]
    fn expression(&self, py: Python<'_>) -> PyResult<Option<String>> {
        Ok(match self.expr(py)? {
            None => None,
            Some(Expr::Inline(s)) => Some(s.0),
            Some(Expr::Param(id)) => {
                let doc = self.doc.bind(py).borrow();
                doc.design().params().get(id).map(|p| p.name.clone())
            }
        })
    }

    #[setter]
    fn set_expression(&self, py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let q = if self.kind == "angle" {
            Quantity::Angle
        } else {
            Quantity::Length
        };
        let expr = dim_expr(py, &self.doc, Some(value), q)?
            .ok_or_else(|| field(py, "expression", "give an expression"))?;
        let mut doc = self.doc.bind(py).borrow_mut();
        let mut ed = SketchEditor::open(doc.design(), self.sketch).py_err(py)?;
        ed.set_dimension(self.id, expr).py_err(py)?;
        let inner = &mut doc.doc;
        run(py, move |_| ed.commit(inner, "Edit Dimension"))?;
        Ok(())
    }

    /// The model or user parameter that drives it (`None` for an inline or driven value).
    #[getter]
    fn param(&self, py: Python<'_>) -> PyResult<Option<PyParam>> {
        Ok(match self.expr(py)? {
            Some(Expr::Param(id)) => Some(PyParam::new(self.doc.clone_ref(py), id)),
            _ => None,
        })
    }

    /// True for a driving dimension.
    #[getter]
    fn driving(&self, py: Python<'_>) -> PyResult<bool> {
        let doc = self.doc.bind(py).borrow();
        let (f, _) = sk::sketch_feature(doc.design(), self.sketch).py_err(py)?;
        f.sketch
            .constraint(self.id)
            .and_then(|c| c.kind.as_dimension())
            .map(|d| d.driving)
            .ok_or_else(|| not_found(py, "dimension", format!("c{}", self.id.0)))
    }

    /// The solved value, mm or rad (recomputes first).
    #[getter]
    fn value(&self, py: Python<'_>) -> PyResult<f64> {
        let g = solved(py, &self.doc, self.sketch)?;
        g.sketch
            .constraint(self.id)
            .and_then(|c| c.kind.as_dimension())
            .map(|d| d.value)
            .ok_or_else(|| not_found(py, "dimension", format!("c{}", self.id.0)))
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other.cast::<PyDimension>().is_ok_and(|o| {
            let o = o.get();
            o.doc.is(&self.doc) && o.sketch == self.sketch && o.id == self.id
        })
    }

    fn __hash__(&self) -> u64 {
        (self.sketch.0 << 32) ^ u64::from(self.id.0)
    }

    fn __repr__(&self) -> String {
        format!("<amalgam.Dimension {} c{}>", self.kind, self.id.0)
    }
}

/// What a composite tool created (`rectangle`, `center_rectangle`, `polygon`): its entities
/// and constraints; `lines`, `points`, `arcs`, `circles` filter `entities`.
#[pyclass(module = "amalgam", name = "SketchShape", frozen)]
#[derive(Debug)]
pub struct PyShape {
    entities: Vec<PySketchEntity>,
    constraints: Vec<PySketchConstraint>,
    center: Option<PySketchEntity>,
}

impl PyShape {
    fn of_kind(&self, py: Python<'_>, kind: &str) -> Vec<PySketchEntity> {
        self.entities
            .iter()
            .filter(|e| e.kind == kind)
            .map(|e| clone_entity(py, e))
            .collect()
    }
}

fn clone_entity(py: Python<'_>, e: &PySketchEntity) -> PySketchEntity {
    PySketchEntity {
        doc: e.doc.clone_ref(py),
        sketch: e.sketch,
        id: e.id,
        kind: e.kind,
        start: e.start,
        end: e.end,
        center: e.center,
    }
}

#[pymethods]
impl PyShape {
    /// Every created entity, in creation order (points included).
    #[getter]
    fn entities(&self, py: Python<'_>) -> Vec<PySketchEntity> {
        self.entities.iter().map(|e| clone_entity(py, e)).collect()
    }

    /// The created lines, in creation order (construction lines included).
    #[getter]
    fn lines(&self, py: Python<'_>) -> Vec<PySketchEntity> {
        self.of_kind(py, "line")
    }

    /// The created points.
    #[getter]
    fn points(&self, py: Python<'_>) -> Vec<PySketchEntity> {
        self.of_kind(py, "point")
    }

    /// The created arcs.
    #[getter]
    fn arcs(&self, py: Python<'_>) -> Vec<PySketchEntity> {
        self.of_kind(py, "arc")
    }

    /// The created circles.
    #[getter]
    fn circles(&self, py: Python<'_>) -> Vec<PySketchEntity> {
        self.of_kind(py, "circle")
    }

    /// The centre point (`center_rectangle`, `polygon`), or `None`.
    #[getter]
    fn center(&self, py: Python<'_>) -> Option<PySketchEntity> {
        self.center.as_ref().map(|e| clone_entity(py, e))
    }

    /// The created constraints.
    #[getter]
    fn constraints(&self, py: Python<'_>) -> Vec<PySketchConstraint> {
        self.constraints
            .iter()
            .map(|c| PySketchConstraint {
                doc: c.doc.clone_ref(py),
                sketch: c.sketch,
                id: c.id,
                kind: c.kind,
                dimension: c.dimension,
            })
            .collect()
    }

    fn __len__(&self) -> usize {
        self.entities.len()
    }

    fn __repr__(&self) -> String {
        format!(
            "<amalgam.SketchShape of {} entities, {} constraints>",
            self.entities.len(),
            self.constraints.len()
        )
    }
}

/// A closed region of a solved sketch (values of the revision it was read at).
#[pyclass(module = "amalgam", name = "Profile", frozen)]
#[derive(Debug)]
pub struct PyProfile {
    doc: Py<PyDocument>,
    sketch: FeatureId,
    id: u64,
    area: f64,
    centroid: (f64, f64),
    bbox: ((f64, f64), (f64, f64)),
    holes: usize,
    sources: Vec<EntityId>,
    reference: amg_doc::EntityRef,
    profile: Profile,
}

impl PyProfile {
    fn new(
        doc: &Py<PyDocument>,
        py: Python<'_>,
        sketch: FeatureId,
        _g: &SketchGeom,
        p: &Profile,
    ) -> PyProfile {
        let fp = &p.fingerprint;
        PyProfile {
            doc: doc.clone_ref(py),
            sketch,
            id: p.id.0,
            area: fp.area,
            centroid: (fp.centroid.x, fp.centroid.y),
            bbox: (
                (fp.bbox.min.x, fp.bbox.min.y),
                (fp.bbox.max.x, fp.bbox.max.y),
            ),
            holes: p.holes.len(),
            sources: fp.sources.clone(),
            reference: sk::profile_ref(sketch, p),
            profile: p.clone(),
        }
    }
}

#[pymethods]
impl PyProfile {
    /// Stable profile id within its sketch.
    #[getter]
    fn id(&self) -> u64 {
        self.id
    }

    /// Net area (outer minus holes), mm².
    #[getter]
    fn area(&self) -> f64 {
        self.area
    }

    /// Centroid of the net region, sketch-plane mm.
    #[getter]
    fn centroid(&self) -> (f64, f64) {
        self.centroid
    }

    /// Bounding box `((xmin, ymin), (xmax, ymax))` of the outer loop.
    #[getter]
    fn bbox(&self) -> ((f64, f64), (f64, f64)) {
        self.bbox
    }

    /// Number of holes (inner loops).
    #[getter]
    fn holes(&self) -> usize {
        self.holes
    }

    /// The sketch entities its loops run along (sorted by id).
    #[getter]
    fn sources(&self, py: Python<'_>) -> PyResult<Vec<PySketchEntity>> {
        let g = solved(py, &self.doc, self.sketch)?;
        Ok(self
            .sources
            .iter()
            .filter_map(|&e| PySketchEntity::of(&self.doc, py, self.sketch, &g.sketch, e))
            .collect())
    }

    /// True if `point` `(x, y)` lies inside the region (sketch-plane mm).
    fn contains(&self, py: Python<'_>, point: &Bound<'_, PyAny>) -> PyResult<bool> {
        Ok(self.profile.contains(point2(py, "point", point)?))
    }

    /// The persistent reference (`{"Profile": ...}`) for feature inputs.
    fn to_ref<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_pyobj(py, &self.reference)
    }

    fn __repr__(&self) -> String {
        format!(
            "<amalgam.Profile {} of sketch #{}: area {:.6} mm², {} hole(s)>",
            self.id, self.sketch.0, self.area, self.holes
        )
    }
}
