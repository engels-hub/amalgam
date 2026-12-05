//! `amalgam.Bodies` and `amalgam.Body`.

use amg_doc::{BodyGeom, BodyId, BodyProps as DocBodyProps, Command};
use pyo3::exceptions::{PyIndexError, PyKeyError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyString};

use amg_doc::TopoKind;

use super::convert::report;
use super::doc::PyDocument;
use super::errors::not_found;
use super::select::{PySelection, entities_of, section_stats};
use super::timeline::PyFeature;
use crate::ops::BodyProps;

/// A point `(x, y, z)` in mm.
type Xyz = (f64, f64, f64);

/// The name of a body as reports and filters use it (`Body <feature>.<slot>` if unnamed).
fn display_name(doc: &PyDocument, id: BodyId) -> String {
    doc.design()
        .body_props(id)
        .name
        .unwrap_or_else(|| format!("Body {}.{}", id.origin.0, id.slot))
}

/// The bodies of the evaluated design (`doc.bodies`), in id order. Reading it recomputes
/// first if the design changed. `doc.bodies[0]` is the first body, `doc.bodies["Body1"]` the
/// body with that name.
#[pyclass(module = "amalgam", name = "Bodies", frozen)]
#[derive(Debug)]
pub struct PyBodies {
    pub(crate) doc: Py<PyDocument>,
}

impl PyBodies {
    fn ids(&self, py: Python<'_>) -> PyResult<Vec<BodyId>> {
        let eval = self.doc.bind(py).borrow_mut().evaluated(py)?;
        Ok(eval.bodies().map(|(id, _)| id).collect())
    }

    fn body(&self, py: Python<'_>, id: BodyId) -> PyBody {
        PyBody {
            doc: self.doc.clone_ref(py),
            id,
        }
    }
}

#[pymethods]
impl PyBodies {
    fn __len__(&self, py: Python<'_>) -> PyResult<usize> {
        Ok(self.ids(py)?.len())
    }

    /// The body at an index (negative counts from the end) or with a name.
    fn __getitem__(&self, py: Python<'_>, key: &Bound<'_, PyAny>) -> PyResult<PyBody> {
        let ids = self.ids(py)?;
        if let Ok(name) = key.cast::<PyString>() {
            let name = name.to_str()?;
            let doc = self.doc.bind(py).borrow();
            return ids
                .into_iter()
                .find(|id| display_name(&doc, *id) == name)
                .map(|id| self.body(py, id))
                .ok_or_else(|| PyKeyError::new_err(name.to_owned()));
        }
        let i: isize = key.extract()?;
        let n = ids.len() as isize;
        let at = if i < 0 { i + n } else { i };
        if !(0..n).contains(&at) {
            return Err(PyIndexError::new_err("body index out of range"));
        }
        Ok(self.body(py, ids[at as usize]))
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyList::new(py, self.all(py)?)?
            .try_iter()?
            .into_any()
            .unbind())
    }

    fn __contains__(&self, py: Python<'_>, name: &str) -> PyResult<bool> {
        let ids = self.ids(py)?;
        let doc = self.doc.bind(py).borrow();
        Ok(ids.into_iter().any(|id| display_name(&doc, id) == name))
    }

    /// Every body, in id order.
    fn all(&self, py: Python<'_>) -> PyResult<Vec<PyBody>> {
        Ok(self
            .ids(py)?
            .into_iter()
            .map(|id| self.body(py, id))
            .collect())
    }

    /// The body names, in id order.
    fn names(&self, py: Python<'_>) -> PyResult<Vec<String>> {
        let ids = self.ids(py)?;
        let doc = self.doc.bind(py).borrow();
        Ok(ids.into_iter().map(|id| display_name(&doc, id)).collect())
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        match self.names(py) {
            Ok(names) => format!("<amalgam.Bodies {names:?}>"),
            Err(_) => "<amalgam.Bodies (not evaluated)>".to_owned(),
        }
    }
}

/// One body, named by the feature that created it and that feature's output slot, so the
/// handle stays valid across edits as long as the body exists. Geometry reads (`volume`,
/// `area`, `bbox`, ...) recompute first if needed and are cached per document revision.
#[pyclass(module = "amalgam", name = "Body", frozen, eq, hash)]
#[derive(Debug)]
pub struct PyBody {
    pub(crate) doc: Py<PyDocument>,
    pub(crate) id: BodyId,
}

impl PartialEq for PyBody {
    fn eq(&self, other: &PyBody) -> bool {
        self.doc.is(&other.doc) && self.id == other.id
    }
}

impl std::hash::Hash for PyBody {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.doc.as_ptr().hash(state);
        self.id.hash(state);
    }
}

impl PyBody {
    /// A handle of body `id` of `doc`.
    pub(crate) fn new(doc: Py<PyDocument>, id: BodyId) -> PyBody {
        PyBody { doc, id }
    }

    fn props(&self, py: Python<'_>) -> PyResult<BodyProps> {
        self.doc.bind(py).borrow_mut().body_props(py, self.id)
    }

    fn set_props(&self, py: Python<'_>, f: impl FnOnce(&mut DocBodyProps)) -> PyResult<()> {
        let mut doc = self.doc.bind(py).borrow_mut();
        let mut props = doc.design().body_props(self.id);
        f(&mut props);
        doc.apply_one(
            py,
            Command::SetBodyProps {
                body: self.id,
                props,
            },
        )?;
        Ok(())
    }

    fn not_found(&self, py: Python<'_>) -> PyErr {
        not_found(py, "body", format!("{}.{}", self.id.origin.0, self.id.slot))
    }
}

#[pymethods]
impl PyBody {
    /// `(feature id, slot)`: the feature that created the body and its output slot.
    #[getter]
    fn id(&self) -> (u64, u32) {
        (self.id.origin.0, self.id.slot)
    }

    /// The feature that created the body.
    #[getter]
    fn feature(&self, py: Python<'_>) -> PyFeature {
        PyFeature::new(self.doc.clone_ref(py), self.id.origin)
    }

    /// The name (`Body <feature>.<slot>` if none was given). Setting it is a command; `None`
    /// or `""` restores the default.
    #[getter]
    fn name(&self, py: Python<'_>) -> String {
        display_name(&self.doc.bind(py).borrow(), self.id)
    }

    #[setter]
    fn set_name(&self, py: Python<'_>, name: Option<String>) -> PyResult<()> {
        self.set_props(py, |p| p.name = name.filter(|n| !n.is_empty()))
    }

    /// Visibility. Setting it is a command.
    #[getter]
    fn visible(&self, py: Python<'_>) -> bool {
        self.doc
            .bind(py)
            .borrow()
            .design()
            .body_props(self.id)
            .visible
    }

    #[setter]
    fn set_visible(&self, py: Python<'_>, visible: bool) -> PyResult<()> {
        self.set_props(py, |p| p.visible = visible)
    }

    /// `"solid"`, `"mesh"`, `"implicit"` or `"form"`.
    #[getter]
    fn kind(&self, py: Python<'_>) -> PyResult<&'static str> {
        let eval = self.doc.bind(py).borrow_mut().evaluated(py)?;
        match eval.body(self.id).map(|b| &b.geom) {
            Some(BodyGeom::Solid(_)) => Ok("solid"),
            Some(BodyGeom::Mesh(_)) => Ok("mesh"),
            Some(BodyGeom::Implicit(_)) => Ok("implicit"),
            Some(BodyGeom::Form(_)) => Ok("form"),
            None => Err(self.not_found(py)),
        }
    }

    /// True while the evaluated design has this body.
    #[getter]
    fn exists(&self, py: Python<'_>) -> PyResult<bool> {
        let eval = self.doc.bind(py).borrow_mut().evaluated(py)?;
        Ok(eval.body(self.id).is_some())
    }

    /// Enclosed volume in mm³; `None` for an open mesh or a surface body.
    #[getter]
    fn volume(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        Ok(self.props(py)?.volume_mm3)
    }

    /// Surface area in mm².
    #[getter]
    fn area(&self, py: Python<'_>) -> PyResult<f64> {
        Ok(self.props(py)?.area_mm2)
    }

    /// Mass in g from the assigned material; `None` without a material or a volume.
    #[getter]
    fn mass(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        Ok(self.props(py)?.mass_g)
    }

    /// Centre of mass `(x, y, z)` in mm (uniform density), or `None`.
    #[getter]
    fn centroid(&self, py: Python<'_>) -> PyResult<Option<Xyz>> {
        Ok(self.props(py)?.centroid.map(|[x, y, z]| (x, y, z)))
    }

    /// World bounding box `((xmin, ymin, zmin), (xmax, ymax, zmax))` in mm, or `None` for an
    /// empty body.
    #[getter]
    fn bbox(&self, py: Python<'_>) -> PyResult<Option<(Xyz, Xyz)>> {
        let p = self.props(py)?;
        Ok(p.bbox_min
            .zip(p.bbox_max)
            .map(|([a, b, c], [d, e, f])| ((a, b, c), (d, e, f))))
    }

    /// Closed, consistently oriented and enclosing a positive volume.
    #[getter]
    fn watertight(&self, py: Python<'_>) -> PyResult<Option<bool>> {
        Ok(self.props(py)?.watertight)
    }

    /// Every face of a solid body, in index order: a `Selection` to narrow with
    /// `.normal("+z")`, `.kind("cylinder")`, `.largest()`, ...
    fn faces(&self, py: Python<'_>) -> PyResult<PySelection> {
        entities_of(py, &self.doc, self.id, TopoKind::Face)
    }

    /// Every edge of a solid body, in index order.
    fn edges(&self, py: Python<'_>) -> PyResult<PySelection> {
        entities_of(py, &self.doc, self.id, TopoKind::Edge)
    }

    /// Every vertex of a solid body, in index order.
    fn vertices(&self, py: Python<'_>) -> PyResult<PySelection> {
        entities_of(py, &self.doc, self.id, TopoKind::Vertex)
    }

    /// Every face group of a mesh body, in id order.
    fn face_groups(&self, py: Python<'_>) -> PyResult<PySelection> {
        entities_of(py, &self.doc, self.id, TopoKind::FaceGroup)
    }

    /// Every property as one dict (the row of `Document.properties()`).
    fn properties<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        report(py, &self.props(py)?)
    }

    /// The section of the body on a plane (S05 section caps, world space at the body's first
    /// placement): a dict `{"area": mm², "perimeter": mm, "loops": closed loops (outer
    /// boundaries and holes), "open_loops": open curves of a body that is not closed,
    /// "origin": (x, y, z), "normal": (x, y, z)}`.
    ///
    /// `plane` is a planar `Face` or `FaceGroup` (of any body of the document; `offset` mm
    /// along its outward normal, so `offset=-5` on a top face cuts 5 mm below it), `"xy"`,
    /// `"yz"` or `"xz"` (world planes through the origin, normals +z, +x, -y), or
    /// `(point, normal)`. A face that is not planar, an edge or a vertex raises `FieldError`; a
    /// face from an older revision `StaleEntityError`. Solids are cut on their tessellation
    /// (exact for planar sections, within 0.01 mm on curved boundaries), computed once per
    /// revision.
    #[pyo3(signature = (plane, offset = 0.0))]
    fn section_stats<'py>(
        &self,
        py: Python<'py>,
        plane: &Bound<'py, PyAny>,
        offset: f64,
    ) -> PyResult<Bound<'py, PyDict>> {
        section_stats(py, &self.doc, self.id, plane, offset)
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        format!(
            "<amalgam.Body {:?} ({}.{})>",
            self.name(py),
            self.id.origin.0,
            self.id.slot
        )
    }
}
