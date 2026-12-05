//! `amalgam.Selection` and the entity handles `Entity` > `Face`, `Edge`, `Vertex`,
//! `FaceGroup` (S18 SCR-09, scripting note §6), over [`crate::select`].
//!
//! ```python
//! top   = body.faces().normal("+z").largest()          # Face
//! holes = body.faces().kind("cylinder").radius(2.5)    # Selection
//! rim   = top.edges().kind("line")                     # Selection of edges
//! near  = body.edges().nearest((10, 0, 5))             # Edge
//! ```
//!
//! A handle belongs to the document revision it was selected at; using it after the document
//! changed raises `StaleEntityError` (select again). `to_ref()` gives the persistent reference a
//! feature stores (the `EntityRef` JSON of raw commands), which survives later edits.

use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_doc::{BodyId, FeatureId, GeomClass, GeomFingerprint, Revision, TopoKind};
use pyo3::exceptions::PyIndexError;
use pyo3::prelude::*;
use pyo3::pyclass_init::PyClassInitializer;
use pyo3::types::{PyDict, PyList, PySlice, PyString};

use super::bodies::PyBody;
use super::convert::to_py;
use super::doc::PyDocument;
use super::errors::{AmalgamError, field, not_found};
use super::timeline::feature_id;
use crate::ScriptError;
use crate::select::{self, Filter, Handle, Order, SelectView, Selection};

/// A point `(x, y, z)` in mm.
type Xyz = (f64, f64, f64);

fn xyz(p: Point3) -> Xyz {
    (p.x, p.y, p.z)
}

/// Runs `f` on a view of `doc`'s current revision (see [`PyDocument::select`]).
fn with_view<R, F>(py: Python<'_>, doc: &Py<PyDocument>, held: &[Revision], f: F) -> PyResult<R>
where
    R: Send,
    F: FnOnce(&SelectView<'_>) -> Result<R, ScriptError> + Send,
{
    doc.bind(py).borrow_mut().select(py, held, f)
}

/// The Python name of a kind.
fn kind_name(k: TopoKind) -> &'static str {
    match k {
        TopoKind::Face => "face",
        TopoKind::Edge => "edge",
        TopoKind::Vertex => "vertex",
        TopoKind::FaceGroup => "face_group",
    }
}

/// The Python name of a class.
fn class_name(c: GeomClass) -> &'static str {
    match c {
        GeomClass::Plane => "plane",
        GeomClass::Cylinder => "cylinder",
        GeomClass::Cone => "cone",
        GeomClass::Sphere => "sphere",
        GeomClass::Torus => "torus",
        GeomClass::BSpline => "bspline",
        GeomClass::Other => "other",
        GeomClass::Line => "line",
        GeomClass::Circle => "circle",
        GeomClass::Ellipse => "ellipse",
        GeomClass::Curve => "curve",
        GeomClass::Point => "point",
    }
}

const CLASSES: [GeomClass; 12] = [
    GeomClass::Plane,
    GeomClass::Cylinder,
    GeomClass::Cone,
    GeomClass::Sphere,
    GeomClass::Torus,
    GeomClass::BSpline,
    GeomClass::Other,
    GeomClass::Line,
    GeomClass::Circle,
    GeomClass::Ellipse,
    GeomClass::Curve,
    GeomClass::Point,
];

fn parse_class(py: Python<'_>, s: &str) -> PyResult<GeomClass> {
    let lower = s.to_ascii_lowercase();
    CLASSES
        .into_iter()
        .find(|c| class_name(*c) == lower)
        .ok_or_else(|| {
            let names: Vec<&str> = CLASSES.into_iter().map(class_name).collect();
            field(
                py,
                "kind",
                format!("`{s}` is not one of {}", names.join(", ")),
            )
        })
}

/// A direction: `"+z"`, `"-x"`, `"y"` (= `"+y"`), or a sequence of three numbers.
fn parse_dir(py: Python<'_>, name: &str, obj: &Bound<'_, PyAny>) -> PyResult<Vec3> {
    if let Ok(s) = obj.cast::<PyString>() {
        let s = s.to_str()?.trim().to_ascii_lowercase();
        let (sign, axis) = match s.as_bytes() {
            [b'+', a] => (1.0, *a),
            [b'-', a] => (-1.0, *a),
            [a] => (1.0, *a),
            _ => (0.0, 0),
        };
        let v = match axis {
            b'x' => Vec3::X,
            b'y' => Vec3::Y,
            b'z' => Vec3::Z,
            _ => {
                return Err(field(
                    py,
                    name,
                    format!("`{s}` is not a direction (\"+x\", \"-y\", \"z\", ... or (x, y, z))"),
                ));
            }
        };
        return Ok(v * sign);
    }
    let (x, y, z): Xyz = obj.extract().map_err(|_| {
        field(
            py,
            name,
            "expected a direction such as \"+z\" or a tuple (x, y, z)",
        )
    })?;
    Ok(Vec3::new(x, y, z))
}

fn parse_point(py: Python<'_>, obj: &Bound<'_, PyAny>) -> PyResult<Point3> {
    if let Ok(e) = obj.cast::<PyEntity>() {
        let e = e.get();
        let h = e.h;
        let fp = with_view(py, &e.doc, &[h.revision], move |v| v.geometry(&h))?;
        return Ok(fp.centroid);
    }
    let (x, y, z): Xyz = obj
        .extract()
        .map_err(|_| field(py, "point", "expected a point (x, y, z) in mm or an entity"))?;
    Ok(Point3::new(x, y, z))
}

/// The Python handle of `h`: a `Face`, `Edge`, `Vertex` or `FaceGroup`.
pub(crate) fn entity(py: Python<'_>, doc: &Py<PyDocument>, h: Handle) -> PyResult<Py<PyAny>> {
    let base = PyClassInitializer::from(PyEntity {
        doc: doc.clone_ref(py),
        h,
    });
    Ok(match h.kind {
        TopoKind::Face => Py::new(py, base.add_subclass(PyFace))?.into_any(),
        TopoKind::Edge => Py::new(py, base.add_subclass(PyEdge))?.into_any(),
        TopoKind::Vertex => Py::new(py, base.add_subclass(PyVertex))?.into_any(),
        TopoKind::FaceGroup => Py::new(py, base.add_subclass(PyFaceGroup))?.into_any(),
    })
}

/// Every entity of `kind` of a body.
pub(crate) fn entities_of(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    body: BodyId,
    kind: TopoKind,
) -> PyResult<PySelection> {
    let sel = with_view(py, doc, &[], move |v| select::entities(v, body, kind))?;
    Ok(PySelection {
        doc: doc.clone_ref(py),
        sel,
    })
}

/// Entities of `kind` created by `feature` (role tag `role`) in every body that has them.
pub(crate) fn created_by(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    feature: FeatureId,
    role: Option<String>,
    kind: TopoKind,
) -> PyResult<PySelection> {
    let sel = with_view(py, doc, &[], move |v| {
        let mut out = Vec::new();
        let bodies: Vec<BodyId> = v.evaluated().bodies().map(|(id, _)| id).collect();
        for b in bodies {
            let Ok(all) = select::entities(v, b, kind) else {
                continue;
            };
            let f = Filter::CreatedBy {
                feature,
                role: role.clone(),
            };
            out.extend(select::filter(v, &all, &f)?.0);
        }
        Ok(Selection(out))
    })?;
    Ok(PySelection {
        doc: doc.clone_ref(py),
        sel,
    })
}

/// An ordered list of entity handles from one document revision: what `body.faces()`,
/// `body.edges()`, ... and every selector return. Selectors chain:
/// `body.faces().kind("cylinder").radius(2.5)`. Iterating or indexing gives `Face`, `Edge`,
/// `Vertex` or `FaceGroup` handles. Lengths are mm; angle tolerances are degrees where the
/// argument says so (`tol_deg`, scripting note §6).
#[pyclass(module = "amalgam", name = "Selection", frozen)]
#[derive(Debug)]
pub struct PySelection {
    pub(crate) doc: Py<PyDocument>,
    pub(crate) sel: Selection,
}

impl PySelection {
    fn held(&self) -> Vec<Revision> {
        let mut r: Vec<Revision> = self.sel.iter().map(|h| h.revision).collect();
        r.dedup();
        r
    }

    fn derive(&self, py: Python<'_>, sel: Selection) -> PySelection {
        PySelection {
            doc: self.doc.clone_ref(py),
            sel,
        }
    }

    fn filtered(&self, py: Python<'_>, f: Filter) -> PyResult<PySelection> {
        let s = self.sel.clone();
        let out = with_view(py, &self.doc, &self.held(), move |v| {
            select::filter(v, &s, &f)
        })?;
        Ok(self.derive(py, out))
    }

    fn ordered(&self, py: Python<'_>, o: Order) -> PyResult<PySelection> {
        let s = self.sel.clone();
        let out = with_view(py, &self.doc, &self.held(), move |v| {
            select::order(v, &s, o)
        })?;
        Ok(self.derive(py, out))
    }

    fn first_of(&self, py: Python<'_>, s: &PySelection) -> PyResult<Py<PyAny>> {
        match s.sel.first() {
            Some(h) => entity(py, &self.doc, h),
            None => Err(not_found(py, "entity in", "an empty selection")),
        }
    }

    fn walk(&self, py: Python<'_>, kind: TopoKind) -> PyResult<PySelection> {
        let s = self.sel.clone();
        let out = with_view(py, &self.doc, &self.held(), move |v| {
            select::children(v, &s, kind)
        })?;
        Ok(self.derive(py, out))
    }
}

fn tol_rad(tol_deg: Option<f64>, default: f64) -> f64 {
    tol_deg.map_or(default, f64::to_radians)
}

#[pymethods]
impl PySelection {
    fn __len__(&self) -> usize {
        self.sel.len()
    }

    /// The handle at an index (negative counts from the end), or a `Selection` for a slice.
    fn __getitem__(&self, py: Python<'_>, key: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        if let Ok(slice) = key.cast::<PySlice>() {
            let idx = slice.indices(self.sel.len() as isize)?;
            let mut out = Vec::new();
            let mut i = idx.start;
            while (idx.step > 0 && i < idx.stop) || (idx.step < 0 && i > idx.stop) {
                out.push(self.sel.0[i as usize]);
                i += idx.step;
            }
            return Ok(Py::new(py, self.derive(py, Selection(out)))?.into_any());
        }
        let i: isize = key.extract()?;
        let n = self.sel.len() as isize;
        let at = if i < 0 { i + n } else { i };
        if !(0..n).contains(&at) {
            return Err(PyIndexError::new_err("selection index out of range"));
        }
        entity(py, &self.doc, self.sel.0[at as usize])
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let items: Vec<Py<PyAny>> = self
            .sel
            .iter()
            .map(|h| entity(py, &self.doc, *h))
            .collect::<PyResult<_>>()?;
        Ok(PyList::new(py, items)?.try_iter()?.into_any().unbind())
    }

    fn __contains__(&self, e: &Bound<'_, PyAny>) -> bool {
        e.cast::<PyEntity>().is_ok_and(|e| {
            let e = e.get();
            e.doc.is(&self.doc) && self.sel.0.contains(&e.h)
        })
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other
            .cast::<PySelection>()
            .is_ok_and(|o| o.get().doc.is(&self.doc) && o.get().sel == self.sel)
    }

    /// Entities of a surface or curve class: faces `"plane"`, `"cylinder"`, `"cone"`,
    /// `"sphere"`, `"torus"`, `"bspline"`, `"other"`; edges `"line"`, `"circle"`, `"ellipse"`,
    /// `"curve"`; vertices `"point"`.
    fn kind(&self, py: Python<'_>, kind: &str) -> PyResult<PySelection> {
        let c = parse_class(py, kind)?;
        self.filtered(py, Filter::Class(c))
    }

    /// Planar faces (and planar mesh face groups) whose outward normal is within `tol_deg` of
    /// `dir` (`"+z"`, `"-x"`, `(0, 0, 1)`).
    #[pyo3(signature = (dir, tol_deg = 1.0))]
    fn normal(
        &self,
        py: Python<'_>,
        dir: &Bound<'_, PyAny>,
        tol_deg: f64,
    ) -> PyResult<PySelection> {
        let dir = parse_dir(py, "dir", dir)?;
        self.filtered(
            py,
            Filter::Normal {
                dir,
                tol_rad: tol_deg.to_radians(),
            },
        )
    }

    /// Entities whose axis is parallel to `dir`: line edges (other edges never match), plane
    /// normals, cylinder / cone / torus axes. `tol_deg` defaults to 1e-6 rad.
    #[pyo3(signature = (dir, tol_deg = None))]
    fn parallel(
        &self,
        py: Python<'_>,
        dir: &Bound<'_, PyAny>,
        tol_deg: Option<f64>,
    ) -> PyResult<PySelection> {
        let dir = parse_dir(py, "dir", dir)?;
        self.filtered(
            py,
            Filter::Parallel {
                dir,
                tol_rad: tol_rad(tol_deg, select::ANGLE_TOL),
            },
        )
    }

    /// Entities whose axis (as for `parallel`) is perpendicular to `dir`.
    #[pyo3(signature = (dir, tol_deg = None))]
    fn perpendicular(
        &self,
        py: Python<'_>,
        dir: &Bound<'_, PyAny>,
        tol_deg: Option<f64>,
    ) -> PyResult<PySelection> {
        let dir = parse_dir(py, "dir", dir)?;
        self.filtered(
            py,
            Filter::Perpendicular {
                dir,
                tol_rad: tol_rad(tol_deg, select::ANGLE_TOL),
            },
        )
    }

    /// Circles, cylinders, spheres (radius), cones (reference radius), tori (minor radius)
    /// with `|radius - r| <= tol` (mm).
    #[pyo3(signature = (r, tol = 1e-6))]
    fn radius(&self, py: Python<'_>, r: f64, tol: f64) -> PyResult<PySelection> {
        self.filtered(py, Filter::Radius { r, tol })
    }

    /// Entities within `tol` mm of `point`.
    #[pyo3(signature = (point, tol = 1e-6))]
    fn at(&self, py: Python<'_>, point: &Bound<'_, PyAny>, tol: f64) -> PyResult<PySelection> {
        let p = parse_point(py, point)?;
        self.filtered(py, Filter::At { p, tol })
    }

    /// Entities created by `feature` (a `Feature` or its id), optionally with one role tag
    /// (`"Blend"`, `"Lateral"`, `"EndCap"`, ...). Edges and vertices count if all their faces
    /// were created by it.
    #[pyo3(signature = (feature, role = None))]
    fn created_by(
        &self,
        py: Python<'_>,
        feature: &Bound<'_, PyAny>,
        role: Option<String>,
    ) -> PyResult<PySelection> {
        let feature = feature_id(feature)?;
        self.filtered(py, Filter::CreatedBy { feature, role })
    }

    /// Entities touching `entity`: faces sharing an edge with a face, edges sharing a vertex
    /// with an edge; across kinds the incident ones (edges of a face, faces of an edge, ...).
    fn adjacent(&self, py: Python<'_>, entity: PyRef<'_, PyEntity>) -> PyResult<PySelection> {
        if !entity.doc.is(&self.doc) {
            return Err(field(py, "entity", "the entity is from another document"));
        }
        self.filtered(py, Filter::Adjacent(entity.h))
    }

    /// The entity nearest to `point` (ties: lowest index).
    fn nearest(&self, py: Python<'_>, point: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let p = parse_point(py, point)?;
        let s = self.sel.clone();
        match with_view(py, &self.doc, &self.held(), move |v| {
            select::nearest(v, &s, p)
        })? {
            Some(h) => entity(py, &self.doc, h),
            None => Err(not_found(py, "entity in", "an empty selection")),
        }
    }

    /// The entity with the largest area (faces) or length (edges); ties: lowest index.
    fn largest(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let s = self.ordered(py, Order::Largest)?;
        self.first_of(py, &s)
    }

    /// The entity with the smallest area or length; ties: lowest index.
    fn smallest(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let s = self.ordered(py, Order::Smallest)?;
        self.first_of(py, &s)
    }

    /// Sorted by `key`: `"x"`, `"y"`, `"z"` (centroid), `"area"`, `"length"`, `"size"`
    /// (measure), or `"distance"` to `point`. Ties keep index order; `reverse` reverses the
    /// whole result.
    #[pyo3(signature = (key, *, point = None, reverse = false))]
    fn sort(
        &self,
        py: Python<'_>,
        key: &str,
        point: Option<&Bound<'_, PyAny>>,
        reverse: bool,
    ) -> PyResult<PySelection> {
        let o = match key {
            "x" => Order::Axis(0),
            "y" => Order::Axis(1),
            "z" => Order::Axis(2),
            "area" | "length" | "size" => Order::Size,
            "distance" => match point {
                Some(p) => Order::Nearest(parse_point(py, p)?),
                None => return Err(field(py, "point", "sort(\"distance\") needs point=")),
            },
            other => {
                return Err(field(
                    py,
                    "key",
                    format!(
                        "`{other}` is not one of \"x\", \"y\", \"z\", \"area\", \"length\", \"size\", \"distance\""
                    ),
                ));
            }
        };
        let mut s = self.ordered(py, o)?;
        if reverse {
            s.sel.0.reverse();
        }
        Ok(s)
    }

    /// The faces of these entities (faces of edges and vertices; the faces themselves).
    fn faces(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.walk(py, TopoKind::Face)
    }

    /// The edges of these entities (edges of faces and vertices), without repeats.
    fn edges(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.walk(py, TopoKind::Edge)
    }

    /// The vertices of these entities, without repeats.
    fn vertices(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.walk(py, TopoKind::Vertex)
    }

    /// The persistent references of the entities (`EntityRef` JSON, see `Entity.to_ref`).
    fn to_refs<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let s = self.sel.clone();
        let refs = with_view(py, &self.doc, &self.held(), move |v| {
            s.iter()
                .map(|h| select::to_entity_ref(v, h))
                .collect::<Result<Vec<_>, _>>()
        })?;
        let out = PyList::empty(py);
        for r in &refs {
            let v = serde_json::to_value(r).map_err(|e| AmalgamError::new_err(e.to_string()))?;
            out.append(to_py(py, &v)?)?;
        }
        Ok(out)
    }

    fn __repr__(&self) -> String {
        let kinds: Vec<&str> = {
            let mut k: Vec<&str> = self.sel.iter().map(|h| kind_name(h.kind)).collect();
            k.dedup();
            k
        };
        format!(
            "<amalgam.Selection of {} {}>",
            self.sel.len(),
            if kinds.len() == 1 {
                kinds[0]
            } else {
                "entities"
            }
        )
    }
}

/// One face, edge, vertex or mesh face group of an evaluated body at one document revision.
/// The base class of `Face`, `Edge`, `Vertex` and `FaceGroup`. Geometry reads raise
/// `StaleEntityError` once the document changed; `to_ref()` gives the reference that
/// survives edits.
#[pyclass(module = "amalgam", name = "Entity", subclass, frozen)]
#[derive(Debug)]
pub struct PyEntity {
    pub(crate) doc: Py<PyDocument>,
    pub(crate) h: Handle,
}

/// A face of a solid body.
#[pyclass(module = "amalgam", name = "Face", extends = PyEntity, frozen)]
#[derive(Debug)]
pub struct PyFace;

/// An edge of a solid body.
#[pyclass(module = "amalgam", name = "Edge", extends = PyEntity, frozen)]
#[derive(Debug)]
pub struct PyEdge;

/// A vertex of a solid body.
#[pyclass(module = "amalgam", name = "Vertex", extends = PyEntity, frozen)]
#[derive(Debug)]
pub struct PyVertex;

/// A face group of a mesh body.
#[pyclass(module = "amalgam", name = "FaceGroup", extends = PyEntity, frozen)]
#[derive(Debug)]
pub struct PyFaceGroup;

impl PyEntity {
    fn geom(&self, py: Python<'_>) -> PyResult<GeomFingerprint> {
        let h = self.h;
        with_view(py, &self.doc, &[h.revision], move |v| v.geometry(&h))
    }

    fn one(&self) -> PySelection {
        PySelection {
            doc: Python::attach(|py| self.doc.clone_ref(py)),
            sel: Selection(vec![self.h]),
        }
    }
}

#[pymethods]
impl PyEntity {
    /// `"face"`, `"edge"`, `"vertex"` or `"face_group"`.
    #[getter]
    fn kind(&self) -> &'static str {
        kind_name(self.h.kind)
    }

    /// Index in the body (`amg-brep` in-shape index, or the face group id).
    #[getter]
    fn index(&self) -> u32 {
        self.h.index
    }

    /// The document revision the handle was selected at.
    #[getter]
    fn revision(&self) -> u64 {
        self.h.revision.0
    }

    /// The body the entity belongs to.
    #[getter]
    fn body(&self, py: Python<'_>) -> PyBody {
        PyBody::new(self.doc.clone_ref(py), self.h.body)
    }

    /// True while the document is at the handle's revision.
    #[getter]
    fn valid(&self, py: Python<'_>) -> bool {
        self.doc.bind(py).borrow().revision() == self.h.revision
    }

    /// Surface or curve class: `"plane"`, `"cylinder"`, ..., `"line"`, `"circle"`, ...,
    /// `"point"`.
    #[getter]
    fn geom_class(&self, py: Python<'_>) -> PyResult<&'static str> {
        Ok(class_name(self.geom(py)?.class))
    }

    /// Area in mm² (faces, face groups), length in mm (edges), 0 for vertices.
    #[getter]
    fn measure(&self, py: Python<'_>) -> PyResult<f64> {
        Ok(self.geom(py)?.measure)
    }

    /// Area in mm² of a face or face group; `None` for edges and vertices.
    #[getter]
    fn area(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        matches!(self.h.kind, TopoKind::Face | TopoKind::FaceGroup)
            .then(|| self.geom(py).map(|g| g.measure))
            .transpose()
    }

    /// Length in mm of an edge; `None` otherwise.
    #[getter]
    fn length(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        (self.h.kind == TopoKind::Edge)
            .then(|| self.geom(py).map(|g| g.measure))
            .transpose()
    }

    /// Area- or length-weighted centre `(x, y, z)` in mm; a vertex's point.
    #[getter]
    fn centroid(&self, py: Python<'_>) -> PyResult<Xyz> {
        Ok(xyz(self.geom(py)?.centroid))
    }

    /// Outward unit normal of a planar face (or face group); `None` otherwise.
    #[getter]
    fn normal(&self, py: Python<'_>) -> PyResult<Option<Xyz>> {
        let g = self.geom(py)?;
        Ok(
            (g.class == GeomClass::Plane && self.h.kind != TopoKind::Edge)
                .then_some(g.axis)
                .flatten()
                .map(xyz),
        )
    }

    /// Plane normal, cylinder / cone / torus axis, line direction or circle normal (unit);
    /// `None` otherwise.
    #[getter]
    fn axis(&self, py: Python<'_>) -> PyResult<Option<Xyz>> {
        Ok(self.geom(py)?.axis.map(xyz))
    }

    /// Radius in mm of a circle, cylinder or sphere (cone: reference radius; torus: minor
    /// radius); `None` otherwise.
    #[getter]
    fn radius(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        Ok(self.geom(py)?.radius)
    }

    /// Bounding box `((xmin, ymin, zmin), (xmax, ymax, zmax))` in mm.
    #[getter]
    fn bbox(&self, py: Python<'_>) -> PyResult<(Xyz, Xyz)> {
        let b = self.geom(py)?.bbox;
        Ok((xyz(b.min), xyz(b.max)))
    }

    /// Distance in mm from `point` to the entity (0 on it).
    fn distance(&self, py: Python<'_>, point: &Bound<'_, PyAny>) -> PyResult<f64> {
        let p = parse_point(py, point)?;
        let h = self.h;
        with_view(py, &self.doc, &[h.revision], move |v| v.distance(&h, p))
    }

    /// The faces of this entity (an edge's or vertex's faces; a face itself).
    fn faces(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.one().walk(py, TopoKind::Face)
    }

    /// The edges of this entity.
    fn edges(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.one().walk(py, TopoKind::Edge)
    }

    /// The vertices of this entity.
    fn vertices(&self, py: Python<'_>) -> PyResult<PySelection> {
        self.one().walk(py, TopoKind::Vertex)
    }

    /// Entities touching this one, of the same kind unless `kind` (`"face"`, `"edge"`,
    /// `"vertex"`) says otherwise.
    #[pyo3(signature = (kind = None))]
    fn adjacent(&self, py: Python<'_>, kind: Option<&str>) -> PyResult<PySelection> {
        let k = match kind {
            None => self.h.kind,
            Some("face") => TopoKind::Face,
            Some("edge") => TopoKind::Edge,
            Some("vertex") => TopoKind::Vertex,
            Some(other) => {
                return Err(field(
                    py,
                    "kind",
                    format!("`{other}` is not \"face\", \"edge\" or \"vertex\""),
                ));
            }
        };
        let h = self.h;
        let out = with_view(py, &self.doc, &[h.revision], move |v| {
            let all = select::entities(v, h.body, k)?;
            select::filter(v, &all, &Filter::Adjacent(h))
        })?;
        Ok(PySelection {
            doc: self.doc.clone_ref(py),
            sel: out,
        })
    }

    /// The persistent reference to this entity for a feature field: the `EntityRef` JSON
    /// (`{"Topo": {"body", "kind", "name", "fingerprint", "key"}}`) of raw commands. Unlike the
    /// handle, a feature holding it survives later edits.
    fn to_ref<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let h = self.h;
        let r = with_view(py, &self.doc, &[h.revision], move |v| {
            select::to_entity_ref(v, &h)
        })?;
        let v = serde_json::to_value(&r).map_err(|e| AmalgamError::new_err(e.to_string()))?;
        to_py(py, &v)
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        other
            .cast::<PyEntity>()
            .is_ok_and(|o| o.get().doc.is(&self.doc) && o.get().h == self.h)
    }

    fn __hash__(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut s = std::collections::hash_map::DefaultHasher::new();
        self.doc.as_ptr().hash(&mut s);
        self.h.hash(&mut s);
        s.finish()
    }

    fn __repr__(&self) -> String {
        format!(
            "<amalgam.{} {} of body {}.{} (revision {})>",
            match self.h.kind {
                TopoKind::Face => "Face",
                TopoKind::Edge => "Edge",
                TopoKind::Vertex => "Vertex",
                TopoKind::FaceGroup => "FaceGroup",
            },
            self.h.index,
            self.h.body.origin.0,
            self.h.body.slot,
            self.h.revision.0
        )
    }
}

fn entity_measure<'py>(
    py: Python<'py>,
    e: &amg_features::inspect::measure::EntityMeasure,
) -> PyResult<Bound<'py, PyDict>> {
    use amg_features::inspect::measure::Exactness;
    let d = PyDict::new(py);
    d.set_item("kind", e.kind.name())?;
    d.set_item("position", e.position.map(xyz))?;
    d.set_item("length", e.length.map(|l| l.to_mm()))?;
    d.set_item("area", e.area.map(|a| a.get()))?;
    d.set_item("volume", e.volume.map(|v| v.get()))?;
    d.set_item("centroid", e.centroid.map(xyz))?;
    d.set_item("direction", e.direction.map(|v| xyz(v.get())))?;
    d.set_item("radius", e.radius.map(|r| r.to_mm()))?;
    d.set_item("bbox", e.bbox.map(|b| (xyz(b.min), xyz(b.max))))?;
    d.set_item("face_count", e.face_count)?;
    d.set_item(
        "deflection",
        match e.exactness {
            Exactness::Exact => None,
            Exactness::Tessellated { deflection } => Some(deflection),
        },
    )?;
    Ok(d)
}

/// Measures one entity, or two with the pair results (S05 measure, world space): a dict
/// `{"first": {...}, "second": {...} | None, "pair": {"distance", "a", "b", "intersecting",
/// "angle", "center_distance"} | None}`. Per entity: `kind`, `position`, `length`, `area`,
/// `volume`, `centroid`, `direction`, `radius`, `bbox`, `face_count` and `deflection` (`None`
/// when exact; the tessellation's chordal deflection otherwise); `None` where not applicable.
/// Lengths mm, areas mm², volumes mm³, angles radians.
#[pyfunction]
#[pyo3(signature = (a, b = None))]
pub(crate) fn measure<'py>(
    py: Python<'py>,
    a: PyRef<'_, PyEntity>,
    b: Option<PyRef<'_, PyEntity>>,
) -> PyResult<Bound<'py, PyDict>> {
    if b.as_ref().is_some_and(|b| !b.doc.is(&a.doc)) {
        return Err(field(py, "b", "the entities are from different documents"));
    }
    let (ha, hb) = (a.h, b.as_ref().map(|b| b.h));
    let report = {
        let mut doc = a.doc.bind(py).borrow_mut();
        let doc = &mut doc.doc;
        super::blocking::run(py, move |c| crate::ops::measure(doc, &ha, hb.as_ref(), c))?
    };
    let out = PyDict::new(py);
    out.set_item("first", entity_measure(py, &report.first)?)?;
    out.set_item(
        "second",
        report
            .second
            .as_ref()
            .map(|e| entity_measure(py, e))
            .transpose()?,
    )?;
    match &report.pair {
        Some(p) => {
            let d = PyDict::new(py);
            d.set_item("distance", p.min_distance.distance.to_mm())?;
            d.set_item("a", xyz(p.min_distance.a.point))?;
            d.set_item("b", xyz(p.min_distance.b.point))?;
            d.set_item("intersecting", p.min_distance.intersecting)?;
            d.set_item("angle", p.angle.as_ref().map(|a| a.angle.to_rad()))?;
            d.set_item("center_distance", p.center_distance.to_mm())?;
            out.set_item("pair", d)?;
        }
        None => out.set_item("pair", py.None())?,
    }
    Ok(out)
}

/// `Feature.resolutions`: one dict per reference the feature resolved (naming note §7).
pub(crate) fn resolutions<'py>(
    py: Python<'py>,
    records: &[amg_doc::ResolutionRecord],
) -> PyResult<Bound<'py, PyList>> {
    let json = |r: &amg_doc::EntityRef| -> PyResult<Bound<'py, PyAny>> {
        let v = serde_json::to_value(r).map_err(|e| AmalgamError::new_err(e.to_string()))?;
        to_py(py, &v)
    };
    let out = PyList::empty(py);
    for rec in records {
        let d = PyDict::new(py);
        d.set_item("ref", json(&rec.r)?)?;
        let kind = match &rec.r {
            amg_doc::EntityRef::Topo(t) => t.kind,
            _ => TopoKind::Face,
        };
        match &rec.result {
            Ok(xs) => {
                d.set_item("ok", true)?;
                d.set_item("error", py.None())?;
                let list = PyList::empty(py);
                for x in xs {
                    let r = PyDict::new(py);
                    r.set_item("body", (x.body.origin.0, x.body.slot))?;
                    r.set_item("kind", kind_name(x.kind))?;
                    r.set_item("index", x.index)?;
                    r.set_item(
                        "quality",
                        match x.quality {
                            amg_doc::MatchQuality::Exact => "exact",
                            amg_doc::MatchQuality::Disambiguated => "disambiguated",
                            amg_doc::MatchQuality::Widened => "widened",
                            amg_doc::MatchQuality::FingerprintOnly => "fingerprint_only",
                        },
                    )?;
                    r.set_item(
                        "warning",
                        x.warning
                            .map(|w| amg_doc::naming::warning_message(&w, kind)),
                    )?;
                    list.append(r)?;
                }
                d.set_item("resolved", list)?;
            }
            Err(e) => {
                d.set_item("ok", false)?;
                d.set_item("error", e.to_string())?;
                d.set_item("resolved", PyList::empty(py))?;
            }
        }
        let current = PyList::empty(py);
        for c in &rec.current {
            current.append(json(c)?)?;
        }
        d.set_item("current", current)?;
        out.append(d)?;
    }
    Ok(out)
}

/// `Body.section_stats(plane, offset=0.0)` (SCR-17): the section of body `id` of `doc` on
/// `plane`, a planar `Face` / `FaceGroup` (moved `offset` mm along its outward normal),
/// `"xy"`, `"yz"` or `"xz"` (world planes through the origin with normals +z, +x and −y, moved
/// `offset` mm along them), or `(point, normal)` (normal a direction such as `"+z"` or
/// `(x, y, z)`; moved `offset` mm along the unit normal).
pub(crate) fn section_stats<'py>(
    py: Python<'py>,
    doc: &Py<PyDocument>,
    id: BodyId,
    plane: &Bound<'py, PyAny>,
    offset: f64,
) -> PyResult<Bound<'py, PyDict>> {
    use crate::ops::{SectionPlane, section_stats_in};
    use amg_jobs::{JobCtx, Priority};

    if !offset.is_finite() {
        return Err(field(py, "offset", "not finite"));
    }
    let (plane, held) = if let Ok(e) = plane.cast::<PyEntity>() {
        let e = e.get();
        if !e.doc.is(doc) {
            return Err(field(
                py,
                "plane",
                "the face is from another document than the body",
            ));
        }
        (SectionPlane::Face { face: e.h, offset }, vec![e.h.revision])
    } else {
        let (origin, normal) = if let Ok(name) = plane.cast::<PyString>() {
            let p = match name.to_str()?.trim().to_ascii_lowercase().as_str() {
                "xy" => amg_core::Plane::XY,
                "yz" => amg_core::Plane::YZ,
                "xz" => amg_core::Plane::XZ,
                other => {
                    return Err(field(
                        py,
                        "plane",
                        format!(
                            "`{other}` is not a plane (\"xy\", \"yz\", \"xz\", a planar face or (point, normal))"
                        ),
                    ));
                }
            };
            (p.origin, p.normal.get())
        } else {
            let (p, n): (Bound<'py, PyAny>, Bound<'py, PyAny>) = plane.extract().map_err(|_| {
                field(
                    py,
                    "plane",
                    "expected a planar Face or FaceGroup, \"xy\", \"yz\", \"xz\" or (point, normal)",
                )
            })?;
            (parse_point(py, &p)?, parse_dir(py, "plane", &n)?)
        };
        let shift = normal.try_normalize().unwrap_or(Vec3::ZERO) * offset;
        (
            SectionPlane::Point {
                origin: origin + shift,
                normal,
            },
            Vec::new(),
        )
    };
    let jobs = Arc::clone(doc.bind(py).borrow().doc.jobs());
    let r = doc
        .bind(py)
        .borrow_mut()
        .select_with(py, &held, move |v, c| {
            jobs.install(Priority::Interactive, || {
                section_stats_in(v, id, &plane, &JobCtx::with_token(c.clone()))
            })
        })?;
    let d = PyDict::new(py);
    d.set_item("area", r.area_mm2)?;
    d.set_item("perimeter", r.perimeter_mm)?;
    d.set_item("loops", r.loops)?;
    d.set_item("open_loops", r.open_loops)?;
    d.set_item("origin", (r.origin[0], r.origin[1], r.origin[2]))?;
    d.set_item("normal", (r.normal[0], r.normal[1], r.normal[2]))?;
    Ok(d)
}

/// A cache of selector geometry per document revision, kept by [`PyDocument`].
pub(crate) type Cache = Option<(Revision, Arc<select::SelectCache>)>;
