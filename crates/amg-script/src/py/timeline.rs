//! `amalgam.Timeline` and `amalgam.Feature`.

use amg_doc::{Command, FeatureId, Health, ParamKind};
use pyo3::exceptions::{PyIndexError, PyKeyError, PyTypeError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyInt, PyList, PyString};

use super::convert::to_py;
use super::doc::PyDocument;
use super::errors::{AmalgamError, not_found};
use super::params::PyParam;

/// The timeline of a document (`doc.timeline`): its features in order and the rollback
/// marker. `doc.timeline[0]` is the first feature, `doc.timeline["Extrude1"]` the feature
/// with that name.
#[pyclass(module = "amalgam", name = "Timeline", frozen)]
#[derive(Debug)]
pub struct PyTimeline {
    pub(crate) doc: Py<PyDocument>,
}

impl PyTimeline {
    fn ids(&self, py: Python<'_>) -> Vec<FeatureId> {
        self.doc
            .bind(py)
            .borrow()
            .design()
            .timeline()
            .nodes()
            .map(|n| n.id)
            .collect()
    }
}

/// A feature id from a `Feature` or an int.
pub(crate) fn feature_id(o: &Bound<'_, PyAny>) -> PyResult<FeatureId> {
    if let Ok(f) = o.cast::<PyFeature>() {
        Ok(f.get().id)
    } else if o.cast::<PyInt>().is_ok() {
        Ok(FeatureId(o.extract()?))
    } else {
        Err(PyTypeError::new_err(format!(
            "expected a Feature or a feature id, got {}",
            o.get_type().name()?
        )))
    }
}

/// Feature ids from `Feature` objects, ints, or a list of them.
fn feature_ids(obj: &Bound<'_, PyAny>) -> PyResult<Vec<FeatureId>> {
    if obj.cast::<PyFeature>().is_ok() || obj.cast::<PyInt>().is_ok() {
        return Ok(vec![feature_id(obj)?]);
    }
    obj.try_iter()?.map(|o| feature_id(&o?)).collect()
}

#[pymethods]
impl PyTimeline {
    fn __len__(&self, py: Python<'_>) -> usize {
        self.doc.bind(py).borrow().design().timeline().len()
    }

    /// The feature at an index (negative counts from the end) or with a name.
    fn __getitem__(&self, py: Python<'_>, key: &Bound<'_, PyAny>) -> PyResult<PyFeature> {
        let ids = self.ids(py);
        if let Ok(name) = key.cast::<PyString>() {
            let name = name.to_str()?;
            let doc = self.doc.bind(py).borrow();
            let found = doc
                .design()
                .timeline()
                .nodes()
                .find(|n| n.name.as_deref() == Some(name))
                .map(|n| n.id);
            return found
                .map(|id| PyFeature::new(self.doc.clone_ref(py), id))
                .ok_or_else(|| PyKeyError::new_err(name.to_owned()));
        }
        let i: isize = key.extract()?;
        let n = ids.len() as isize;
        let at = if i < 0 { i + n } else { i };
        if !(0..n).contains(&at) {
            return Err(PyIndexError::new_err("timeline index out of range"));
        }
        Ok(PyFeature::new(self.doc.clone_ref(py), ids[at as usize]))
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyList::new(py, self.features(py))?
            .try_iter()?
            .into_any()
            .unbind())
    }

    /// Every feature, in timeline order.
    fn features(&self, py: Python<'_>) -> Vec<PyFeature> {
        self.ids(py)
            .into_iter()
            .map(|id| PyFeature::new(self.doc.clone_ref(py), id))
            .collect()
    }

    /// The feature with id `id`; `NotFoundError` if there is none.
    fn by_id(&self, py: Python<'_>, id: u64) -> PyResult<PyFeature> {
        let id = FeatureId(id);
        if self.doc.bind(py).borrow().design().timeline().contains(id) {
            Ok(PyFeature::new(self.doc.clone_ref(py), id))
        } else {
            Err(not_found(py, "feature", format!("#{}", id.0)))
        }
    }

    /// The rollback marker: the number of features that are computed (`len(timeline)` when
    /// nothing is rolled back). Setting it is a command.
    #[getter]
    fn marker(&self, py: Python<'_>) -> usize {
        self.doc.bind(py).borrow().design().timeline().marker()
    }

    #[setter]
    fn set_marker(&self, py: Python<'_>, index: usize) -> PyResult<()> {
        self.doc
            .bind(py)
            .borrow_mut()
            .apply_one(py, Command::SetMarker { index })?;
        Ok(())
    }

    /// Moves `feature` (a Feature or id) to final index `to`. `CommandError` if that would put
    /// it before one of its inputs.
    #[pyo3(name = "move")]
    fn move_feature(&self, py: Python<'_>, feature: &Bound<'_, PyAny>, to: usize) -> PyResult<()> {
        for id in feature_ids(feature)? {
            self.doc
                .bind(py)
                .borrow_mut()
                .apply_one(py, Command::MoveFeature { id, to })?;
        }
        Ok(())
    }

    /// Deletes features (a Feature, an id, or a list of them), all or none. Their model
    /// parameters become user parameters.
    fn delete(&self, py: Python<'_>, features: &Bound<'_, PyAny>) -> PyResult<()> {
        let ids = feature_ids(features)?;
        self.doc
            .bind(py)
            .borrow_mut()
            .apply_one(py, Command::DeleteFeatures { ids })?;
        Ok(())
    }

    /// Suppresses (or with `suppressed=False` unsuppresses) features, as one command.
    #[pyo3(signature = (features, suppressed = true))]
    fn suppress(
        &self,
        py: Python<'_>,
        features: &Bound<'_, PyAny>,
        suppressed: bool,
    ) -> PyResult<()> {
        let ids = feature_ids(features)?;
        self.doc
            .bind(py)
            .borrow_mut()
            .apply_one(py, Command::SetSuppressed { ids, suppressed })?;
        Ok(())
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        let doc = self.doc.bind(py).borrow();
        let t = doc.design().timeline();
        format!(
            "<amalgam.Timeline {} features, marker {}>",
            t.len(),
            t.marker()
        )
    }
}

/// One timeline feature. Reads are live; writes are commands. `health` and `messages` read
/// the evaluated state, so they recompute first if the design changed.
#[pyclass(module = "amalgam", name = "Feature", frozen, eq, hash)]
#[derive(Debug)]
pub struct PyFeature {
    pub(crate) doc: Py<PyDocument>,
    pub(crate) id: FeatureId,
}

impl PartialEq for PyFeature {
    fn eq(&self, other: &PyFeature) -> bool {
        self.doc.is(&other.doc) && self.id == other.id
    }
}

impl std::hash::Hash for PyFeature {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.doc.as_ptr().hash(state);
        self.id.hash(state);
    }
}

impl PyFeature {
    pub(crate) fn new(doc: Py<PyDocument>, id: FeatureId) -> PyFeature {
        PyFeature { doc, id }
    }

    /// Runs `f` on the node and its index; `NotFoundError` if the feature was deleted.
    fn with<T>(
        &self,
        py: Python<'_>,
        f: impl FnOnce(&amg_doc::FeatureNode, usize) -> T,
    ) -> PyResult<T> {
        let doc = self.doc.bind(py).borrow();
        match doc.design().timeline().node(self.id) {
            Some((i, n)) => Ok(f(n, i)),
            None => Err(not_found(py, "feature", format!("#{}", self.id.0))),
        }
    }

    fn apply(&self, py: Python<'_>, cmd: Command) -> PyResult<()> {
        self.doc.bind(py).borrow_mut().apply_one(py, cmd)?;
        Ok(())
    }

    /// `(health, messages)` of the evaluated feature.
    fn health_of(&self, py: Python<'_>) -> PyResult<(&'static str, Vec<String>)> {
        self.with(py, |_, _| ())?;
        let eval = self.doc.bind(py).borrow_mut().evaluated(py)?;
        Ok(match eval.node(self.id).map(|n| &n.health) {
            Some(Health::Ok) => ("ok", Vec::new()),
            Some(Health::Warning(w)) => ("warning", w.iter().map(|d| d.message.clone()).collect()),
            Some(Health::Error(d)) => ("error", vec![d.message.clone()]),
            Some(Health::Suppressed) => ("suppressed", Vec::new()),
            Some(Health::RolledBack) | None => ("rolled_back", Vec::new()),
        })
    }
}

#[pymethods]
impl PyFeature {
    /// The feature id (also names its bodies).
    #[getter]
    fn id(&self) -> u64 {
        self.id.0
    }

    /// The registered kind, e.g. `"solid.extrude"`.
    #[getter]
    fn kind(&self, py: Python<'_>) -> PyResult<String> {
        self.with(py, |n, _| n.feature.kind().to_owned())
    }

    /// The display name (the kind if none was given). Setting it is a command; `None` or `""`
    /// restores the default.
    #[getter]
    fn name(&self, py: Python<'_>) -> PyResult<String> {
        self.with(py, |n, _| {
            n.name
                .clone()
                .unwrap_or_else(|| n.feature.kind().to_owned())
        })
    }

    #[setter]
    fn set_name(&self, py: Python<'_>, name: Option<String>) -> PyResult<()> {
        let name = name.filter(|n| !n.is_empty());
        self.apply(py, Command::RenameFeature { id: self.id, name })
    }

    /// Position in the timeline.
    #[getter]
    fn index(&self, py: Python<'_>) -> PyResult<usize> {
        self.with(py, |_, i| i)
    }

    /// Suppressed features are skipped by recompute. Setting it is a command.
    #[getter]
    fn suppressed(&self, py: Python<'_>) -> PyResult<bool> {
        self.with(py, |n, _| n.suppressed)
    }

    #[setter]
    fn set_suppressed(&self, py: Python<'_>, suppressed: bool) -> PyResult<()> {
        self.apply(
            py,
            Command::SetSuppressed {
                ids: vec![self.id],
                suppressed,
            },
        )
    }

    /// True if the feature is after the rollback marker (not computed).
    #[getter]
    fn rolled_back(&self, py: Python<'_>) -> PyResult<bool> {
        let marker = self.doc.bind(py).borrow().design().timeline().marker();
        Ok(self.with(py, |_, i| i)? >= marker)
    }

    /// `"ok"`, `"warning"`, `"error"`, `"suppressed"` or `"rolled_back"` (recomputes first if
    /// needed).
    #[getter]
    fn health(&self, py: Python<'_>) -> PyResult<&'static str> {
        Ok(self.health_of(py)?.0)
    }

    /// Error or warning messages of the last compute.
    #[getter]
    fn messages(&self, py: Python<'_>) -> PyResult<Vec<String>> {
        Ok(self.health_of(py)?.1)
    }

    /// The feature definition as its JSON data (`{"kind", "v", "data"}`), the form raw
    /// `AddFeature` / `EditFeature` commands take.
    #[getter]
    fn data<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let value = self.with(py, |n, _| serde_json::to_value(&n.feature))?;
        let value = value.map_err(|e| AmalgamError::new_err(e.to_string()))?;
        to_py(py, &value)
    }

    /// Edits the feature like its dialog's edit mode: the given fields (named as in
    /// `doc.features.schema(kind)`) replace the current values, the others stay. A field bound
    /// to a model parameter keeps it (the parameter's expression changes). One undo entry;
    /// nothing happens if no value changes. Kinds without a dialog: `edit_raw`.
    #[pyo3(signature = (**fields))]
    fn edit(&self, py: Python<'_>, fields: Option<&Bound<'_, PyDict>>) -> PyResult<()> {
        super::features::edit(py, &self.doc, self.id, fields)
    }

    /// Replaces the feature's definition by serde `data` (the `"data"` part of `data`), for
    /// any kind. One undo entry; nothing happens if it is unchanged.
    fn edit_raw(&self, py: Python<'_>, data: &Bound<'_, PyAny>) -> PyResult<()> {
        super::features::edit_raw(py, &self.doc, self.id, data)
    }

    /// The dialog's field values by field name (expressions as their text, selections as
    /// reference dicts): `feature.edit(**feature.values)` changes nothing.
    #[getter]
    fn values<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        super::features::values(py, &self.doc, self.id)
    }

    /// The references this feature resolved in the last recompute, in call order (naming
    /// note §7): `[{"ref": EntityRef, "ok": bool, "error": str | None, "resolved": [{"body":
    /// (feature, slot), "kind", "index", "quality": "exact" | "disambiguated" | "widened" |
    /// "fingerprint_only", "warning": str | None}], "current": [EntityRef]}]`. `current` is what
    /// `Document.accept_matches` would store. Recomputes first if the design changed.
    #[getter]
    fn resolutions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        self.with(py, |_, _| ())?;
        let id = self.id;
        let records = {
            let mut doc = self.doc.bind(py).borrow_mut();
            let doc = &mut doc.doc;
            super::blocking::run(py, move |c| crate::ops::resolutions(doc, id, c))?
        };
        super::select::resolutions(py, &records)
    }

    /// The faces this feature created (optionally with one role tag such as `"Blend"`,
    /// `"Lateral"`, `"EndCap"`), in every body, as a `Selection`.
    #[pyo3(signature = (role = None))]
    fn faces(&self, py: Python<'_>, role: Option<String>) -> PyResult<super::select::PySelection> {
        super::select::created_by(py, &self.doc, self.id, role, amg_doc::TopoKind::Face)
    }

    /// The edges between faces this feature created (see `faces`).
    #[pyo3(signature = (role = None))]
    fn edges(&self, py: Python<'_>, role: Option<String>) -> PyResult<super::select::PySelection> {
        super::select::created_by(py, &self.doc, self.id, role, amg_doc::TopoKind::Edge)
    }

    /// The vertices between faces this feature created (see `faces`).
    #[pyo3(signature = (role = None))]
    fn vertices(
        &self,
        py: Python<'_>,
        role: Option<String>,
    ) -> PyResult<super::select::PySelection> {
        super::select::created_by(py, &self.doc, self.id, role, amg_doc::TopoKind::Vertex)
    }

    /// The model parameters of this feature's expression fields.
    #[getter]
    fn params(&self, py: Python<'_>) -> PyResult<Vec<PyParam>> {
        self.with(py, |_, _| ())?;
        let ids: Vec<_> = self
            .doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .iter()
            .filter(|(_, p)| p.kind == ParamKind::Model { owner: self.id })
            .map(|(id, _)| id)
            .collect();
        Ok(ids
            .into_iter()
            .map(|id| PyParam::new(self.doc.clone_ref(py), id))
            .collect())
    }

    /// Deletes the feature (its model parameters become user parameters).
    fn delete(&self, py: Python<'_>) -> PyResult<()> {
        self.apply(py, Command::DeleteFeatures { ids: vec![self.id] })
    }

    /// Moves the feature to final index `to`.
    #[pyo3(name = "move")]
    fn move_to(&self, py: Python<'_>, to: usize) -> PyResult<()> {
        self.apply(py, Command::MoveFeature { id: self.id, to })
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        match self.with(py, |n, i| (i, n.feature.kind().to_owned(), n.name.clone())) {
            Ok((i, kind, Some(name))) => {
                format!("<amalgam.Feature #{} {name:?} ({kind}) at {i}>", self.id.0)
            }
            Ok((i, kind, None)) => format!("<amalgam.Feature #{} ({kind}) at {i}>", self.id.0),
            Err(_) => format!("<amalgam.Feature #{} (deleted)>", self.id.0),
        }
    }
}
