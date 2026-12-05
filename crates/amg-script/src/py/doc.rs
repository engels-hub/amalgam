//! `amalgam.Document` and `amalgam.Transaction`.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use amg_doc::{
    BodyId, Command, CommandOutcome, CreatedId, Design, Evaluated, GroupToken, Revision,
    SaveOptions,
};
use amg_features::io::ExportRefinement;
use amg_io::Format;
use amg_jobs::CancelToken;
use pyo3::exceptions::PyTypeError;
use pyo3::prelude::*;
use pyo3::types::{PyList, PyString, PyTuple, PyType};

use super::blocking::{jobs, run};
use super::bodies::{PyBodies, PyBody};
use super::convert::{report, to_json, to_py};
use super::errors::{AmalgamError, FeatureFailed, ScriptResultExt, field};
use super::params::PyParams;
use super::timeline::PyTimeline;
use crate::ScriptError;
use crate::host::ScriptDoc;
use crate::ops::{self, BodyFilter, BodyProps, ExportRequest};
use crate::select::{SelectCache, SelectView};

/// A design: its parameters, timeline and bodies, with undo history.
///
/// Create one with `amalgam.new()` / `Document()` or open a file with `amalgam.open(path)`.
/// Every edit is a command and one undo entry; `with doc.transaction("label"):` groups edits
/// into one entry. Reads of evaluated state (bodies, feature health) recompute first when the
/// design changed, so they never see stale geometry. Lengths are millimetres, angles radians.
#[pyclass(module = "amalgam", name = "Document")]
#[derive(Debug)]
pub struct PyDocument {
    pub(crate) doc: ScriptDoc,
    /// Body properties of the current revision, by body.
    props: HashMap<BodyId, BodyProps>,
    props_revision: Revision,
    /// Selector geometry of one revision (SCR-09).
    select: super::select::Cache,
}

impl PyDocument {
    fn wrap(doc: ScriptDoc) -> PyDocument {
        let props_revision = doc.document().history().revision();
        PyDocument {
            doc,
            props: HashMap::new(),
            props_revision,
            select: None,
        }
    }

    /// The current design.
    pub(crate) fn design(&self) -> &Design {
        self.doc.document().design()
    }

    /// The document revision (moves on every edit, undo and redo).
    pub(crate) fn revision(&self) -> Revision {
        self.doc.document().history().revision()
    }

    /// Applies `cmds` as one undo entry (merged into an open transaction).
    pub(crate) fn apply_commands(
        &mut self,
        py: Python<'_>,
        label: &str,
        cmds: Vec<Command>,
    ) -> PyResult<Vec<CommandOutcome>> {
        self.doc.apply(label, cmds).py_err(py)
    }

    /// Applies one command with its own label.
    pub(crate) fn apply_one(&mut self, py: Python<'_>, cmd: Command) -> PyResult<CommandOutcome> {
        let label = cmd.label();
        let mut out = self.apply_commands(py, label, vec![cmd])?;
        out.pop()
            .ok_or_else(|| AmalgamError::new_err("a command produced no outcome"))
    }

    /// The evaluated state of the current revision, recomputing first (GIL released, Ctrl+C
    /// polled).
    pub(crate) fn evaluated(&mut self, py: Python<'_>) -> PyResult<Arc<Evaluated>> {
        let doc = &mut self.doc;
        run(py, |c| doc.evaluated(c))
    }

    /// Runs selector work `f` on a view of the current revision (recomputing first, GIL
    /// released, Ctrl+C polled), with the geometry cache of that revision. `held` are the
    /// revisions of the handles `f` uses: any other than the current one raises
    /// `StaleEntityError` before anything is computed.
    pub(crate) fn select<R, F>(&mut self, py: Python<'_>, held: &[Revision], f: F) -> PyResult<R>
    where
        R: Send,
        F: FnOnce(&SelectView<'_>) -> Result<R, ScriptError> + Send,
    {
        self.select_with(py, held, move |v, _| f(v))
    }

    /// [`select`](Self::select) for work that polls the call's [`CancelToken`] (Ctrl+C) and
    /// may run on the document's job system ([`ScriptDoc::jobs`]).
    pub(crate) fn select_with<R, F>(
        &mut self,
        py: Python<'_>,
        held: &[Revision],
        f: F,
    ) -> PyResult<R>
    where
        R: Send,
        F: FnOnce(&SelectView<'_>, &CancelToken) -> Result<R, ScriptError> + Send,
    {
        let now = self.revision();
        if let Some(&old) = held.iter().find(|r| **r != now) {
            return Err(super::errors::to_pyerr(
                py,
                &ScriptError::StaleEntity { held: old, now },
            ));
        }
        let eval = self.evaluated(py)?;
        let cache = match &self.select {
            Some((r, c)) if *r == now => Arc::clone(c),
            _ => {
                let c = Arc::new(SelectCache::new());
                self.select = Some((now, Arc::clone(&c)));
                c
            }
        };
        run(py, move |c| {
            let v = SelectView::with_cache(&eval, amg_doc::naming::default_kernel(), now, cache);
            f(&v, c)
        })
    }

    /// Properties of one body at the current revision (cached per revision).
    pub(crate) fn body_props(&mut self, py: Python<'_>, id: BodyId) -> PyResult<BodyProps> {
        let revision = self.revision();
        if revision != self.props_revision {
            self.props.clear();
            self.props_revision = revision;
        }
        if let Some(p) = self.props.get(&id) {
            return Ok(p.clone());
        }
        let doc = &mut self.doc;
        let report = run(py, |c| ops::properties(doc, &BodyFilter::Ids(vec![id]), c))?;
        // One row per placement; the first is the body's own placement (one in a part design).
        let row = report.bodies.into_iter().next().ok_or_else(|| {
            super::errors::not_found(
                py,
                "visible placement of body",
                format!("{}.{}", id.origin.0, id.slot),
            )
        })?;
        self.props.insert(id, row.clone());
        Ok(row)
    }
}

/// `(kind, id)` of a created id, as Python sees it.
fn created<'py>(py: Python<'py>, c: &CreatedId) -> PyResult<Bound<'py, PyTuple>> {
    let (kind, id) = match c {
        CreatedId::Feature(f) => ("feature", f.0),
        CreatedId::Param(p) => ("param", p.0),
        CreatedId::Component(c) => ("component", c.0),
        CreatedId::Occurrence(o) => ("occurrence", o.0),
        CreatedId::Group(g) => ("group", g.0),
        CreatedId::Ext(k) => ("ext", k.id),
        CreatedId::Config(c) => ("config", c.0),
    };
    PyTuple::new(
        py,
        [
            kind.into_pyobject(py)?.into_any(),
            id.into_pyobject(py)?.into_any(),
        ],
    )
}

/// One `Command` from its externally tagged JSON (`{"AddParam": {...}}`, or `"RevertPositions"`).
fn command(py: Python<'_>, obj: &Bound<'_, PyAny>) -> PyResult<Command> {
    let value = if let Ok(s) = obj.cast::<PyString>() {
        let text = s.to_str()?;
        match serde_json::from_str::<serde_json::Value>(text) {
            Ok(v) => v,
            // A bare unit variant such as `"RevertPositions"`.
            Err(_) => serde_json::Value::String(text.to_owned()),
        }
    } else {
        to_json(obj)?
    };
    serde_json::from_value(value).map_err(|e| field(py, "command", e.to_string()))
}

fn refinement(py: Python<'_>, name: &str) -> PyResult<ExportRefinement> {
    match name {
        "low" => Ok(ExportRefinement::Low),
        "medium" => Ok(ExportRefinement::Medium),
        "high" => Ok(ExportRefinement::High),
        other => Err(field(
            py,
            "refinement",
            format!("`{other}` is not one of \"low\", \"medium\", \"high\""),
        )),
    }
}

/// `None` (every visible body), or a list of body names and `Body` objects.
pub(crate) fn body_filter(
    py: Python<'_>,
    bodies: Option<&Bound<'_, PyAny>>,
) -> PyResult<BodyFilter> {
    let Some(bodies) = bodies.filter(|b| !b.is_none()) else {
        return Ok(BodyFilter::AllVisible);
    };
    let items: Vec<Bound<'_, PyAny>> =
        if bodies.cast::<PyString>().is_ok() || bodies.cast::<PyBody>().is_ok() {
            vec![bodies.clone()]
        } else {
            bodies.try_iter()?.collect::<PyResult<_>>()?
        };
    let mut names = Vec::new();
    let mut ids = Vec::new();
    for item in &items {
        if let Ok(body) = item.cast::<PyBody>() {
            ids.push(body.borrow().id);
        } else if let Ok(name) = item.extract::<String>() {
            names.push(name);
        } else {
            return Err(field(
                py,
                "bodies",
                format!(
                    "expected body names or Body objects, got {}",
                    item.get_type().name()?
                ),
            ));
        }
    }
    match (names.is_empty(), ids.is_empty()) {
        (_, true) => Ok(BodyFilter::Names(names)),
        (true, false) => Ok(BodyFilter::Ids(ids)),
        (false, false) => Err(field(
            py,
            "bodies",
            "give either names or Body objects, not both",
        )),
    }
}

#[pymethods]
impl PyDocument {
    /// A new, empty design called `name`.
    #[new]
    #[pyo3(signature = (name = "Untitled"))]
    fn py_new(name: &str) -> PyResult<PyDocument> {
        Ok(PyDocument::wrap(ScriptDoc::new(name, jobs()?)))
    }

    /// Opens a `.amg` file. Its saved geometry cache is used, so a cached design recomputes
    /// nothing. Raises `IoError` for a missing, corrupt or too new file.
    #[staticmethod]
    fn open(py: Python<'_>, path: PathBuf) -> PyResult<PyDocument> {
        let jobs = jobs()?;
        let doc = run(py, move |_| ScriptDoc::open(&path, jobs))?;
        Ok(PyDocument::wrap(doc))
    }

    /// The design name. Setting it is a command (one undo entry).
    #[getter]
    fn name(&self) -> String {
        self.design().meta().name.clone()
    }

    #[setter]
    fn set_name(&mut self, py: Python<'_>, name: String) -> PyResult<()> {
        self.apply_one(
            py,
            Command::SetDesignMeta {
                name: Some(name),
                default_units: None,
            },
        )?;
        Ok(())
    }

    /// The file the document was opened from or last saved to, or `None`.
    #[getter]
    fn path(&self) -> Option<PathBuf> {
        self.doc.path().map(PathBuf::from)
    }

    /// Revision counter: changes on every edit, undo and redo.
    #[getter(revision)]
    fn py_revision(&self) -> u64 {
        self.revision().0
    }

    /// True if the design differs from the last saved state.
    #[getter]
    fn modified(&self) -> bool {
        self.doc.document().is_dirty()
    }

    /// What loading the file complained about (unknown feature kinds, an unusable cache).
    #[getter]
    fn warnings(&self) -> Vec<String> {
        self.doc.warnings().to_vec()
    }

    /// Id of the root component (the `context` of raw `AddFeature` commands).
    #[getter]
    fn root_component(&self) -> u64 {
        self.design().root().0
    }

    /// The user and model parameters.
    #[getter]
    fn params(slf: Py<Self>) -> PyParams {
        PyParams { doc: slf }
    }

    /// The timeline: features in order, the rollback marker, reordering.
    #[getter]
    fn timeline(slf: Py<Self>) -> PyTimeline {
        PyTimeline { doc: slf }
    }

    /// The bodies of the evaluated design.
    #[getter]
    fn bodies(slf: Py<Self>) -> PyBodies {
        PyBodies { doc: slf }
    }

    /// The sketches (SCR-10): `doc.sketches.add("xy")`, then `with sketch.edit() as e:`.
    /// The features: `doc.features.add(kind, **fields)`, generated creators
    /// (`doc.features.solid.extrude(...)`), `add_raw(kind, data)` and `schema(kind)` (SCR-02).
    #[getter]
    fn features(slf: Py<Self>) -> super::features::PyFeatures {
        super::features::PyFeatures::new(slf)
    }

    #[getter]
    fn sketches(slf: Py<Self>) -> super::sketch::PySketches {
        super::sketch::PySketches { doc: slf }
    }

    /// Saves to `path`, or to the current file, and returns the path written. With `cache`
    /// (default) the geometry cache is saved too, so the file reopens without recomputing.
    #[pyo3(signature = (path = None, *, cache = true))]
    fn save(&mut self, py: Python<'_>, path: Option<PathBuf>, cache: bool) -> PyResult<PathBuf> {
        let doc = &mut self.doc;
        run(py, move |c| {
            let mut opts = SaveOptions::default();
            if cache {
                doc.evaluated(c)?;
                opts.cache = Some(doc.document().cache_export());
            }
            doc.save_in(
                path.as_deref(),
                &opts,
                &amg_jobs::JobCtx::with_token(c.clone()),
            )
        })
    }

    /// Steps back one undo entry; False if there is nothing to undo. Not allowed inside a
    /// transaction.
    fn undo(&mut self) -> PyResult<bool> {
        self.no_transaction("undo")?;
        Ok(self.doc.undo())
    }

    /// Steps forward one undo entry; False if there is nothing to redo. Not allowed inside a
    /// transaction.
    fn redo(&mut self) -> PyResult<bool> {
        self.no_transaction("redo")?;
        Ok(self.doc.redo())
    }

    /// True if `undo()` would do something.
    #[getter]
    fn can_undo(&self) -> bool {
        self.doc.document().history().can_undo()
    }

    /// True if `redo()` would do something.
    #[getter]
    fn can_redo(&self) -> bool {
        self.doc.document().history().can_redo()
    }

    /// Label of the entry `undo()` would revert, or `None`.
    #[getter]
    fn undo_label(&self) -> Option<String> {
        self.doc.document().undo_label().map(str::to_owned)
    }

    /// Label of the entry `redo()` would reapply, or `None`.
    #[getter]
    fn redo_label(&self) -> Option<String> {
        self.doc.document().redo_label().map(str::to_owned)
    }

    /// The applied undo entries, oldest first: `{"label": str, "commands": [command, ...]}`
    /// with each command in the JSON form `apply()` takes.
    fn history<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let stack = self.doc.document().history().stack();
        let out = PyList::empty(py);
        for e in stack.entries().take(stack.applied()) {
            let commands = serde_json::to_value(&e.commands)
                .map_err(|err| AmalgamError::new_err(err.to_string()))?;
            let entry = pyo3::types::PyDict::new(py);
            entry.set_item("label", &e.label)?;
            entry.set_item("commands", to_py(py, &commands)?)?;
            out.append(entry)?;
        }
        Ok(out)
    }

    /// A context manager grouping every edit inside it into one undo entry `label`:
    ///
    /// ```python
    /// with doc.transaction("Make bracket"):
    ///     doc.params.add("w", "20 mm")
    ///     doc.params["w"].expression = "25 mm"
    /// ```
    ///
    /// Edits are visible at once. If the block raises, everything it did is undone (and no
    /// redo entry is left). Transactions nest; an inner one is part of the outer entry.
    #[pyo3(signature = (label = "Script"))]
    fn transaction(slf: Py<Self>, label: &str) -> PyTransaction {
        PyTransaction {
            doc: slf,
            label: label.to_owned(),
            token: None,
        }
    }

    /// Applies raw commands: one command as a dict in the `Command` JSON form
    /// (`{"AddParam": {"name": "w", "expr": "10 mm", "unit": null, "comment": ""}}`), a JSON
    /// string of one, or a list of them. A list is atomic (all or nothing) and one undo entry
    /// (`label`, default: the first command's label). Returns the created ids as
    /// `(kind, id)` tuples, e.g. `[("param", 12)]`.
    #[pyo3(signature = (commands, label = None))]
    fn apply<'py>(
        &mut self,
        py: Python<'py>,
        commands: &Bound<'py, PyAny>,
        label: Option<String>,
    ) -> PyResult<Bound<'py, PyList>> {
        let cmds: Vec<Command> = if let Ok(list) = commands.cast::<PyList>() {
            list.iter()
                .map(|c| command(py, &c))
                .collect::<PyResult<_>>()?
        } else if commands.cast::<PyTuple>().is_ok() {
            return Err(PyTypeError::new_err("give several commands as a list"));
        } else {
            vec![command(py, commands)?]
        };
        let label = label.unwrap_or_else(|| match cmds.as_slice() {
            [first, ..] => first.label().to_owned(),
            [] => "Script".to_owned(),
        });
        if cmds.is_empty() {
            return Ok(PyList::empty(py));
        }
        let out = self.apply_commands(py, &label, cmds)?;
        let list = PyList::empty(py);
        for o in &out {
            for c in &o.created {
                list.append(created(py, c)?)?;
            }
        }
        Ok(list)
    }

    /// Brings the design up to date and returns the recompute report: `{"schema", "revision",
    /// "computed", "cached", "millis", "features": [{"id", "kind", "name", "health",
    /// "messages", "millis"}]}`. A failing feature is not an error unless `strict`, which
    /// raises `FeatureFailed` (its `features` attribute lists the failures).
    #[pyo3(signature = (*, strict = false))]
    fn recompute<'py>(&mut self, py: Python<'py>, strict: bool) -> PyResult<Bound<'py, PyAny>> {
        let doc = &mut self.doc;
        let rep = run(py, |c| ops::recompute(doc, c))?;
        if strict && rep.has_errors() {
            let failed: Vec<_> = rep
                .features
                .iter()
                .filter(|f| f.health == "error")
                .collect();
            let names: Vec<_> = failed.iter().map(|f| f.name.as_str()).collect();
            let err = FeatureFailed::new_err(format!(
                "{} feature(s) failed: {}",
                failed.len(),
                names.join(", ")
            ));
            err.value(py).setattr("features", report(py, &failed)?)?;
            err.value(py).setattr("hint", py.None())?;
            return Err(err);
        }
        report(py, &rep)
    }

    /// Writes bodies to a mesh file (STL, 3MF, OBJ, PLY; format from the extension unless
    /// `format` names one). `bodies`: `None` for every visible body, or names / `Body`
    /// objects. `refinement` ("low", "medium", "high") sets the tessellation of solids.
    /// Returns the export summary `{"schema", "path", "format", "bodies", "triangles",
    /// "bytes", "warnings", "millis"}`. The file is replaced atomically.
    #[pyo3(signature = (path, *, bodies = None, format = None, refinement = None))]
    fn export<'py>(
        &mut self,
        py: Python<'py>,
        path: PathBuf,
        bodies: Option<&Bound<'py, PyAny>>,
        format: Option<&str>,
        refinement: Option<&str>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let mut req = ExportRequest::new(path);
        req.bodies = body_filter(py, bodies)?;
        if let Some(f) = format {
            req.format = Some(
                Format::from_extension(f.trim_start_matches('.')).ok_or_else(|| {
                    field(
                        py,
                        "format",
                        format!("`{f}` is not a known format (stl, 3mf, obj, ply)"),
                    )
                })?,
            );
        }
        req.refinement = refinement.map(|r| self::refinement(py, r)).transpose()?;
        let doc = &mut self.doc;
        let summary = run(py, |c| ops::export(doc, &req, c))?;
        report(py, &summary)
    }

    /// Physical properties of bodies (`None`: every visible body; or names / `Body`
    /// objects): `{"schema", "bodies": [row, ...], "total": row}` with rows `{"id", "name",
    /// "kind", "volume_mm3", "area_mm2", "mass_g", "centroid", "bbox_min", "bbox_max",
    /// "watertight"}`; values that cannot be computed are `None`.
    #[pyo3(signature = (bodies = None))]
    fn properties<'py>(
        &mut self,
        py: Python<'py>,
        bodies: Option<&Bound<'py, PyAny>>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let filter = body_filter(py, bodies)?;
        let doc = &mut self.doc;
        let rep = run(py, |c| ops::properties(doc, &filter, c))?;
        report(py, &rep)
    }

    /// Accept match (naming note §7) for every reference of `feature` (a `Feature` or its id)
    /// that resolved with a warning: one undoable edit re-anchors them to the entities they
    /// resolved to, keeping their selection keys. Returns how many were re-anchored (0: no
    /// edit). Errors and ambiguous references are left alone (they need a re-pick).
    fn accept_matches(&mut self, py: Python<'_>, feature: &Bound<'_, PyAny>) -> PyResult<usize> {
        let id = super::timeline::feature_id(feature)?;
        let doc = &mut self.doc;
        run(py, move |c| ops::accept_matches(doc, id, c))
    }

    fn __repr__(&self) -> String {
        format!(
            "<amalgam.Document {:?} ({} features, revision {})>",
            self.design().meta().name,
            self.design().timeline().len(),
            self.revision().0
        )
    }
}

impl PyDocument {
    fn no_transaction(&self, what: &str) -> PyResult<()> {
        if self.doc.in_group() {
            Err(AmalgamError::new_err(format!(
                "{what} is not allowed inside a transaction"
            )))
        } else {
            Ok(())
        }
    }
}

/// `with doc.transaction(label):` — see `Document.transaction`.
#[pyclass(module = "amalgam", name = "Transaction")]
#[derive(Debug)]
pub struct PyTransaction {
    doc: Py<PyDocument>,
    label: String,
    token: Option<GroupToken>,
}

#[pymethods]
impl PyTransaction {
    fn __enter__(mut slf: PyRefMut<'_, Self>, py: Python<'_>) -> PyResult<Py<PyDocument>> {
        if slf.token.is_some() {
            return Err(AmalgamError::new_err("this transaction is already open"));
        }
        let token = slf.doc.bind(py).borrow_mut().doc.begin_group(&slf.label);
        slf.token = Some(token);
        Ok(slf.doc.clone_ref(py))
    }

    /// Closes the group; if the block raised, rolls it back. Never suppresses the exception.
    #[pyo3(signature = (exc_type = None, _exc = None, _tb = None))]
    fn __exit__(
        &mut self,
        py: Python<'_>,
        exc_type: Option<&Bound<'_, PyType>>,
        _exc: Option<&Bound<'_, PyAny>>,
        _tb: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<bool> {
        let Some(token) = self.token.take() else {
            return Ok(false);
        };
        let mut doc = self.doc.bind(py).borrow_mut();
        if exc_type.is_some_and(|t| !t.is_none()) {
            doc.doc.cancel_group(token);
        } else {
            doc.doc.end_group(token);
        }
        Ok(false)
    }

    /// The label of the undo entry.
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
}
