//! `amalgam.Params` and `amalgam.Param`.

use amg_core::{Dimension, Quantity, units::Unit};
use amg_doc::{Command, CreatedId, ParamId, ParamKind};
use pyo3::exceptions::{PyKeyError, PyTypeError};
use pyo3::prelude::*;
use pyo3::types::PyString;

use super::doc::PyDocument;
use super::errors::{AmalgamError, field, not_found};
use super::timeline::PyFeature;

/// A unit symbol (`"mm"`, `"deg"`, ...) as a [`Unit`].
pub(crate) fn unit(py: Python<'_>, symbol: &str) -> PyResult<Unit> {
    Unit::from_symbol(symbol).ok_or_else(|| {
        field(
            py,
            "unit",
            format!("`{symbol}` is not a unit; see amalgam.units()"),
        )
    })
}

/// The unit of the internal value of a dimension (`mm` for lengths), if the table has one.
fn canonical_unit(dim: Dimension) -> Option<Unit> {
    Unit::all()
        .iter()
        .copied()
        .find(|u| u.dimension() == dim && (u.to_canonical(1.0) - 1.0).abs() < 1e-12)
}

/// `"25 mm"`: the value in `unit` (or the dimension's internal unit) with its symbol.
fn format_value(q: Quantity, unit: Option<Unit>) -> String {
    if q.dim == Dimension::NONE && unit.is_none_or(|u| u.dimension() == Dimension::NONE) {
        return format!("{}", q.value);
    }
    match unit.or_else(|| canonical_unit(q.dim)) {
        Some(u) if u.dimension() == q.dim => {
            format!("{} {}", u.from_canonical(q.value), u.symbol())
        }
        _ => format!("{} {:?}", q.value, q.dim),
    }
}

/// The parameters of a document (`doc.params`): user parameters and the model parameters
/// features create for their expression fields (Fusion's `d1`, `d2`, ...).
///
/// `doc.params["w"]` is a `Param`; iteration yields every parameter in id order.
#[pyclass(module = "amalgam", name = "Params")]
#[derive(Debug)]
pub struct PyParams {
    pub(crate) doc: Py<PyDocument>,
}

impl PyParams {
    fn id(&self, py: Python<'_>, name: &str) -> PyResult<ParamId> {
        self.doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .by_name(name)
            .ok_or_else(|| not_found(py, "parameter", name))
    }

    fn param(&self, py: Python<'_>, id: ParamId) -> PyParam {
        PyParam {
            doc: self.doc.clone_ref(py),
            id,
        }
    }
}

#[pymethods]
impl PyParams {
    fn __len__(&self, py: Python<'_>) -> usize {
        self.doc.bind(py).borrow().design().params().len()
    }

    fn __contains__(&self, py: Python<'_>, name: &str) -> bool {
        self.doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .by_name(name)
            .is_some()
    }

    /// The parameter called `name`; `KeyError` if there is none.
    fn __getitem__(&self, py: Python<'_>, name: &str) -> PyResult<PyParam> {
        match self.doc.bind(py).borrow().design().params().by_name(name) {
            Some(id) => Ok(self.param(py, id)),
            None => Err(PyKeyError::new_err(name.to_owned())),
        }
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let all = self.all(py);
        Ok(pyo3::types::PyList::new(py, all)?
            .try_iter()?
            .into_any()
            .unbind())
    }

    /// Every parameter, in id order.
    fn all(&self, py: Python<'_>) -> Vec<PyParam> {
        let ids: Vec<ParamId> = self
            .doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .iter()
            .map(|(id, _)| id)
            .collect();
        ids.into_iter().map(|id| self.param(py, id)).collect()
    }

    /// The user parameters (created with `add`), in id order.
    fn user(&self, py: Python<'_>) -> Vec<PyParam> {
        let ids: Vec<ParamId> = self
            .doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .iter()
            .filter(|(_, p)| p.kind == ParamKind::User)
            .map(|(id, _)| id)
            .collect();
        ids.into_iter().map(|id| self.param(py, id)).collect()
    }

    /// The names of every parameter, in id order.
    fn names(&self, py: Python<'_>) -> Vec<String> {
        self.doc
            .bind(py)
            .borrow()
            .design()
            .params()
            .iter()
            .map(|(_, p)| p.name.clone())
            .collect()
    }

    /// The parameter called `name`, or `default`.
    #[pyo3(signature = (name, default = None))]
    fn get(&self, py: Python<'_>, name: &str, default: Option<Py<PyAny>>) -> Py<PyAny> {
        match self.doc.bind(py).borrow().design().params().by_name(name) {
            Some(id) => match Py::new(py, self.param(py, id)) {
                Ok(p) => p.into_any(),
                Err(_) => py.None(),
            },
            None => default.unwrap_or_else(|| py.None()),
        }
    }

    /// Adds a user parameter. `expr` is an expression (`"10 mm"`, `"w / 2"`, or a number,
    /// read in `unit`); `unit` (a symbol such as `"mm"`) fixes its dimension and display
    /// unit. Raises `CommandError` for a bad expression, a cycle or a name in use.
    #[pyo3(signature = (name, expr, unit = None, comment = ""))]
    fn add(
        &self,
        py: Python<'_>,
        name: String,
        expr: &Bound<'_, PyAny>,
        unit: Option<&str>,
        comment: &str,
    ) -> PyResult<PyParam> {
        let unit = unit.map(|u| self::unit(py, u)).transpose()?;
        let expr = expr_source(py, expr, unit)?;
        let out = self.doc.bind(py).borrow_mut().apply_one(
            py,
            Command::AddParam {
                name,
                expr,
                unit,
                comment: comment.to_owned(),
            },
        )?;
        match out.created.first() {
            Some(CreatedId::Param(id)) => Ok(self.param(py, *id)),
            _ => Err(AmalgamError::new_err("AddParam created no parameter")),
        }
    }

    /// Sets the expression of the parameter `name` (one undo entry).
    fn set(&self, py: Python<'_>, name: &str, expr: &Bound<'_, PyAny>) -> PyResult<()> {
        self.param(py, self.id(py, name)?).set_expression(py, expr)
    }

    /// Renames a parameter; expressions that use it are rewritten.
    fn rename(&self, py: Python<'_>, name: &str, new_name: String) -> PyResult<()> {
        self.param(py, self.id(py, name)?).set_name(py, new_name)
    }

    /// Deletes a parameter nothing references (`CommandError` otherwise).
    fn delete(&self, py: Python<'_>, name: &str) -> PyResult<()> {
        self.param(py, self.id(py, name)?).delete(py)
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        format!("<amalgam.Params {:?}>", self.names(py))
    }
}

/// An expression source from a `str` or a number. A number gets the parameter's unit (or,
/// without one, is a plain number, read in the default unit by the expression rules).
fn expr_source(py: Python<'_>, expr: &Bound<'_, PyAny>, unit: Option<Unit>) -> PyResult<String> {
    if let Ok(s) = expr.cast::<PyString>() {
        return Ok(s.to_str()?.to_owned());
    }
    if expr.cast::<pyo3::types::PyBool>().is_err()
        && let Ok(v) = expr.extract::<f64>()
    {
        if !v.is_finite() {
            return Err(field(py, "expr", format!("{v} is not a finite number")));
        }
        return Ok(match unit {
            Some(u) => format!("{v} {}", u.symbol()),
            None => format!("{v}"),
        });
    }
    Err(PyTypeError::new_err(format!(
        "an expression is a str or a number, not {}",
        expr.get_type().name()?
    )))
}

/// One parameter. Reads are live (they see later edits); writes are commands (one undo
/// entry each, or part of an open transaction).
#[pyclass(module = "amalgam", name = "Param", frozen, eq, hash)]
#[derive(Debug)]
pub struct PyParam {
    doc: Py<PyDocument>,
    pub(crate) id: ParamId,
}

impl PartialEq for PyParam {
    fn eq(&self, other: &PyParam) -> bool {
        self.doc.is(&other.doc) && self.id == other.id
    }
}

impl std::hash::Hash for PyParam {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.doc.as_ptr().hash(state);
        self.id.hash(state);
    }
}

impl PyParam {
    /// True if the parameter belongs to `doc`.
    pub(crate) fn doc_is(&self, doc: &Py<PyDocument>) -> bool {
        self.doc.is(doc)
    }

    pub(crate) fn new(doc: Py<PyDocument>, id: ParamId) -> PyParam {
        PyParam { doc, id }
    }

    /// Runs `f` on the parameter and its value; `NotFoundError` if it was deleted.
    fn with<T>(
        &self,
        py: Python<'_>,
        f: impl FnOnce(&amg_doc::Param, Option<Quantity>) -> T,
    ) -> PyResult<T> {
        let doc = self.doc.bind(py).borrow();
        let table = doc.design().params();
        match table.get(self.id) {
            Some(p) => Ok(f(p, table.value(self.id))),
            None => Err(not_found(py, "parameter", format!("#{}", self.id.0))),
        }
    }

    fn quantity(&self, py: Python<'_>) -> PyResult<Quantity> {
        self.with(py, |_, q| q)?
            .ok_or_else(|| AmalgamError::new_err("the parameter has no value"))
    }

    fn apply(&self, py: Python<'_>, cmd: Command) -> PyResult<()> {
        self.doc.bind(py).borrow_mut().apply_one(py, cmd)?;
        Ok(())
    }
}

#[pymethods]
impl PyParam {
    /// The parameter id (stable for the document's life, also across save/open).
    #[getter]
    fn id(&self) -> u64 {
        self.id.0
    }

    /// The name. Setting it renames the parameter and rewrites the expressions that use it.
    #[getter]
    fn name(&self, py: Python<'_>) -> PyResult<String> {
        self.with(py, |p, _| p.name.clone())
    }

    #[setter]
    fn set_name(&self, py: Python<'_>, name: String) -> PyResult<()> {
        self.apply(py, Command::RenameParam { id: self.id, name })
    }

    /// The expression source (`"10 mm"`, `"w / 2"`). Setting it (a str, or a number in the
    /// parameter's unit) re-evaluates the parameter and its dependents; a bad expression
    /// raises `CommandError` and changes nothing.
    #[getter]
    fn expression(&self, py: Python<'_>) -> PyResult<String> {
        self.with(py, |p, _| p.expr.0.clone())
    }

    #[setter]
    fn set_expression(&self, py: Python<'_>, expr: &Bound<'_, PyAny>) -> PyResult<()> {
        let unit = self.with(py, |p, _| p.unit)?;
        let expr = expr_source(py, expr, unit)?;
        self.apply(py, Command::SetParamExpr { id: self.id, expr })
    }

    /// The value in internal units (mm, mm², mm³, rad, g, s, or a plain number).
    #[getter]
    fn value(&self, py: Python<'_>) -> PyResult<f64> {
        Ok(self.quantity(py)?.value)
    }

    /// The value converted to `unit` (a symbol such as `"in"`); `FieldError` if the
    /// dimensions differ.
    fn value_in(&self, py: Python<'_>, unit: &str) -> PyResult<f64> {
        let u = self::unit(py, unit)?;
        self.quantity(py)?
            .in_unit(u)
            .map_err(|e| field(py, "unit", e.to_string()))
    }

    /// The display unit symbol, or `None` (any dimension, shown in internal units).
    #[getter]
    fn unit(&self, py: Python<'_>) -> PyResult<Option<&'static str>> {
        self.with(py, |p, _| p.unit.map(Unit::symbol))
    }

    /// The value with its unit, e.g. `"25 mm"`.
    #[getter]
    fn text(&self, py: Python<'_>) -> PyResult<String> {
        let unit = self.with(py, |p, _| p.unit)?;
        Ok(format_value(self.quantity(py)?, unit))
    }

    /// Free text. Setting it is a command.
    #[getter]
    fn comment(&self, py: Python<'_>) -> PyResult<String> {
        self.with(py, |p, _| p.comment.clone())
    }

    #[setter]
    fn set_comment(&self, py: Python<'_>, comment: String) -> PyResult<()> {
        self.apply(
            py,
            Command::SetParamMeta {
                id: self.id,
                comment: Some(comment),
                favorite: None,
            },
        )
    }

    /// Starred in the Parameters dialog. Setting it is a command.
    #[getter]
    fn favorite(&self, py: Python<'_>) -> PyResult<bool> {
        self.with(py, |p, _| p.favorite)
    }

    #[setter]
    fn set_favorite(&self, py: Python<'_>, favorite: bool) -> PyResult<()> {
        self.apply(
            py,
            Command::SetParamMeta {
                id: self.id,
                comment: None,
                favorite: Some(favorite),
            },
        )
    }

    /// `"user"` or `"model"` (created for a feature's expression field).
    #[getter]
    fn kind(&self, py: Python<'_>) -> PyResult<&'static str> {
        self.with(py, |p, _| match p.kind {
            ParamKind::User => "user",
            ParamKind::Model { .. } => "model",
        })
    }

    /// The feature a model parameter belongs to, or `None`.
    #[getter]
    fn owner(&self, py: Python<'_>) -> PyResult<Option<PyFeature>> {
        let owner = self.with(py, |p, _| match p.kind {
            ParamKind::User => None,
            ParamKind::Model { owner } => Some(owner),
        })?;
        Ok(owner.map(|f| PyFeature::new(self.doc.clone_ref(py), f)))
    }

    /// Deletes the parameter (`CommandError` while something references it).
    fn delete(&self, py: Python<'_>) -> PyResult<()> {
        self.apply(py, Command::DeleteParam { id: self.id })
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        let text = self.text(py).unwrap_or_else(|_| "?".to_owned());
        match self.with(py, |p, _| (p.name.clone(), p.expr.0.clone())) {
            Ok((name, expr)) => format!("<amalgam.Param {name} = {expr} ({text})>"),
            Err(_) => format!("<amalgam.Param #{} (deleted)>", self.id.0),
        }
    }
}
