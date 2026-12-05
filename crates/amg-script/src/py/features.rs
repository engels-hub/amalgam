//! `doc.features`, its generated namespaces and `Feature.edit` / `values` (S18 SCR-02).
//!
//! Thin conversions over [`crate::features`]: keyword arguments become [`ArgValue`]s (entity
//! handles are resolved to references in one selector call), the core builds the same
//! commands the feature's dialog commits, and they are applied as one undo entry. Nothing
//! here knows a feature kind: every kind with a dialog registration is reachable as
//! `doc.features.add("solid.extrude", ...)` and `doc.features.solid.extrude(...)`; every
//! registered kind is reachable through `add_raw(kind, data)`.

use amg_doc::naming::OriginItem;
use amg_doc::{CommandOutcome, ConstructionId, CreatedId, EntityRef, FeatureId};
use amg_features::dialog::{self, ChoiceStyle, DialogRegistration, FieldKind, FieldValue};
use pyo3::exceptions::PyAttributeError;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyFloat, PyInt, PyList, PyString, PyTuple};

use super::bodies::PyBody;
use super::convert::{to_json, to_py};
use super::doc::PyDocument;
use super::errors::{AmalgamError, ScriptResultExt, field, not_found};
use super::params::PyParam;
use super::select::{PyEntity, PySelection};
use super::sketch::PySketch;
use super::timeline::PyFeature;
use crate::features::{self as ft, AddOptions, ArgValue};
use crate::select::Handle;

/// One element of a selection argument before handles are resolved.
enum Item {
    Handle(Handle),
    Ref(EntityRef),
}

/// One argument before handles are resolved.
enum Arg {
    Plain(ArgValue),
    Items(Vec<Item>),
}

/// The registration of a dialog kind, or `NotFoundError` (unknown kind) / `FieldError`
/// (`kind`: registered but without a dialog).
fn registration(py: Python<'_>, kind: &str) -> PyResult<&'static DialogRegistration> {
    if let Some(reg) = dialog::registration(kind) {
        return Ok(reg);
    }
    if amg_doc::registry().get(kind).is_some() {
        Err(field(
            py,
            "kind",
            format!("{kind} has no dialog; use add_raw(\"{kind}\", data) / Feature.edit_raw(data)"),
        ))
    } else {
        Err(not_found(py, "feature kind", kind))
    }
}

/// The dialog kinds, sorted.
fn dialog_kinds() -> Vec<&'static str> {
    let mut kinds: Vec<&'static str> = dialog::registrations().map(|r| r.kind).collect();
    kinds.sort_unstable();
    kinds
}

/// An origin entity by name (`"xy"`, `"x"`, `"origin"`, ...), for selection fields.
fn origin_ref(name: &str) -> Option<EntityRef> {
    let n = name.trim().to_ascii_lowercase();
    let n = n.trim_end_matches(" plane").trim_end_matches(" axis");
    Some(EntityRef::Origin(match n {
        "xy" => OriginItem::XYPlane,
        "yz" => OriginItem::YZPlane,
        "xz" | "zx" => OriginItem::XZPlane,
        "x" => OriginItem::XAxis,
        "y" => OriginItem::YAxis,
        "z" => OriginItem::ZAxis,
        "origin" | "point" => OriginItem::Point,
        _ => return None,
    }))
}

fn type_name(o: &Bound<'_, PyAny>) -> String {
    o.get_type()
        .name()
        .map_or_else(|_| "object".to_owned(), |n| n.to_string())
}

fn other_doc(py: Python<'_>, key: &str) -> PyErr {
    field(py, key, "the value belongs to another document")
}

/// The references of a reference-like object: an entity, a selection, a body, a profile or
/// sketch entity (anything with `to_ref()`), a sketch (its profiles), a construction feature,
/// a sketch feature or an `EntityRef` dict. `None` if `o` is none of these.
fn items(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    key: &str,
    o: &Bound<'_, PyAny>,
) -> PyResult<Option<Vec<Item>>> {
    if let Ok(e) = o.cast::<PyEntity>() {
        let e = e.get();
        if !e.doc.is(doc) {
            return Err(other_doc(py, key));
        }
        return Ok(Some(vec![Item::Handle(e.h)]));
    }
    if let Ok(s) = o.cast::<PySelection>() {
        let s = s.get();
        if !s.doc.is(doc) {
            return Err(other_doc(py, key));
        }
        return Ok(Some(s.sel.iter().map(|h| Item::Handle(*h)).collect()));
    }
    if let Ok(b) = o.cast::<PyBody>() {
        let b = b.get();
        if !b.doc.is(doc) {
            return Err(other_doc(py, key));
        }
        return Ok(Some(vec![Item::Ref(EntityRef::Body(b.id))]));
    }
    if let Ok(s) = o.cast::<PySketch>() {
        if !s.get().doc.is(doc) {
            return Err(other_doc(py, key));
        }
        return profiles(py, key, o).map(Some);
    }
    if let Ok(f) = o.cast::<PyFeature>() {
        let f = f.get();
        if !f.doc.is(doc) {
            return Err(other_doc(py, key));
        }
        let kind = {
            let d = doc.bind(py).borrow();
            let node = d.design().timeline().node(f.id);
            node.map(|(_, n)| n.feature.kind().to_owned())
        };
        let Some(kind) = kind else {
            return Err(not_found(py, "feature", format!("#{}", f.id.0)));
        };
        if kind.starts_with("construct.") {
            return Ok(Some(vec![Item::Ref(EntityRef::Construction(
                ConstructionId(f.id),
            ))]));
        }
        if kind == "sketch.sketch" {
            let s = Bound::new(py, PySketch::new(doc.clone_ref(py), f.id))?;
            return profiles(py, key, s.as_any()).map(Some);
        }
        return Err(field(
            py,
            key,
            format!(
                "a {kind} feature is not a reference; give its bodies, faces or edges (a \
                 construction or sketch feature stands for its geometry / profiles)"
            ),
        ));
    }
    if o.cast::<PyDict>().is_ok() {
        return entity_ref(py, key, o).map(|r| Some(vec![Item::Ref(r)]));
    }
    if o.hasattr("to_ref")? {
        let r = o.call_method0("to_ref")?;
        return entity_ref(py, key, &r).map(|r| Some(vec![Item::Ref(r)]));
    }
    Ok(None)
}

fn entity_ref(py: Python<'_>, key: &str, o: &Bound<'_, PyAny>) -> PyResult<EntityRef> {
    serde_json::from_value(to_json(o)?)
        .map_err(|e| field(py, key, format!("not an entity reference: {e}")))
}

/// The profile references of a `Sketch`.
fn profiles(py: Python<'_>, key: &str, sketch: &Bound<'_, PyAny>) -> PyResult<Vec<Item>> {
    let mut out = Vec::new();
    for p in sketch.getattr("profiles")?.try_iter()? {
        let r = p?.call_method0("to_ref")?;
        out.push(Item::Ref(entity_ref(py, key, &r)?));
    }
    Ok(out)
}

/// One keyword argument (`spec`: the field it names, if any).
fn arg(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    key: &str,
    spec: Option<&FieldKind>,
    o: &Bound<'_, PyAny>,
) -> PyResult<Arg> {
    let selection = matches!(spec, Some(FieldKind::Selection { .. }));
    if o.is_none() {
        return Ok(Arg::Plain(ArgValue::None));
    }
    if let Ok(b) = o.cast::<PyBool>() {
        return Ok(Arg::Plain(ArgValue::Bool(b.is_true())));
    }
    if let Ok(i) = o.cast::<PyInt>() {
        let v: i64 = i
            .extract()
            .map_err(|_| field(py, key, "the int is out of the 64-bit range"))?;
        return Ok(Arg::Plain(ArgValue::Int(v)));
    }
    if let Ok(f) = o.cast::<PyFloat>() {
        return Ok(Arg::Plain(ArgValue::Float(f.value())));
    }
    if let Ok(s) = o.cast::<PyString>() {
        let s = s.to_str()?;
        if selection && let Some(r) = origin_ref(s) {
            return Ok(Arg::Items(vec![Item::Ref(r)]));
        }
        return Ok(Arg::Plain(ArgValue::Str(s.to_owned())));
    }
    if let Ok(p) = o.cast::<PyParam>() {
        return Ok(Arg::Plain(ArgValue::Param(p.get().id)));
    }
    if o.cast::<PyList>().is_ok() || o.cast::<PyTuple>().is_ok() {
        let mut all = Vec::new();
        for x in o.try_iter()? {
            let x = x?;
            if let Some(r) = x
                .cast::<PyString>()
                .ok()
                .and_then(|s| s.to_str().ok().and_then(origin_ref))
            {
                all.push(Item::Ref(r));
                continue;
            }
            match items(py, doc, key, &x)? {
                Some(i) => all.extend(i),
                None => {
                    return Err(field(
                        py,
                        key,
                        format!(
                            "a list holds entities, bodies, profiles or references, not {}",
                            type_name(&x)
                        ),
                    ));
                }
            }
        }
        return Ok(Arg::Items(all));
    }
    match items(py, doc, key, o)? {
        Some(i) => Ok(Arg::Items(i)),
        None => Err(field(
            py,
            key,
            format!("cannot use a {} as a field value", type_name(o)),
        )),
    }
}

/// Converts keyword arguments for `reg`; entity handles are turned into references at the
/// current revision (`StaleEntityError` for handles of an older one).
fn convert_args(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    reg: &DialogRegistration,
    kwargs: Option<&Bound<'_, PyDict>>,
) -> PyResult<Vec<(String, ArgValue)>> {
    let schema = (reg.schema)();
    let mut pending = Vec::new();
    if let Some(kw) = kwargs {
        for (k, v) in kw.iter() {
            let key: String = k.extract()?;
            let spec = ft::field_spec(schema, &key).map(|s| &s.kind);
            let a = arg(py, doc, &key, spec, &v)?;
            pending.push((key, a));
        }
    }
    let handles: Vec<Handle> = pending
        .iter()
        .flat_map(|(_, a)| match a {
            Arg::Items(i) => i
                .iter()
                .filter_map(|x| match x {
                    Item::Handle(h) => Some(*h),
                    Item::Ref(_) => None,
                })
                .collect(),
            Arg::Plain(_) => Vec::new(),
        })
        .collect();
    let mut resolved = if handles.is_empty() {
        Vec::new()
    } else {
        let mut held: Vec<_> = handles.iter().map(|h| h.revision).collect();
        held.dedup();
        doc.bind(py).borrow_mut().select(py, &held, move |v| {
            handles
                .iter()
                .map(|h| crate::select::to_entity_ref(v, h))
                .collect::<Result<Vec<_>, _>>()
        })?
    }
    .into_iter();
    Ok(pending
        .into_iter()
        .map(|(k, a)| {
            let v = match a {
                Arg::Plain(v) => v,
                Arg::Items(i) => ArgValue::Refs(
                    i.into_iter()
                        .filter_map(|x| match x {
                            Item::Handle(_) => resolved.next(),
                            Item::Ref(r) => Some(r),
                        })
                        .collect(),
                ),
            };
            (k, v)
        })
        .collect())
}

/// The last feature the outcomes created.
fn created_feature(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    out: &[CommandOutcome],
) -> PyResult<PyFeature> {
    out.iter()
        .flat_map(|o| &o.created)
        .filter_map(|c| match c {
            CreatedId::Feature(f) => Some(*f),
            _ => None,
        })
        .next_back()
        .map(|id| PyFeature::new(doc.clone_ref(py), id))
        .ok_or_else(|| AmalgamError::new_err("the feature was not created"))
}

fn add(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    kind: &str,
    name: Option<String>,
    at: Option<usize>,
    fields: Option<&Bound<'_, PyDict>>,
) -> PyResult<PyFeature> {
    let reg = registration(py, kind)?;
    let args = convert_args(py, doc, reg, fields)?;
    // The defaults read the evaluated state (as the dialog does when it opens).
    let eval = doc.bind(py).borrow_mut().evaluated(py)?;
    let mut d = doc.bind(py).borrow_mut();
    let opts = AddOptions {
        name,
        at,
        ..AddOptions::new(d.design().root())
    };
    let cmds = ft::add_command(reg, d.design(), &eval, &args, None, &opts).py_err(py)?;
    let out = d.apply_commands(py, &(reg.schema)().title, cmds)?;
    drop(d);
    created_feature(py, doc, &out)
}

fn add_raw(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    kind: &str,
    data: &Bound<'_, PyAny>,
    name: Option<String>,
    at: Option<usize>,
) -> PyResult<PyFeature> {
    let data = to_json(data)?;
    let mut d = doc.bind(py).borrow_mut();
    let opts = AddOptions {
        name,
        at,
        ..AddOptions::new(d.design().root())
    };
    let cmd = ft::raw_command(kind, data, &opts).py_err(py)?;
    let out = d.apply_one(py, cmd)?;
    drop(d);
    created_feature(py, doc, &[out])
}

/// The kind of feature `id`, or `NotFoundError`.
fn kind_of(py: Python<'_>, doc: &Py<PyDocument>, id: FeatureId) -> PyResult<String> {
    let d = doc.bind(py).borrow();
    d.design()
        .timeline()
        .node(id)
        .map(|(_, n)| n.feature.kind().to_owned())
        .ok_or_else(|| not_found(py, "feature", format!("#{}", id.0)))
}

/// `Feature.edit(**fields)`.
pub(crate) fn edit(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    id: FeatureId,
    fields: Option<&Bound<'_, PyDict>>,
) -> PyResult<()> {
    let reg = registration(py, &kind_of(py, doc, id)?)?;
    let args = convert_args(py, doc, reg, fields)?;
    let mut d = doc.bind(py).borrow_mut();
    let cmds = ft::edit_command(reg, d.design(), id, &args, None).py_err(py)?;
    if !cmds.is_empty() {
        let label = format!("Edit {}", (reg.schema)().title);
        d.apply_commands(py, &label, cmds)?;
    }
    Ok(())
}

/// `Feature.edit_raw(data)`.
pub(crate) fn edit_raw(
    py: Python<'_>,
    doc: &Py<PyDocument>,
    id: FeatureId,
    data: &Bound<'_, PyAny>,
) -> PyResult<()> {
    let kind = kind_of(py, doc, id)?;
    let feature = ft::raw_feature(&kind, to_json(data)?).py_err(py)?;
    let mut d = doc.bind(py).borrow_mut();
    let unchanged = d
        .design()
        .timeline()
        .node(id)
        .is_some_and(|(_, n)| n.feature == feature);
    if !unchanged {
        d.apply_one(py, amg_doc::Command::EditFeature { id, feature })?;
    }
    Ok(())
}

fn value_to_py<'py>(py: Python<'py>, v: &FieldValue) -> PyResult<Bound<'py, PyAny>> {
    Ok(match v {
        FieldValue::Selection(refs) => {
            let l = PyList::empty(py);
            for r in refs {
                let j =
                    serde_json::to_value(r).map_err(|e| AmalgamError::new_err(e.to_string()))?;
                l.append(to_py(py, &j)?)?;
            }
            l.into_any()
        }
        FieldValue::Expr { src, .. } => PyString::new(py, src).into_any(),
        FieldValue::Choice(c) => PyString::new(py, c).into_any(),
        FieldValue::Bool(b) | FieldValue::Flip(b) => PyBool::new(py, *b).to_owned().into_any(),
        FieldValue::Int(i) => i.into_pyobject(py)?.into_any(),
        FieldValue::Text(t) => PyString::new(py, t).into_any(),
    })
}

/// `Feature.values`: the dialog's field values by Python name.
pub(crate) fn values<'py>(
    py: Python<'py>,
    doc: &Py<PyDocument>,
    id: FeatureId,
) -> PyResult<Bound<'py, PyDict>> {
    let reg = registration(py, &kind_of(py, doc, id)?)?;
    let d = doc.bind(py).borrow();
    let Some((_, node)) = d.design().timeline().node(id) else {
        return Err(not_found(py, "feature", format!("#{}", id.0)));
    };
    let values = (reg.read)(node.feature.get(), d.design())
        .ok_or_else(|| field(py, "kind", format!("feature #{} cannot be read", id.0)))?;
    let out = PyDict::new(py);
    for f in &(reg.schema)().fields {
        if let Some(v) = values.0.get(&f.key) {
            out.set_item(ft::py_name(f.key), value_to_py(py, v)?)?;
        }
    }
    Ok(out)
}

/// `schema(kind)`: one dict per field.
fn schema<'py>(py: Python<'py>, kind: &str) -> PyResult<Bound<'py, PyList>> {
    let reg = registration(py, kind)?;
    let out = PyList::empty(py);
    for f in &(reg.schema)().fields {
        let d = PyDict::new(py);
        d.set_item("name", ft::py_name(f.key))?;
        d.set_item("key", f.key.0)?;
        d.set_item("label", &f.label)?;
        d.set_item("group", f.group.as_deref())?;
        d.set_item("tooltip", f.tooltip.as_deref())?;
        match &f.kind {
            FieldKind::Selection { filter, min, max } => {
                d.set_item("type", "selection")?;
                d.set_item("accepts", ft::filter_names(*filter))?;
                d.set_item("min", min)?;
                d.set_item("max", max)?;
            }
            FieldKind::Expr { dim, default } => {
                d.set_item("type", "expression")?;
                d.set_item("unit", ft::canonical_unit(f.key.0, *dim).ok())?;
                d.set_item("default", default)?;
            }
            FieldKind::Choice { options, style } => {
                d.set_item("type", "choice")?;
                d.set_item("options", options.iter().map(|o| o.id).collect::<Vec<_>>())?;
                d.set_item(
                    "labels",
                    options.iter().map(|o| o.label.as_str()).collect::<Vec<_>>(),
                )?;
                d.set_item(
                    "style",
                    match style {
                        ChoiceStyle::Dropdown => "dropdown",
                        ChoiceStyle::IconRow => "icons",
                    },
                )?;
            }
            FieldKind::Bool => d.set_item("type", "bool")?,
            FieldKind::Int { min, max } => {
                d.set_item("type", "int")?;
                d.set_item("min", min)?;
                d.set_item("max", max)?;
            }
            FieldKind::Text => d.set_item("type", "text")?,
            FieldKind::FlipDirection => d.set_item("type", "flip")?,
        }
        out.append(d)?;
    }
    Ok(out)
}

/// `doc.features` and its namespaces (`doc.features.solid`, ...).
///
/// ```python
/// f = doc.features.add("solid.extrude", profiles=sketch, distance=30)
/// f = doc.features.solid.extrude(profiles=sketch, distance="w / 2", operation="join")
/// f.edit(distance="45 mm")
/// doc.features.add_raw("mesh.repair", data)   # any registered kind, serde data
/// ```
///
/// Keyword arguments are the fields of the feature's dialog (`schema(kind)`), named by their
/// keys (a key that is a Python keyword gets a trailing `_`: `class_`, `from_`, `with_`);
/// omitted fields keep the dialog's defaults. Numbers in expression fields are internal units
/// (mm, rad); strings are expressions. Selection fields take entities, selections, bodies,
/// profiles, sketches (their profiles), construction features, origin names (`"xy"`, `"z"`,
/// `"origin"`), reference dicts or lists of these. Bad values raise `FieldError` naming the
/// field and the valid values. Each call is one undo entry and returns the new `Feature`.
#[pyclass(module = "amalgam", name = "Features", frozen)]
#[derive(Debug)]
pub struct PyFeatures {
    doc: Py<PyDocument>,
    prefix: Vec<String>,
}

impl PyFeatures {
    pub(crate) fn new(doc: Py<PyDocument>) -> PyFeatures {
        PyFeatures {
            doc,
            prefix: Vec::new(),
        }
    }

    /// The dialog kinds under this namespace, with their attribute paths.
    fn below(&self) -> Vec<(Vec<String>, &'static str)> {
        dialog_kinds()
            .into_iter()
            .map(|k| (ft::attr_path(k), k))
            .filter(|(p, _)| p.starts_with(&self.prefix))
            .collect()
    }
}

#[pymethods]
impl PyFeatures {
    /// Adds a `kind` feature with the dialog's defaults overlaid by `fields`, at the marker
    /// (or timeline index `at`) of the root component, called `name` (default: the usual
    /// name). One undo entry. Returns the new `Feature`.
    #[pyo3(signature = (kind, *, name = None, at = None, **fields))]
    fn add(
        &self,
        py: Python<'_>,
        kind: &str,
        name: Option<String>,
        at: Option<usize>,
        fields: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<PyFeature> {
        add(py, &self.doc, kind, name, at, fields)
    }

    /// Adds a feature of any registered kind from its serde data (the `"data"` part of
    /// `Feature.data`): for kinds without a dialog. One undo entry. Returns the new `Feature`.
    #[pyo3(signature = (kind, data, *, name = None, at = None))]
    fn add_raw(
        &self,
        py: Python<'_>,
        kind: &str,
        data: &Bound<'_, PyAny>,
        name: Option<String>,
        at: Option<usize>,
    ) -> PyResult<PyFeature> {
        add_raw(py, &self.doc, kind, data, name, at)
    }

    /// The kinds `add` takes (those with a dialog) under this namespace, sorted.
    fn kinds(&self) -> Vec<&'static str> {
        self.below().into_iter().map(|(_, k)| k).collect()
    }

    /// The fields of `kind`'s dialog: `[{"name", "key", "label", "group", "tooltip", "type",
    /// ...}]`; `type` is `"selection"` (`accepts`, `min`, `max`), `"expression"` (`unit` of
    /// plain numbers, `default`), `"choice"` (`options`, `labels`, `style`), `"bool"`,
    /// `"int"` (`min`, `max`), `"text"` or `"flip"`.
    fn schema<'py>(&self, py: Python<'py>, kind: &str) -> PyResult<Bound<'py, PyList>> {
        schema(py, kind)
    }

    /// A namespace (`doc.features.solid`) or a creator (`doc.features.solid.extrude`).
    fn __getattr__(&self, py: Python<'_>, name: &str) -> PyResult<Py<PyAny>> {
        let mut path = self.prefix.clone();
        path.push(name.to_owned());
        let below: Vec<_> = self
            .below()
            .into_iter()
            .filter(|(p, _)| p.starts_with(&path))
            .collect();
        if let [(p, kind)] = below.as_slice()
            && *p == path
        {
            return Ok(Py::new(
                py,
                PyCreator {
                    doc: self.doc.clone_ref(py),
                    kind,
                },
            )?
            .into_any());
        }
        if below.is_empty() {
            return Err(PyAttributeError::new_err(format!(
                "no feature kind or namespace `{}`; valid: {}",
                path.join("."),
                self.__dir__().join(", ")
            )));
        }
        Ok(Py::new(
            py,
            PyFeatures {
                doc: self.doc.clone_ref(py),
                prefix: path,
            },
        )?
        .into_any())
    }

    fn __dir__(&self) -> Vec<String> {
        let n = self.prefix.len();
        let mut names: Vec<String> = self
            .below()
            .into_iter()
            .filter_map(|(p, _)| p.get(n).cloned())
            .collect();
        names.sort_unstable();
        names.dedup();
        if n == 0 {
            names.extend(ft::NAMESPACE_ATTRS.iter().map(|s| (*s).to_owned()));
        }
        names
    }

    fn __repr__(&self) -> String {
        if self.prefix.is_empty() {
            format!("<amalgam.Features ({} kinds)>", self.below().len())
        } else {
            format!(
                "<amalgam.Features {} ({} kinds)>",
                self.prefix.join("."),
                self.below().len()
            )
        }
    }
}

/// A generated creator, `doc.features.<namespace>.<name>(**fields)`: the same as
/// `doc.features.add(kind, **fields)`.
#[pyclass(module = "amalgam", name = "FeatureCreator", frozen)]
#[derive(Debug)]
pub struct PyCreator {
    doc: Py<PyDocument>,
    kind: &'static str,
}

#[pymethods]
impl PyCreator {
    #[pyo3(signature = (*, name = None, at = None, **fields))]
    fn __call__(
        &self,
        py: Python<'_>,
        name: Option<String>,
        at: Option<usize>,
        fields: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<PyFeature> {
        add(py, &self.doc, self.kind, name, at, fields)
    }

    /// The feature kind, e.g. `"solid.extrude"`.
    #[getter]
    fn kind(&self) -> &'static str {
        self.kind
    }

    /// The fields of the kind's dialog (see `Features.schema`).
    fn schema<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        schema(py, self.kind)
    }

    fn __repr__(&self) -> String {
        let names: Vec<String> = dialog::registration(self.kind)
            .map(|r| {
                (r.schema)()
                    .fields
                    .iter()
                    .map(|f| ft::py_name(f.key))
                    .collect()
            })
            .unwrap_or_default();
        format!(
            "<amalgam.FeatureCreator {}({})>",
            self.kind,
            names.join(", ")
        )
    }
}
