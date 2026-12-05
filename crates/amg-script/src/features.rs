//! Generated feature API core (S18 SCR-02, note §7). Python-free.
//!
//! Every kind with an [`amg_features::dialog`] registration is scriptable with keyword
//! arguments named after its [`FieldKey`]s ([`py_name`]: a keyword key gets a trailing `_`),
//! without per-feature glue:
//!
//! - [`to_field_values`] overlays script arguments ([`ArgValue`]) on a dialog's field values,
//!   converting and checking each per its [`FieldKind`] (unknown keys, wrong types, unknown
//!   choice ids, out-of-range ints and wrong entity kinds are [`ScriptError::Field`] errors
//!   naming the key and the valid values).
//! - [`add_command`]: the dialog's `defaults` (no preselection) + the arguments → `build` →
//!   the commands the dialog's OK would commit (`AddFeature`, or `NewComponent` + `AddFeature`
//!   for the "New component" operation).
//! - [`edit_command`]: `read` → overlay → `build(values, Some(old))` → the dialog's edit commit:
//!   an `EditFeature` if the feature changed and a `SetParamExpr` for every expression field
//!   bound to a model parameter whose text changed (so a timeline dimension `d3` stays `d3`).
//!   No arguments, no commands.
//! - [`raw_feature`]: any registered kind from its serde data (kinds without a dialog).
//! - [`attr_path`]: the Python attribute path of a kind (`"solid.extrude"` →
//!   `doc.features.solid.extrude`).
//!
//! Numbers given for expression fields are written as literals in the internal unit of the
//! field's dimension (`30` → `"30 mm"`, `0.5` on an angle → `"0.5 rad"`), so the document's
//! default unit never changes their meaning (S18 Design 8–9).

use amg_core::units::Unit;
use amg_doc::{
    Command, ComponentId, Design, Dim, EntityRef, Evaluated, FeatureBox, FeatureId, ParamId,
    TopoKind,
};
use amg_features::dialog::{
    self, CommitError, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors,
    FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
};

use crate::ScriptError;
use crate::select::{self, Handle, SelectView};

/// A script argument before conversion (built by the Python layer; unit-tested without
/// Python).
#[derive(Clone, Debug, PartialEq)]
pub enum ArgValue {
    /// Python `None`: an empty selection (other field kinds refuse it).
    None,
    /// A string: an expression, a choice id or text.
    Str(String),
    /// A float (internal units for expression fields).
    Float(f64),
    /// An integer (internal units for expression fields).
    Int(i64),
    /// A boolean (check box or flip toggle).
    Bool(bool),
    /// Entity handles of one document revision (turned into references through
    /// [`select::to_entity_ref`]; needs a [`SelectView`]).
    Handles(Vec<Handle>),
    /// Persistent references (profiles, bodies, sketch entities, origin entities, ...).
    Refs(Vec<EntityRef>),
    /// A parameter: the expression is its name, so the field follows the parameter.
    Param(ParamId),
}

impl ArgValue {
    /// The Python type the value came from, for error messages.
    pub fn type_name(&self) -> &'static str {
        match self {
            ArgValue::None => "None",
            ArgValue::Str(_) => "str",
            ArgValue::Float(_) => "float",
            ArgValue::Int(_) => "int",
            ArgValue::Bool(_) => "bool",
            ArgValue::Handles(_) => "entities",
            ArgValue::Refs(_) => "references",
            ArgValue::Param(_) => "Param",
        }
    }

    /// True if the value holds entity handles (the caller must provide a [`SelectView`]).
    pub fn has_handles(&self) -> bool {
        matches!(self, ArgValue::Handles(h) if !h.is_empty())
    }
}

/// Where and how [`add_command`] adds the feature.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddOptions {
    /// The component the feature is added to (the active component of the dialog).
    pub context: ComponentId,
    /// The feature's display name (`None`: the default).
    pub name: Option<String>,
    /// Timeline index (`None`: at the marker, as the dialog adds).
    pub at: Option<usize>,
}

impl AddOptions {
    /// At the marker of `context`, default name.
    pub fn new(context: ComponentId) -> AddOptions {
        AddOptions {
            context,
            name: None,
            at: None,
        }
    }
}

/// Python's hard keywords (`keyword.kwlist`, CPython 3.12–3.14): never valid argument names.
pub const PYTHON_KEYWORDS: &[&str] = &[
    "False", "None", "True", "and", "as", "assert", "async", "await", "break", "class", "continue",
    "def", "del", "elif", "else", "except", "finally", "for", "from", "global", "if", "import",
    "in", "is", "lambda", "nonlocal", "not", "or", "pass", "raise", "return", "try", "while",
    "with", "yield",
];

/// Keyword-only parameters of `doc.features.add` and the generated creators; no field's
/// Python name may use them.
pub const RESERVED_ARGS: &[&str] = &["name", "at"];

/// Methods of `doc.features` and its namespaces; no first segment of an [`attr_path`] may use
/// them.
pub const NAMESPACE_ATTRS: &[&str] = &["add", "add_raw", "kinds", "schema"];

/// True if `s` is an ASCII Python identifier that is not a keyword (every field's
/// [`py_name`] is one; S04 request: snake_case keys).
pub fn is_python_name(s: &str) -> bool {
    let mut chars = s.chars();
    chars
        .next()
        .is_some_and(|c| c == '_' || c.is_ascii_alphabetic())
        && chars.all(|c| c == '_' || c.is_ascii_alphanumeric())
        && !PYTHON_KEYWORDS.contains(&s)
}

/// The Python name of a field: its `FieldKey`, or with PEP 8's trailing underscore when the
/// key is a Python keyword (`"class"` → `"class_"`, `"from"` → `"from_"`; coordinator decision
/// 2026-12-05, S18 Done-when 3). Keyword arguments, `schema()`, `values` and `FieldError`
/// messages use this name.
pub fn py_name(key: FieldKey) -> String {
    if PYTHON_KEYWORDS.contains(&key.0) {
        format!("{}_", key.0)
    } else {
        key.0.to_owned()
    }
}

/// The field of `schema` whose [`py_name`] is `name`.
pub fn field_spec<'s>(schema: &'s DialogSchema, name: &str) -> Option<&'s FieldSpec> {
    schema.fields.iter().find(|f| py_name(f.key) == name)
}

/// Python attribute path of a kind: `"solid.extrude"` → `["solid", "extrude"]`; `-` becomes
/// `_`, and a segment that would be a keyword or start with a digit gets a trailing / leading
/// `_` (`"mesh.import"` → `["mesh", "import_"]`, `"x.3d"` → `["x", "_3d"]`).
pub fn attr_path(kind: &str) -> Vec<String> {
    kind.split('.')
        .map(|seg| {
            let mut s = seg.replace('-', "_");
            if s.starts_with(|c: char| c.is_ascii_digit()) {
                s.insert(0, '_');
            }
            if PYTHON_KEYWORDS.contains(&s.as_str()) {
                s.push('_');
            }
            s
        })
        .collect()
}

/// The field values the dialog of `reg` opens with when nothing is selected.
pub fn defaults(reg: &DialogRegistration, design: &Design, evaluated: &Evaluated) -> FieldValues {
    (reg.defaults)(&DialogInit {
        preselection: &[],
        design,
        evaluated,
    })
}

fn field(key: &str, msg: impl Into<String>) -> ScriptError {
    ScriptError::Field {
        field: key.to_owned(),
        msg: msg.into(),
    }
}

/// The Python names of a schema's fields, for "valid fields" messages.
fn keys(schema: &DialogSchema) -> String {
    schema
        .fields
        .iter()
        .map(|f| py_name(f.key))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Overlays `args` on `base` per the schema of `reg` (note §7 table) and returns the result.
/// Arguments are named by the fields' [`py_name`]s.
///
/// | `FieldKind` | accepted | stored |
/// |---|---|---|
/// | `Selection { filter, min, max }` | handles (`view` needed), references, `None` (empty) | `Selection` (kinds and count checked) |
/// | `Expr { dim, .. }` | expression `str`, number (internal unit), `Param` | `Expr` (a bound model parameter stays bound) |
/// | `Choice` | option id `str` | `Choice` |
/// | `Bool` / `FlipDirection` | `bool` | `Bool` / `Flip` |
/// | `Int { min, max }` | `int` in range | `Int` |
/// | `Text` | `str` | `Text` |
///
/// A selection may be cleared (`None` or an empty list) even if the dialog needs picks for
/// OK; `build` reports that.
///
/// # Errors
/// [`ScriptError::Field`] naming the key, what is wrong and the valid values (fields, option
/// ids, range, entity kinds or types); errors of [`select::to_entity_ref`] for handles
/// (`StaleEntity`, ...).
pub fn to_field_values(
    reg: &DialogRegistration,
    mut base: FieldValues,
    args: &[(String, ArgValue)],
    design: &Design,
    view: Option<&SelectView<'_>>,
) -> Result<FieldValues, ScriptError> {
    let schema = (reg.schema)();
    for (key, arg) in args {
        let Some(spec) = field_spec(schema, key) else {
            return Err(field(
                key,
                format!(
                    "`{key}` is not a field of {}; valid fields: {}",
                    reg.kind,
                    keys(schema)
                ),
            ));
        };
        let value = convert(spec, arg, base.0.get(&spec.key), design, view)?;
        base.0.insert(spec.key, value);
    }
    Ok(base)
}

fn type_error(key: &str, expected: &str, got: &ArgValue) -> ScriptError {
    field(key, format!("expected {expected}, got {}", got.type_name()))
}

fn convert(
    spec: &FieldSpec,
    arg: &ArgValue,
    old: Option<&FieldValue>,
    design: &Design,
    view: Option<&SelectView<'_>>,
) -> Result<FieldValue, ScriptError> {
    let key = &py_name(spec.key);
    match &spec.kind {
        FieldKind::Selection { filter, min, max } => {
            let refs = match arg {
                ArgValue::None => Vec::new(),
                ArgValue::Refs(r) => r.clone(),
                ArgValue::Handles(hs) => {
                    let Some(view) = view else {
                        return Err(field(key, "entity handles need the evaluated document"));
                    };
                    hs.iter()
                        .map(|h| select::to_entity_ref(view, h))
                        .collect::<Result<Vec<_>, _>>()?
                }
                other => {
                    return Err(type_error(
                        key,
                        &format!("entities ({})", filter_names(*filter)),
                        other,
                    ));
                }
            };
            if let Some(bad) = refs.iter().find(|r| !filter.admits(r)) {
                return Err(field(
                    key,
                    format!(
                        "{} is not accepted; valid: {}",
                        ref_name(bad),
                        filter_names(*filter)
                    ),
                ));
            }
            let n = refs.len();
            if let Some(max) = max
                && n > *max as usize
            {
                return Err(field(key, format!("takes at most {max} entities, got {n}")));
            }
            if n > 0 && n < *min as usize {
                return Err(field(
                    key,
                    format!("needs at least {min} entities, got {n}"),
                ));
            }
            Ok(FieldValue::Selection(refs))
        }
        FieldKind::Expr { dim, .. } => {
            let src = match arg {
                ArgValue::Str(s) if s.trim().is_empty() => {
                    return Err(field(key, "an expression is required"));
                }
                ArgValue::Str(s) => s.trim().to_owned(),
                ArgValue::Float(v) => literal(key, *v, *dim)?,
                ArgValue::Int(i) => {
                    let unit = canonical_unit(key, *dim)?;
                    if unit.is_empty() {
                        i.to_string()
                    } else {
                        format!("{i} {unit}")
                    }
                }
                ArgValue::Param(id) => design
                    .params()
                    .get(*id)
                    .map(|p| p.name.clone())
                    .ok_or_else(|| ScriptError::NotFound {
                        what: "parameter",
                        name: format!("#{}", id.0),
                    })?,
                other => {
                    let unit = canonical_unit(key, *dim).unwrap_or("");
                    let what = if unit.is_empty() {
                        "a number or an expression string".to_owned()
                    } else {
                        format!("a number (in {unit}), an expression string or a Param")
                    };
                    return Err(type_error(key, &what, other));
                }
            };
            let param = match old {
                Some(FieldValue::Expr { param, .. }) => *param,
                _ => None,
            };
            Ok(FieldValue::Expr { src, param })
        }
        FieldKind::Choice { options, .. } => {
            let ids = options.iter().map(|o| o.id).collect::<Vec<_>>().join(", ");
            match arg {
                ArgValue::Str(s) => options
                    .iter()
                    .find(|o| o.id == s.as_str())
                    .map(|o| FieldValue::Choice(o.id))
                    .ok_or_else(|| field(key, format!("`{s}` is not an option; valid: {ids}"))),
                other => Err(type_error(key, &format!("one of {ids} (str)"), other)),
            }
        }
        FieldKind::Bool => match arg {
            ArgValue::Bool(b) => Ok(FieldValue::Bool(*b)),
            other => Err(type_error(key, "True or False", other)),
        },
        FieldKind::FlipDirection => match arg {
            ArgValue::Bool(b) => Ok(FieldValue::Flip(*b)),
            other => Err(type_error(key, "True or False", other)),
        },
        FieldKind::Int { min, max } => match arg {
            ArgValue::Int(i) if (*min..=*max).contains(i) => Ok(FieldValue::Int(*i)),
            ArgValue::Int(i) => Err(field(
                key,
                format!("{i} is out of range; valid: {min}..={max}"),
            )),
            other => Err(type_error(key, &format!("an int in {min}..={max}"), other)),
        },
        FieldKind::Text => match arg {
            ArgValue::Str(s) => Ok(FieldValue::Text(s.clone())),
            other => Err(type_error(key, "a str", other)),
        },
    }
}

/// The symbol of the internal (canonical) unit of `dim` (`""` for dimensionless): what a plain
/// number in an expression field of that dimension means.
///
/// # Errors
/// [`ScriptError::Field`] (`key`) if no unit of `dim` is the canonical one.
pub fn canonical_unit(key: &str, dim: Dim) -> Result<&'static str, ScriptError> {
    if dim == Dim::NONE {
        return Ok("");
    }
    Unit::all()
        .iter()
        .find(|u| {
            u.dimension() == dim
                && (u.to_canonical(1.0) - 1.0).abs() < 1e-12
                && u.to_canonical(0.0).abs() < 1e-12
        })
        .map(|u| u.symbol())
        .ok_or_else(|| {
            field(
                key,
                "this field has no internal unit for plain numbers; give an expression string",
            )
        })
}

/// `value` as an expression literal in the internal unit of `dim` (`"30 mm"`, `"0.5 rad"`,
/// `"3"`). The number is written exactly (shortest round-trip form).
///
/// # Errors
/// [`ScriptError::Field`] for a non-finite value or a dimension without an internal unit.
pub fn literal(key: &str, value: f64, dim: Dim) -> Result<String, ScriptError> {
    if !value.is_finite() {
        return Err(field(key, format!("{value} is not a finite number")));
    }
    let unit = canonical_unit(key, dim)?;
    Ok(if unit.is_empty() {
        format!("{value}")
    } else {
        format!("{value} {unit}")
    })
}

/// Entity kinds of a filter, for messages.
pub fn filter_names(f: EntityFilter) -> String {
    const NAMES: [(EntityFilter, &str); 14] = [
        (EntityFilter::BODY, "body"),
        (EntityFilter::FACE, "face"),
        (EntityFilter::PLANAR_FACE, "planar face"),
        (EntityFilter::EDGE, "edge"),
        (EntityFilter::VERTEX, "vertex"),
        (EntityFilter::MESH_FACE_GROUP, "mesh face group"),
        (EntityFilter::SKETCH, "sketch"),
        (EntityFilter::SKETCH_CURVE, "sketch curve"),
        (EntityFilter::SKETCH_POINT, "sketch point"),
        (EntityFilter::PROFILE, "profile"),
        (EntityFilter::CONSTRUCTION_PLANE, "construction plane"),
        (EntityFilter::CONSTRUCTION_AXIS, "construction axis"),
        (EntityFilter::CONSTRUCTION_POINT, "construction point"),
        (EntityFilter::OCCURRENCE, "occurrence"),
    ];
    let names: Vec<&str> = NAMES
        .iter()
        .filter(|(bit, _)| f.contains(*bit))
        .map(|(_, n)| *n)
        .collect();
    if names.is_empty() {
        "nothing".to_owned()
    } else {
        names.join(", ")
    }
}

/// What kind of entity a reference is, for messages.
fn ref_name(r: &EntityRef) -> &'static str {
    match r {
        EntityRef::Body(_) => "a body",
        EntityRef::Topo(t) => match t.kind {
            TopoKind::Face => "a face",
            TopoKind::Edge => "an edge",
            TopoKind::Vertex => "a vertex",
            TopoKind::FaceGroup => "a mesh face group",
        },
        EntityRef::SketchCurve { .. } => "a sketch curve",
        EntityRef::SketchPoint { .. } => "a sketch point",
        EntityRef::Profile { .. } => "a profile",
        EntityRef::Construction(_) => "a construction entity",
        EntityRef::Origin(o) if o.is_plane() => "an origin plane",
        EntityRef::Origin(o) if o.is_axis() => "an origin axis",
        EntityRef::Origin(_) => "the origin point",
        EntityRef::InContext { target, .. } => ref_name(target),
    }
}

/// `build`'s field errors as one [`ScriptError::Field`] (the first key; the others in the
/// message).
pub fn field_errors(errs: &FieldErrors) -> ScriptError {
    let mut it = errs.0.iter();
    let Some((k, m)) = it.next() else {
        return field("fields", "the values do not build a feature");
    };
    let mut msg = m.clone();
    for (k2, m2) in it {
        msg.push_str(&format!("; field `{}`: {m2}", py_name(*k2)));
    }
    field(&py_name(*k), msg)
}

/// The commands that add a feature of the dialog kind `reg`: the dialog's defaults with
/// nothing preselected, `args` overlaid ([`to_field_values`]), then what the dialog's OK
/// commits ([`dialog::new_feature_commands`]: `AddFeature`, or `NewComponent` + `AddFeature`
/// for the "New component" operation) with `opts.name` and `opts.at` on the `AddFeature`.
/// Apply them as one undo entry. `evaluated` is only passed to `defaults` (no recompute is
/// needed); `view` is needed only when an argument holds handles.
///
/// # Errors
/// [`ScriptError::Field`] from the arguments or from `build`; a refused "New component".
pub fn add_command(
    reg: &DialogRegistration,
    design: &Design,
    evaluated: &Evaluated,
    args: &[(String, ArgValue)],
    view: Option<&SelectView<'_>>,
    opts: &AddOptions,
) -> Result<Vec<Command>, ScriptError> {
    let values = to_field_values(reg, defaults(reg, design, evaluated), args, design, view)?;
    let mut cmds =
        dialog::new_feature_commands(reg, &values, design, opts.context).map_err(|e| match e {
            CommitError::Fields(errs) => field_errors(&errs),
            other => field("operation", other.to_string()),
        })?;
    for c in &mut cmds {
        if let Command::AddFeature { at, name, .. } = c {
            *at = opts.at;
            name.clone_from(&opts.name);
        }
    }
    Ok(cmds)
}

/// The commands that edit feature `id` (a `reg.kind` feature) like the dialog's edit mode:
/// `read` → `args` overlaid → `build(values, Some(old))`; an `EditFeature` if the feature
/// changed, then a `SetParamExpr` for every expression field bound to a model parameter
/// whose text changed (the feature keeps the parameter). Empty when nothing changes (no
/// arguments, or values equal to `read`'s: then `build` is not called). Apply them as one undo
/// entry.
///
/// # Errors
/// [`ScriptError::NotFound`] for a missing feature; [`ScriptError::Field`] if it is of
/// another kind, from the arguments or from `build`.
pub fn edit_command(
    reg: &DialogRegistration,
    design: &Design,
    id: FeatureId,
    args: &[(String, ArgValue)],
    view: Option<&SelectView<'_>>,
) -> Result<Vec<Command>, ScriptError> {
    let (_, node) = design
        .timeline()
        .node(id)
        .ok_or_else(|| ScriptError::NotFound {
            what: "feature",
            name: format!("#{}", id.0),
        })?;
    let old = &node.feature;
    let base = (reg.read)(old.get(), design).ok_or_else(|| {
        field(
            "kind",
            format!("feature #{} is a {}, not a {}", id.0, old.kind(), reg.kind),
        )
    })?;
    if args.is_empty() {
        return Ok(Vec::new());
    }
    let values = to_field_values(reg, base.clone(), args, design, view)?;
    if values == base {
        // Nothing changed (as the dialog's "the document already shows it"); `build` is not
        // asked, so fields a dialog does not show cannot be disturbed.
        return Ok(Vec::new());
    }
    let feature = (reg.build)(&values, Some(old.get())).map_err(|e| field_errors(&e))?;
    let mut cmds = Vec::new();
    if feature != *old {
        cmds.push(Command::EditFeature { id, feature });
    }
    for f in &(reg.schema)().fields {
        if let (
            FieldKind::Expr { .. },
            Some(FieldValue::Expr {
                src,
                param: Some(p),
            }),
        ) = (&f.kind, values.0.get(&f.key))
        {
            let current = design.params().get(*p).map(|q| q.expr.as_str().trim());
            if current != Some(src.trim()) {
                cmds.push(Command::SetParamExpr {
                    id: *p,
                    expr: src.trim().to_owned(),
                });
            }
        }
    }
    Ok(cmds)
}

/// A feature of any registered kind from its serde `data` (the `"data"` part of
/// `Feature.data`, current version): `FeatureRegistration::deserialize` + `validate`.
///
/// # Errors
/// [`ScriptError::NotFound`] for an unregistered kind; [`ScriptError::Field`] (`data`) when
/// the data does not deserialize or does not validate.
pub fn raw_feature(kind: &str, data: serde_json::Value) -> Result<FeatureBox, ScriptError> {
    let reg = amg_doc::try_registry()
        .map_err(Clone::clone)?
        .get(kind)
        .ok_or_else(|| ScriptError::NotFound {
            what: "feature kind",
            name: kind.to_owned(),
        })?;
    let f = FeatureBox::from_parts(kind, reg.version, data)
        .map_err(|e| field("data", e.to_string()))?;
    f.validate().map_err(|e| field("data", e.to_string()))?;
    Ok(f)
}

/// `AddFeature` of [`raw_feature`]`(kind, data)`.
///
/// # Errors
/// As [`raw_feature`].
pub fn raw_command(
    kind: &str,
    data: serde_json::Value,
    opts: &AddOptions,
) -> Result<Command, ScriptError> {
    Ok(Command::AddFeature {
        at: opts.at,
        feature: raw_feature(kind, data)?,
        context: opts.context,
        name: opts.name.clone(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attr_paths_are_identifiers() {
        assert_eq!(attr_path("solid.extrude"), ["solid", "extrude"]);
        assert_eq!(attr_path("mesh.erase-fill"), ["mesh", "erase_fill"]);
        assert_eq!(attr_path("x.import"), ["x", "import_"]);
        assert_eq!(attr_path("x.3d"), ["x", "_3d"]);
        for seg in attr_path("a.b-c.class.9x") {
            assert!(is_python_name(&seg), "{seg}");
        }
    }

    #[test]
    fn keyword_keys_get_a_trailing_underscore() {
        assert_eq!(py_name(FieldKey("class")), "class_");
        assert_eq!(py_name(FieldKey("from")), "from_");
        assert_eq!(py_name(FieldKey("distance")), "distance");
        assert!(is_python_name(&py_name(FieldKey("with"))));
    }

    #[test]
    fn python_names() {
        assert!(is_python_name("distance"));
        assert!(is_python_name("side2_taper"));
        assert!(is_python_name("_x"));
        assert!(!is_python_name("2x"));
        assert!(!is_python_name("lambda"));
        assert!(!is_python_name("from"));
        assert!(!is_python_name("a-b"));
        assert!(!is_python_name(""));
        assert!(!is_python_name("é"));
    }

    #[test]
    fn literals_use_the_internal_unit() {
        assert_eq!(literal("d", 30.0, Dim::LENGTH).unwrap(), "30 mm");
        assert_eq!(literal("d", 0.1, Dim::LENGTH).unwrap(), "0.1 mm");
        assert_eq!(literal("a", 0.5, Dim::ANGLE).unwrap(), "0.5 rad");
        assert_eq!(literal("n", 3.0, Dim::NONE).unwrap(), "3");
        assert_eq!(literal("v", 2.5, Dim::VOLUME).unwrap(), "2.5 mm^3");
        assert!(literal("d", f64::NAN, Dim::LENGTH).is_err());
        assert!(literal("d", f64::INFINITY, Dim::LENGTH).is_err());
        // Shortest round trip: the literal parses back to the same f64.
        let v = 1.0 / 3.0;
        let s = literal("d", v, Dim::LENGTH).unwrap();
        // `Display` of an f64 round-trips exactly.
        let back = s.trim_end_matches(" mm").parse::<f64>().unwrap();
        assert_eq!(back.to_bits(), v.to_bits(), "{s}");
    }

    #[test]
    fn filter_names_list_every_kind() {
        assert_eq!(filter_names(EntityFilter::BODY), "body");
        assert_eq!(
            filter_names(EntityFilter::PROFILE | EntityFilter::PLANAR_FACE),
            "planar face, profile"
        );
        assert_eq!(filter_names(EntityFilter::NONE), "nothing");
    }
}
