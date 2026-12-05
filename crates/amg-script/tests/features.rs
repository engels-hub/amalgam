//! SCR-02: the generated feature API core (`amg_script::features`, Python-free), one test per
//! Done-when item (see the test names). The Python surface (`doc.features`, `feature.edit`,
//! `feature.values`, `add_raw`) is tested by `tests/py/test_features.py`.
//!
//! The kinds without a dialog are created from the serde fixtures in
//! `tests/fixtures/raw_features.json` (data only: no per-kind code). Their references point at
//! the fixture design [`fixture`] builds, whose ids are checked against the file's `ids`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::collections::{BTreeMap, BTreeSet};

use amg_core::{Point2, Transform};
use amg_doc::{
    BodyId, Command, CommandOutcome, ComponentId, CreatedId, Dim, EntityRef, Evaluated, FeatureBox,
    FeatureId, NameSeg, OriginItem, Role, SketchId, TopoKind, TopoName, TopoRef,
};
use amg_features::dialog::{
    self, CommandMeta, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors,
    FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
};
use amg_jobs::CancelToken;
use amg_script::ScriptError;
use amg_script::features::{self, AddOptions, ArgValue};
use amg_script::host::ScriptDoc;
use amg_script::sketch::{self, PlaneInput, SketchEditor};
use serde_json::{Value, json};

const FIXTURES: &str = include_str!("fixtures/raw_features.json");

/// The design every kind is added to: two components (occurrences), a sketch with two
/// rectangles (two profiles), a mesh feature with two bodies and two solid boxes, plus a pool
/// of references to pick dialog selections from.
struct Fixture {
    doc: ScriptDoc,
    root: ComponentId,
    /// Candidate references, in preference order (profiles first, then bodies, ...).
    pool: Vec<EntityRef>,
    /// Feature, component and occurrence ids by name (checked against the fixture file).
    ids: BTreeMap<&'static str, u64>,
}

fn created(out: &[CommandOutcome]) -> Vec<CreatedId> {
    out.iter().flat_map(|o| o.created.iter().cloned()).collect()
}

fn feature_of(out: &[CommandOutcome]) -> FeatureId {
    created(out)
        .into_iter()
        .rev()
        .find_map(|c| match c {
            CreatedId::Feature(f) => Some(f),
            _ => None,
        })
        .expect("a feature was created")
}

fn inline(s: &str) -> Value {
    json!({ "Inline": s })
}

/// `solid.box` data: a 10 mm cube with its corner at `(x, 0, 0)` on the XY plane.
fn box_data(x: f64) -> Value {
    json!({
        "frame": {
            "plane": {"Origin": "XYPlane"},
            "u": inline(&format!("{x} mm")),
            "v": inline("0 mm"),
            "angle": inline("0 deg"),
        },
        "size": [inline("10 mm"), inline("10 mm"), inline("10 mm")],
        "centered": false,
        "target": {"op": "NewBody", "participants": []},
    })
}

fn add_raw(doc: &mut ScriptDoc, kind: &str, data: Value) -> FeatureId {
    let root = doc.document().design().root();
    let cmd = features::raw_command(kind, data, &AddOptions::new(root)).unwrap();
    feature_of(&doc.apply("Add", vec![cmd]).unwrap())
}

fn topo(body: BodyId, kind: TopoKind, role: &'static str, index: u32) -> EntityRef {
    EntityRef::Topo(TopoRef {
        body,
        kind,
        name: TopoName::new(vec![NameSeg::Gen {
            feature: body.origin,
            role: Role::new(role, index),
            from: None,
        }]),
        fingerprint: None,
        key: 0,
    })
}

fn fixture() -> Fixture {
    amg_script::link().unwrap();
    let mut doc = ScriptDoc::new("scr02", common::jobs());
    let root = doc.document().design().root();
    let mut ids = BTreeMap::new();
    for (name, (c_key, o_key)) in [
        ("Part A", ("component_a", "occurrence_a")),
        ("Part B", ("component_b", "occurrence_b")),
    ] {
        let out = doc
            .apply(
                "New component",
                vec![Command::NewComponent {
                    parent: root,
                    name: name.to_owned(),
                    transform: Transform::IDENTITY,
                }],
            )
            .unwrap();
        for c in created(&out) {
            match c {
                CreatedId::Component(c) => ids.insert(c_key, c.0),
                CreatedId::Occurrence(o) => ids.insert(o_key, o.0),
                _ => None,
            };
        }
    }
    let out = doc
        .apply(
            "Create Sketch",
            vec![sketch::new_command(PlaneInput::OriginXY, root, None)],
        )
        .unwrap();
    let sk = feature_of(&out);
    let mut ed = SketchEditor::open(doc.document().design(), sk).unwrap();
    let mut built = ed
        .rectangle(Point2::new(0.0, 0.0), Point2::new(40.0, 20.0), false)
        .unwrap()
        .entities;
    built.extend(
        ed.rectangle(Point2::new(50.0, 0.0), Point2::new(60.0, 10.0), false)
            .unwrap()
            .entities,
    );
    let entity_refs: Vec<EntityRef> = built
        .iter()
        .map(|e| sketch::entity_ref(sk, ed.sketch(), *e))
        .collect();
    ed.commit(&mut doc, "Edit Sketch").unwrap();
    ids.insert("sketch", sk.0);
    let mesh = add_raw(
        &mut doc,
        "test.add_mesh",
        json!({"bodies": 2, "label": "mesh"}),
    );
    ids.insert("mesh", mesh.0);
    let box_a = add_raw(&mut doc, "solid.box", box_data(0.0));
    let box_b = add_raw(&mut doc, "solid.box", box_data(50.0));
    ids.insert("box_a", box_a.0);
    ids.insert("box_b", box_b.0);

    let eval = doc.evaluated(&CancelToken::new()).unwrap();
    let g = eval.sketch(SketchId(sk)).expect("the sketch solves");
    let body = |f: FeatureId, slot: u32| BodyId { origin: f, slot };
    let (a, b) = (body(box_a, 0), body(box_b, 0));
    let mut pool: Vec<EntityRef> = g
        .profiles
        .profiles
        .iter()
        .map(|p| sketch::profile_ref(sk, p))
        .collect();
    assert_eq!(pool.len(), 2, "two profiles");
    pool.extend([
        EntityRef::Body(a),
        EntityRef::Body(b),
        EntityRef::Body(body(mesh, 0)),
        EntityRef::Body(body(mesh, 1)),
    ]);
    for i in 0..3 {
        pool.push(topo(a, TopoKind::Face, "Lateral", i));
    }
    for i in 0..3 {
        pool.push(topo(a, TopoKind::Edge, "Edge", i));
    }
    for i in 0..2 {
        pool.push(topo(a, TopoKind::Vertex, "Vertex", i));
    }
    for i in 0..2 {
        pool.push(topo(body(mesh, 0), TopoKind::FaceGroup, "Group", i));
    }
    let (points, curves): (Vec<_>, Vec<_>) = entity_refs
        .into_iter()
        .partition(|r| matches!(r, EntityRef::SketchPoint { .. }));
    pool.extend(curves);
    pool.extend(points);
    pool.extend(
        [
            OriginItem::XYPlane,
            OriginItem::YZPlane,
            OriginItem::XZPlane,
            OriginItem::ZAxis,
            OriginItem::XAxis,
            OriginItem::Point,
        ]
        .map(EntityRef::Origin),
    );
    Fixture {
        doc,
        root,
        pool,
        ids,
    }
}

/// The fixture file: `ids` (the fixture design's ids the data refers to), `raw` (serde data of
/// every kind without a dialog) and `dialog_args` (selection arguments for dialog kinds whose
/// fields depend on each other; references in `EntityRef` JSON).
fn fixture_file() -> Value {
    serde_json::from_str(FIXTURES).expect("raw_features.json parses")
}

fn check_ids(fx: &Fixture, file: &Value) {
    let want: BTreeMap<String, u64> = serde_json::from_value(file["ids"].clone()).unwrap();
    let got: BTreeMap<String, u64> = fx.ids.iter().map(|(k, v)| ((*k).to_owned(), *v)).collect();
    assert_eq!(
        got, want,
        "the fixture design's ids differ from `ids` in raw_features.json"
    );
}

/// The arguments a dialog kind needs on the fixture: every visible selection field that needs
/// picks gets the first fitting references of the pool, unless `dialog_args` names them.
fn fixture_args(reg: &DialogRegistration, fx: &Fixture, file: &Value) -> Vec<(String, ArgValue)> {
    let design = fx.doc.document().design();
    let defaults = features::defaults(reg, design, fx.doc.document().evaluated());
    let overrides = file["dialog_args"][reg.kind]
        .as_object()
        .cloned()
        .unwrap_or_default();
    let mut args = Vec::new();
    for f in &(reg.schema)().fields {
        let name = features::py_name(f.key);
        if let Some(v) = overrides.get(&name) {
            args.push((name, json_arg(v)));
            continue;
        }
        let FieldKind::Selection { filter, min, .. } = f.kind else {
            continue;
        };
        let shown = |c: &Option<dialog::Condition>| c.as_ref().is_none_or(|c| c.holds(&defaults));
        let have = match defaults.0.get(&f.key) {
            Some(FieldValue::Selection(s)) => s.len(),
            _ => 0,
        };
        if min == 0 || !shown(&f.visible_if) || !shown(&f.enabled_if) || have >= min as usize {
            continue;
        }
        let picks: Vec<EntityRef> = fx
            .pool
            .iter()
            .filter(|r| filter.admits(r))
            .take(min as usize)
            .cloned()
            .collect();
        assert_eq!(
            picks.len(),
            min as usize,
            "{}: the pool has too few {} for `{}`",
            reg.kind,
            features::filter_names(filter),
            f.key.0
        );
        args.push((name, ArgValue::Refs(picks)));
    }
    args
}

/// A `dialog_args` value: a list of references, a string, a number or a bool.
fn json_arg(v: &Value) -> ArgValue {
    match v {
        Value::Array(a) => ArgValue::Refs(
            a.iter()
                .map(|r| serde_json::from_value(r.clone()).unwrap())
                .collect(),
        ),
        Value::String(s) => ArgValue::Str(s.clone()),
        Value::Bool(b) => ArgValue::Bool(*b),
        Value::Number(n) if n.is_i64() => ArgValue::Int(n.as_i64().unwrap()),
        Value::Number(n) => ArgValue::Float(n.as_f64().unwrap()),
        other => panic!("unsupported dialog_args value {other}"),
    }
}

/// What the dialog would hold after the user picked `args`: defaults with the values set
/// directly (not through `to_field_values`).
fn picked(
    reg: &DialogRegistration,
    defaults: FieldValues,
    args: &[(String, ArgValue)],
) -> FieldValues {
    let schema = (reg.schema)();
    let mut v = defaults;
    for (k, a) in args {
        let spec = features::field_spec(schema, k).unwrap();
        let value = match (a, &spec.kind) {
            (ArgValue::Refs(r), _) => FieldValue::Selection(r.clone()),
            (ArgValue::Str(s), FieldKind::Choice { options, .. }) => {
                FieldValue::Choice(options.iter().find(|o| o.id == s.as_str()).unwrap().id)
            }
            (ArgValue::Str(s), FieldKind::Expr { .. }) => FieldValue::expr(s),
            (ArgValue::Str(s), _) => FieldValue::Text(s.clone()),
            (ArgValue::Bool(b), FieldKind::FlipDirection) => FieldValue::Flip(*b),
            (ArgValue::Bool(b), _) => FieldValue::Bool(*b),
            (ArgValue::Int(i), _) => FieldValue::Int(*i),
            (other, _) => panic!("unsupported fixture argument {other:?}"),
        };
        v.0.insert(spec.key, value);
    }
    v
}

fn feature_json(f: &FeatureBox) -> String {
    serde_json::to_string(f).unwrap()
}

fn node_json(doc: &ScriptDoc, id: FeatureId) -> String {
    let (_, n) = doc.document().design().timeline().node(id).unwrap();
    feature_json(&n.feature)
}

fn added_feature(cmds: &[Command]) -> &FeatureBox {
    cmds.iter()
        .find_map(|c| match c {
            Command::AddFeature { feature, .. } => Some(feature),
            _ => None,
        })
        .expect("an AddFeature")
}

/// The current values of a feature as script arguments (what `feature.values` gives Python:
/// the schema's fields only; `read` may keep more state under other keys).
fn values_as_args(reg: &DialogRegistration, values: &FieldValues) -> Vec<(String, ArgValue)> {
    let schema = (reg.schema)();
    values
        .0
        .iter()
        .filter(|(k, _)| schema.field(**k).is_some())
        .map(|(k, v)| {
            let a = match v {
                FieldValue::Selection(s) => ArgValue::Refs(s.clone()),
                FieldValue::Expr { src, .. } => ArgValue::Str(src.clone()),
                FieldValue::Choice(c) => ArgValue::Str((*c).to_owned()),
                FieldValue::Bool(b) | FieldValue::Flip(b) => ArgValue::Bool(*b),
                FieldValue::Int(i) => ArgValue::Int(*i),
                FieldValue::Text(t) => ArgValue::Str(t.clone()),
            };
            (features::py_name(*k), a)
        })
        .collect()
}

// ---- Done-when 1: every registered kind is creatable, without hand-written glue ------------

#[test]
fn dw1_every_registered_kind_is_creatable_through_add_or_add_raw() {
    let mut fx = fixture();
    let file = fixture_file();
    check_ids(&fx, &file);
    let raw = file["raw"].as_object().unwrap().clone();
    let dialogs: BTreeSet<&str> = dialog::registrations().map(|r| r.kind).collect();
    let kinds: Vec<&str> = amg_doc::registry().kinds().collect();
    let mut failures = Vec::new();
    let (mut by_add, mut by_raw) = (0, 0);
    for kind in &kinds {
        let before = fx.doc.document().design().timeline().len();
        let result = if dialogs.contains(kind) {
            let reg = dialog::registration(kind).unwrap();
            let args = fixture_args(reg, &fx, &file);
            let design = fx.doc.document().design();
            features::add_command(
                reg,
                design,
                fx.doc.document().evaluated(),
                &args,
                None,
                &AddOptions::new(fx.root),
            )
            .and_then(|cmds| fx.doc.apply(reg.kind, cmds))
            .map(|_| by_add += 1)
        } else if let Some(data) = raw.get(*kind) {
            features::raw_command(kind, data.clone(), &AddOptions::new(fx.root))
                .and_then(|cmd| fx.doc.apply(kind, vec![cmd]))
                .map(|_| by_raw += 1)
        } else {
            failures.push(format!(
                "{kind}: no dialog and no fixture in raw_features.json"
            ));
            continue;
        };
        match result {
            Ok(()) => assert_eq!(
                fx.doc.document().design().timeline().len(),
                before + 1,
                "{kind}: one feature added"
            ),
            Err(e) => failures.push(format!("{kind}: {e}")),
        }
    }
    for kind in raw.keys() {
        if dialogs.contains(kind.as_str()) {
            failures.push(format!(
                "{kind}: has a dialog; its raw fixture is not needed"
            ));
        } else if !kinds.contains(&kind.as_str()) {
            failures.push(format!("{kind}: fixture of an unregistered kind"));
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
    assert_eq!(by_add + by_raw, kinds.len());
    assert_eq!(by_add, dialogs.len());
    println!(
        "{} kinds: {by_add} through add (dialog), {by_raw} through add_raw (fixture)",
        kinds.len()
    );
}

#[test]
fn raw_feature_reports_unknown_kinds_and_bad_data() {
    amg_script::link().unwrap();
    assert!(matches!(
        features::raw_feature("solid.nope", json!({})),
        Err(ScriptError::NotFound {
            what: "feature kind",
            ..
        })
    ));
    let Err(ScriptError::Field { field, msg }) = features::raw_feature("test.counter", json!({}))
    else {
        panic!("missing fields are a Field error");
    };
    assert_eq!(field, "data");
    assert!(msg.contains("deps"), "{msg}");
    // Deserializes, but `validate` refuses it (a negative box size).
    let mut bad = box_data(0.0);
    bad["size"][0] = inline("-1 mm");
    let r = features::raw_feature("solid.box", bad);
    assert!(
        matches!(r, Ok(_) | Err(ScriptError::Field { .. })),
        "a refusal is a Field error: {r:?}"
    );
    let ok = features::raw_feature("solid.box", box_data(0.0)).unwrap();
    assert_eq!(ok.kind(), "solid.box");
}

// ---- Done-when 2: add with defaults = build(defaults); edit() is a no-op -------------------

/// Dialogs whose `build(read(f), Some(f))` is not `f` once the command layer bound its
/// expressions to model parameters: `solid.revolve` rebuilds the taper it does not show as an
/// inline `0 deg` (lane A, S04 Interface changes).
const KNOWN_ASYMMETRIC: &[&str] = &["solid.revolve"];

#[test]
fn dw2_add_with_defaults_equals_build_of_defaults_and_edit_changes_nothing() {
    let mut fx = fixture();
    let file = fixture_file();
    let mut n = 0;
    let mut asymmetric: Vec<&str> = Vec::new();
    let mut failures = Vec::new();
    for reg in dialog::registrations() {
        let args = fixture_args(reg, &fx, &file);
        let design = fx.doc.document().design();
        let eval: &Evaluated = fx.doc.document().evaluated();
        let defaults = (reg.defaults)(&DialogInit {
            preselection: &[],
            design,
            evaluated: eval,
        });
        let want = match (reg.build)(&picked(reg, defaults, &args), None) {
            Ok(f) => f,
            Err(e) => {
                failures.push(format!("{}: {e:?}", reg.kind));
                continue;
            }
        };
        let cmds = features::add_command(reg, design, eval, &args, None, &AddOptions::new(fx.root))
            .unwrap_or_else(|e| panic!("{}: {e}", reg.kind));
        assert_eq!(
            feature_json(added_feature(&cmds)),
            feature_json(&want),
            "{}: add() with the fixture's picks = build(defaults + picks)",
            reg.kind
        );
        let id = feature_of(&fx.doc.apply(reg.kind, cmds).unwrap());
        let before = node_json(&fx.doc, id);
        let undo = fx.doc.document().history().stack().applied();
        let design = fx.doc.document().design();
        assert!(
            features::edit_command(reg, design, id, &[], None)
                .unwrap()
                .is_empty(),
            "{}: edit() with no arguments has nothing to do",
            reg.kind
        );
        // Every current value given back (what `f.edit(**f.values)` does) changes nothing
        // either: build(read(f), Some(f)) is f, byte for byte.
        let (_, node) = design.timeline().node(id).unwrap();
        let values = (reg.read)(node.feature.get(), design).unwrap();
        let cmds = features::edit_command(reg, design, id, &values_as_args(reg, &values), None)
            .unwrap_or_else(|e| panic!("{}: {e}", reg.kind));
        assert!(
            cmds.is_empty(),
            "{}: edit(**values) changes nothing, got {cmds:?}",
            reg.kind
        );
        assert_eq!(node_json(&fx.doc, id), before, "{}", reg.kind);
        assert_eq!(fx.doc.document().history().stack().applied(), undo);
        // Lane A's dialogs: does `build(read(f), Some(f))` give `f` back? (`edit_command` does
        // not depend on it; a known exception is listed so a fix or a new one shows up.)
        let rebuilt = (reg.build)(&values, Some(node.feature.get())).unwrap();
        if feature_json(&rebuilt) != before {
            asymmetric.push(reg.kind);
        }
        n += 1;
    }
    assert!(failures.is_empty(), "{failures:#?}");
    assert_eq!(
        asymmetric, KNOWN_ASYMMETRIC,
        "kinds whose dialog build(read(f), Some(f)) differs from f"
    );
    assert_eq!(n, dialog::registrations().count());
    assert!(n >= 40, "every dialog kind of the build: {n}");
    println!(
        "{n} dialog kinds: add(defaults) == build(defaults), edit() and edit(**values) no-ops"
    );
}

#[test]
fn edit_changes_one_field_and_keeps_bound_parameters() {
    let mut fx = fixture();
    let reg = dialog::registration("solid.extrude").unwrap();
    let profile = fx.pool[0].clone();
    let args = vec![
        ("profiles".to_owned(), ArgValue::Refs(vec![profile])),
        ("distance".to_owned(), ArgValue::Int(30)),
    ];
    let design = fx.doc.document().design();
    let cmds = features::add_command(
        reg,
        design,
        fx.doc.document().evaluated(),
        &args,
        None,
        &AddOptions {
            context: fx.root,
            name: Some("Pad".into()),
            at: None,
        },
    )
    .unwrap();
    assert!(matches!(&cmds[0], Command::AddFeature { name: Some(n), .. } if n == "Pad"));
    let id = feature_of(&fx.doc.apply("Extrude", cmds).unwrap());
    // The command layer made `distance` a model parameter: edits keep it and set its text.
    let design = fx.doc.document().design();
    let values = (reg.read)(design.timeline().node(id).unwrap().1.feature.get(), design).unwrap();
    let Some(FieldValue::Expr {
        src,
        param: Some(p),
    }) = values.get("distance").cloned()
    else {
        panic!("distance is bound to its model parameter: {values:?}");
    };
    assert_eq!(src, "30 mm");
    let before = node_json(&fx.doc, id);
    let cmds = features::edit_command(
        reg,
        design,
        id,
        &[("distance".to_owned(), ArgValue::Float(45.0))],
        None,
    )
    .unwrap();
    assert!(
        matches!(cmds.as_slice(), [Command::SetParamExpr { id, expr }] if *id == p && expr == "45 mm"),
        "only the parameter changes, as in the dialog: {cmds:?}"
    );
    fx.doc.apply("Edit Extrude", cmds).unwrap();
    assert_eq!(node_json(&fx.doc, id), before, "the feature keeps `d<n>`");
    let p = fx.doc.document().design().params().get(p).unwrap();
    assert_eq!(p.expr.as_str(), "45 mm");
    // A field the parameter does not hold: an EditFeature.
    let design = fx.doc.document().design();
    let cmds = features::edit_command(
        reg,
        design,
        id,
        &[("operation".to_owned(), ArgValue::Str("join".into()))],
        None,
    )
    .unwrap();
    assert!(matches!(cmds.as_slice(), [Command::EditFeature { id: e, .. }] if *e == id));
    // Another kind's registration refuses the feature.
    let box_reg = dialog::registration("solid.box").unwrap();
    let Err(ScriptError::Field { field, .. }) = features::edit_command(
        box_reg,
        design,
        id,
        &[("operation".to_owned(), ArgValue::Str("join".into()))],
        None,
    ) else {
        panic!("wrong kind");
    };
    assert_eq!(field, "kind");
    assert!(matches!(
        features::edit_command(reg, design, FeatureId(9999), &[], None),
        Err(ScriptError::NotFound { .. })
    ));
}

// ---- Done-when 3: FieldKeys are Python names --------------------------------------------------

#[test]
fn dw3_every_field_key_is_a_non_keyword_python_identifier() {
    amg_script::link().unwrap();
    let mut n = 0;
    let mut bad = Vec::new();
    let mut keyword_keys = Vec::new();
    let mut paths = BTreeSet::new();
    for reg in dialog::registrations() {
        let schema = (reg.schema)();
        let mut seen = BTreeSet::new();
        for f in &schema.fields {
            let k = features::py_name(f.key);
            if !features::is_python_name(&k) {
                bad.push(format!("{}.{k}", reg.kind));
            }
            if features::PYTHON_KEYWORDS.contains(&f.key.0) {
                keyword_keys.push(format!("{}.{}", reg.kind, f.key.0));
            }
            assert!(
                !features::RESERVED_ARGS.contains(&k.as_str()),
                "{}: field `{k}` clashes with a keyword-only argument of add()",
                reg.kind
            );
            // The mapping is unique: no two fields share a Python name (`class` and `class_`).
            assert!(
                seen.insert(k.clone()),
                "{}: duplicate Python name `{k}`",
                reg.kind
            );
            assert_eq!(
                features::field_spec(schema, &k).map(|s| s.key),
                Some(f.key),
                "{}: `{k}` maps back to its key",
                reg.kind
            );
            n += 1;
        }
        let path = features::attr_path(reg.kind);
        for seg in &path {
            assert!(features::is_python_name(seg), "{}: `{seg}`", reg.kind);
        }
        assert!(paths.insert(path), "{}: attribute path clash", reg.kind);
    }
    assert!(
        bad.is_empty(),
        "fields whose Python names are not non-keyword identifiers: {bad:?}"
    );
    // Keys that are Python keywords are reached as `<key>_` (Done-when 3 as amended
    // 2026-12-05); S04 is asked to add no more of them.
    keyword_keys.sort();
    assert_eq!(
        keyword_keys,
        [
            "solid.align.from",
            "solid.hole.class",
            "solid.replace_face.with",
            "solid.thread.class",
        ],
        "keyword field keys"
    );
    // Namespaces never collide with creators or with the namespace methods: no kind is a
    // prefix of another kind's path, no segment is `add`, `add_raw`, `kinds` or `schema`.
    for p in &paths {
        for seg in p {
            assert!(
                !features::NAMESPACE_ATTRS.contains(&seg.as_str()),
                "{p:?} hides a method of doc.features"
            );
        }
        for q in &paths {
            assert!(
                p == q || !q.starts_with(p),
                "{p:?} is both a creator and a namespace"
            );
        }
    }
    assert!(n > 100, "{n} keys checked");
    println!(
        "{n} field keys checked, {} keyword keys",
        keyword_keys.len()
    );
}

// ---- Done-when 4: FieldError names the key and the valid values ------------------------------

fn field_error(r: Result<FieldValues, ScriptError>) -> (String, String) {
    match r {
        Err(ScriptError::Field { field, msg }) => (field, msg),
        other => panic!("expected a Field error, got {other:?}"),
    }
}

/// A registration with every field kind, including an `Int` (no production dialog has one).
static TEST_REG: DialogRegistration = DialogRegistration {
    kind: "test.counter",
    schema: test_schema,
    defaults: |_| FieldValues::default(),
    read: |_, _| None,
    build: |_, _| Err(FieldErrors::default()),
    anchors: |_, _, _| Vec::new(),
    command: CommandMeta {
        workspace: "design",
        tab: "solid",
        group: "create",
        order: 0,
        pinned: false,
        icon_svg: &[],
        shortcut: None,
        keywords: &[],
    },
    new_component: None,
};

fn test_schema() -> &'static DialogSchema {
    static S: std::sync::OnceLock<DialogSchema> = std::sync::OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "test.counter",
        title: "Test".into(),
        help: None,
        fields: vec![
            FieldSpec::new("count", "Count", FieldKind::Int { min: 1, max: 5 }),
            FieldSpec::new("label", "Label", FieldKind::Text),
            FieldSpec::new(
                "angle",
                "Angle",
                FieldKind::Expr {
                    dim: Dim::ANGLE,
                    default: "0 deg",
                },
            ),
            FieldSpec::new(
                "factor",
                "Factor",
                FieldKind::Expr {
                    dim: Dim::NONE,
                    default: "1",
                },
            ),
            FieldSpec::new(
                "edges",
                "Edges",
                FieldKind::Selection {
                    filter: EntityFilter::EDGE,
                    min: 2,
                    max: Some(3),
                },
            ),
        ],
    })
}

#[test]
fn dw4_bad_values_raise_field_errors_naming_the_key_and_valid_values() {
    let fx = fixture();
    let design = fx.doc.document().design();
    let conv = |reg: &DialogRegistration, k: &str, a: ArgValue| {
        features::to_field_values(
            reg,
            FieldValues::default(),
            &[(k.to_owned(), a)],
            design,
            None,
        )
    };
    // The test registration: out-of-range and wrong-type ints, text, counts.
    for bad in [0, 6, -3] {
        let (f, m) = field_error(conv(&TEST_REG, "count", ArgValue::Int(bad)));
        assert_eq!(f, "count");
        assert!(m.contains("out of range") && m.contains("1..=5"), "{m}");
    }
    for bad in [
        ArgValue::Float(2.0),
        ArgValue::Bool(true),
        ArgValue::Str("2".into()),
    ] {
        let (f, m) = field_error(conv(&TEST_REG, "count", bad));
        assert_eq!(f, "count");
        assert!(m.contains("an int in 1..=5"), "{m}");
    }
    assert_eq!(
        conv(&TEST_REG, "count", ArgValue::Int(5))
            .unwrap()
            .get("count"),
        Some(&FieldValue::Int(5))
    );
    let (f, m) = field_error(conv(&TEST_REG, "label", ArgValue::Int(1)));
    assert_eq!((f.as_str(), m.contains("a str")), ("label", true), "{m}");
    let edge = fx
        .pool
        .iter()
        .find(|r| matches!(r, EntityRef::Topo(t) if t.kind == TopoKind::Edge))
        .unwrap()
        .clone();
    let (_, m) = field_error(conv(&TEST_REG, "edges", ArgValue::Refs(vec![edge.clone()])));
    assert!(m.contains("at least 2"), "{m}");
    let (_, m) = field_error(conv(
        &TEST_REG,
        "edges",
        ArgValue::Refs(vec![edge.clone(); 4]),
    ));
    assert!(m.contains("at most 3"), "{m}");
    assert!(
        conv(&TEST_REG, "edges", ArgValue::None).is_ok(),
        "clearing is allowed"
    );
    assert_eq!(
        conv(&TEST_REG, "angle", ArgValue::Float(0.5))
            .unwrap()
            .get("angle"),
        Some(&FieldValue::expr("0.5 rad"))
    );
    assert_eq!(
        conv(&TEST_REG, "factor", ArgValue::Int(3))
            .unwrap()
            .get("factor"),
        Some(&FieldValue::expr("3"))
    );
    let (_, m) = field_error(conv(&TEST_REG, "angle", ArgValue::Float(f64::NAN)));
    assert!(m.contains("finite"), "{m}");

    // A keyword key is reached by its Python name only, and errors name that form.
    let thread = dialog::registration("solid.thread").unwrap();
    let FieldKind::Choice { options, .. } = &features::field_spec((thread.schema)(), "class_")
        .expect("`class` is `class_` in Python")
        .kind
    else {
        panic!("solid.thread `class` is a choice");
    };
    let v = conv(thread, "class_", ArgValue::Str(options[0].id.into())).unwrap();
    assert_eq!(v.get("class"), Some(&FieldValue::Choice(options[0].id)));
    let (f, m) = field_error(conv(thread, "class", ArgValue::Str(options[0].id.into())));
    assert_eq!(f, "class");
    assert!(m.contains("class_"), "{m}");
    let (f, m) = field_error(conv(thread, "class_", ArgValue::Str("zz".into())));
    assert_eq!(f, "class_", "{m}");

    // Every field of every production dialog: wrong types, unknown choice ids, wrong entity
    // kinds; every registration: unknown keys.
    let body = fx
        .pool
        .iter()
        .find(|r| matches!(r, EntityRef::Body(_)))
        .unwrap();
    let origin_point = EntityRef::Origin(OriginItem::Point);
    let mut checked = 0;
    for reg in dialog::registrations() {
        let schema = (reg.schema)();
        let (f, m) = field_error(conv(reg, "zz_not_a_field", ArgValue::Int(1)));
        assert_eq!(f, "zz_not_a_field");
        assert!(m.contains("valid fields"), "{m}");
        for spec in &schema.fields {
            assert!(
                m.contains(&features::py_name(spec.key)),
                "{}: {m}",
                reg.kind
            );
        }
        for spec in &schema.fields {
            let key = &features::py_name(spec.key);
            let mut cases: Vec<(ArgValue, Vec<String>)> = Vec::new();
            match &spec.kind {
                FieldKind::Choice { options, .. } => {
                    let ids: Vec<String> = options.iter().map(|o| o.id.to_owned()).collect();
                    cases.push((ArgValue::Str("zz_no_such_option".into()), ids.clone()));
                    cases.push((ArgValue::Int(1), ids));
                }
                FieldKind::Expr { dim, .. } => {
                    let mut want = vec!["expression".to_owned()];
                    if *dim == Dim::LENGTH {
                        want.push("mm".to_owned());
                    }
                    cases.push((ArgValue::Bool(true), want.clone()));
                    cases.push((ArgValue::Refs(vec![]), want));
                }
                FieldKind::Bool | FieldKind::FlipDirection => {
                    cases.push((ArgValue::Str("yes".into()), vec!["True or False".into()]));
                    cases.push((ArgValue::Int(1), vec!["True or False".into()]));
                }
                FieldKind::Int { min, max } => {
                    let r = format!("{min}..={max}");
                    if *max < i64::MAX {
                        cases.push((ArgValue::Int(max + 1), vec![r.clone()]));
                    }
                    cases.push((ArgValue::Bool(true), vec![r]));
                }
                FieldKind::Text => cases.push((ArgValue::Bool(true), vec!["a str".into()])),
                FieldKind::Selection { filter, .. } => {
                    let names = features::filter_names(*filter);
                    cases.push((ArgValue::Int(3), vec![names.clone()]));
                    cases.push((ArgValue::Str("xy".into()), vec![names.clone()]));
                    // An entity of a kind the field does not accept.
                    if let Some(bad) = [body, &origin_point]
                        .into_iter()
                        .find(|r| !filter.admits(r))
                    {
                        cases.push((ArgValue::Refs(vec![bad.clone()]), vec![names]));
                    }
                }
            }
            for (arg, wants) in cases {
                let shown = format!("{arg:?}");
                let (f, m) = field_error(conv(reg, key, arg));
                assert_eq!(&f, key, "{}.{key}: {m}", reg.kind);
                for w in &wants {
                    assert!(
                        m.contains(w.as_str()),
                        "{}.{key} = {shown}: `{m}` lacks `{w}`",
                        reg.kind
                    );
                }
                checked += 1;
            }
        }
    }
    assert!(checked > 200, "{checked} bad values checked");
    println!("{checked} bad values checked");
}

// ---- Done-when 5: numbers are literals in the internal unit ----------------------------------

#[test]
fn dw5_distance_30_and_30_mm_give_identical_features() {
    let mut fx = fixture();
    let reg = dialog::registration("solid.extrude").unwrap();
    let profile = ArgValue::Refs(vec![fx.pool[0].clone()]);
    let mut jsons = Vec::new();
    for d in [
        ArgValue::Int(30),
        ArgValue::Float(30.0),
        ArgValue::Str("30 mm".into()),
        ArgValue::Str("  30 mm ".into()),
    ] {
        let args = vec![
            ("profiles".to_owned(), profile.clone()),
            ("distance".to_owned(), d),
        ];
        let design = fx.doc.document().design();
        let cmds = features::add_command(
            reg,
            design,
            fx.doc.document().evaluated(),
            &args,
            None,
            &AddOptions::new(fx.root),
        )
        .unwrap();
        jsons.push(feature_json(added_feature(&cmds)));
        // Applied: the stored feature and its model parameter agree too.
        let id = feature_of(&fx.doc.apply("Extrude", cmds).unwrap());
        let design = fx.doc.document().design();
        let param = design
            .params()
            .iter()
            .find(|(_, p)| p.kind == amg_doc::ParamKind::Model { owner: id })
            .map(|(_, p)| p.expr.as_str().to_owned());
        assert_eq!(param.as_deref(), Some("30 mm"));
    }
    assert!(jsons.windows(2).all(|w| w[0] == w[1]), "{jsons:#?}");
    // Every length and angle field of every dialog: a number is the literal in mm / rad.
    let design = fx.doc.document().design();
    let mut n = 0;
    for reg in dialog::registrations() {
        for spec in &(reg.schema)().fields {
            let FieldKind::Expr { dim, .. } = spec.kind else {
                continue;
            };
            let (num, text) = match dim {
                d if d == Dim::LENGTH => (ArgValue::Int(30), "30 mm"),
                d if d == Dim::ANGLE => (ArgValue::Float(0.25), "0.25 rad"),
                _ => (ArgValue::Float(2.5), "2.5"),
            };
            let k = features::py_name(spec.key);
            let a = features::to_field_values(
                reg,
                FieldValues::default(),
                &[(k.clone(), num)],
                design,
                None,
            )
            .unwrap();
            let b = features::to_field_values(
                reg,
                FieldValues::default(),
                &[(k, ArgValue::Str(text.into()))],
                design,
                None,
            )
            .unwrap();
            assert_eq!(a, b, "{}.{}", reg.kind, spec.key.0);
            n += 1;
        }
    }
    assert!(n > 50, "{n} expression fields");
    println!("{n} expression fields: number == \"<number> <unit>\"");
}

#[test]
fn a_param_argument_writes_the_parameter_name() {
    let mut fx = fixture();
    let out = fx
        .doc
        .apply(
            "Add parameter",
            vec![Command::AddParam {
                name: "depth".into(),
                expr: "12 mm".into(),
                unit: None,
                comment: String::new(),
            }],
        )
        .unwrap();
    let CreatedId::Param(p) = created(&out)[0] else {
        panic!()
    };
    let reg = dialog::registration("solid.extrude").unwrap();
    let v = features::to_field_values(
        reg,
        FieldValues::default(),
        &[("distance".into(), ArgValue::Param(p))],
        fx.doc.document().design(),
        None,
    )
    .unwrap();
    assert_eq!(v.get("distance"), Some(&FieldValue::expr("depth")));
    assert!(matches!(
        features::to_field_values(
            reg,
            FieldValues::default(),
            &[("distance".into(), ArgValue::Param(amg_doc::ParamId(9999)))],
            fx.doc.document().design(),
            None,
        ),
        Err(ScriptError::NotFound { .. })
    ));
    let (f, m) = field_error(features::to_field_values(
        reg,
        FieldValues::default(),
        &[("distance".into(), ArgValue::Str("  ".into()))],
        fx.doc.document().design(),
        None,
    ));
    assert_eq!(f, "distance");
    assert!(m.contains("required"), "{m}");
    // `FieldKey` lookups are exact.
    assert!(
        features::to_field_values(
            reg,
            FieldValues::default(),
            &[("Distance".into(), ArgValue::Int(1))],
            fx.doc.document().design(),
            None,
        )
        .is_err()
    );
    let _ = FieldKey("distance");
}

// ---- Done-when 6: the sol01 golden extrudes rebuilt through the API (OCCT) -------------------

#[cfg(feature = "occt")]
mod occt {
    use super::*;

    /// `volume` of `tests/golden/solid/sol01_<case>.toml` and its relative tolerance.
    fn golden_volume(case: &str) -> (f64, f64) {
        let path = amg_testkit::golden_dir()
            .join("solid")
            .join(format!("sol01_{case}.toml"));
        let text = std::fs::read_to_string(&path).unwrap();
        let num = |key: &str| -> f64 {
            text.lines()
                .find_map(|l| l.strip_prefix(key)?.trim().strip_prefix('=').map(str::trim))
                .unwrap_or_else(|| panic!("{key} in {}", path.display()))
                .parse()
                .unwrap()
        };
        (num("volume "), num("rel "))
    }

    struct Builder {
        doc: ScriptDoc,
    }

    impl Builder {
        fn new() -> Builder {
            amg_script::link().unwrap();
            Builder {
                doc: ScriptDoc::new("sol01", common::jobs()),
            }
        }

        /// A sketch with rectangles `[x0, y0, x1, y1]` (and optional extra lines); its profiles.
        fn sketch(&mut self, rects: &[[f64; 4]], lines: &[[f64; 4]]) -> Vec<EntityRef> {
            let root = self.doc.document().design().root();
            let out = self
                .doc
                .apply(
                    "Sketch",
                    vec![sketch::new_command(PlaneInput::OriginXY, root, None)],
                )
                .unwrap();
            let sk = feature_of(&out);
            let mut ed = SketchEditor::open(self.doc.document().design(), sk).unwrap();
            for r in rects {
                ed.rectangle(Point2::new(r[0], r[1]), Point2::new(r[2], r[3]), false)
                    .unwrap();
            }
            for l in lines {
                ed.line(
                    sketch::PointArg::At(Point2::new(l[0], l[1])),
                    sketch::PointArg::At(Point2::new(l[2], l[3])),
                    false,
                )
                .unwrap();
            }
            ed.commit(&mut self.doc, "Edit Sketch").unwrap();
            let eval = self.doc.evaluated(&CancelToken::new()).unwrap();
            eval.sketch(SketchId(sk))
                .unwrap()
                .profiles
                .profiles
                .iter()
                .map(|p| sketch::profile_ref(sk, p))
                .collect()
        }

        fn extrude(
            &mut self,
            rects: &[[f64; 4]],
            lines: &[[f64; 4]],
            distance: f64,
            operation: &str,
            bodies: &[BodyId],
        ) -> FeatureId {
            let profiles = self.sketch(rects, lines);
            let reg = dialog::registration("solid.extrude").unwrap();
            let args = vec![
                ("profiles".to_owned(), ArgValue::Refs(profiles)),
                ("distance".to_owned(), ArgValue::Float(distance)),
                ("operation".to_owned(), ArgValue::Str(operation.into())),
                (
                    "bodies".to_owned(),
                    ArgValue::Refs(bodies.iter().map(|b| EntityRef::Body(*b)).collect()),
                ),
            ];
            let root = self.doc.document().design().root();
            let cmds = features::add_command(
                reg,
                self.doc.document().design(),
                self.doc.document().evaluated(),
                &args,
                None,
                &AddOptions::new(root),
            )
            .unwrap();
            feature_of(&self.doc.apply("Extrude", cmds).unwrap())
        }

        fn volume(&mut self, b: BodyId) -> f64 {
            let rep = amg_script::ops::properties(
                &mut self.doc,
                &amg_script::ops::BodyFilter::Ids(vec![b]),
                &CancelToken::new(),
            )
            .unwrap();
            rep.bodies[0].volume_mm3.unwrap()
        }
    }

    fn body0(f: FeatureId) -> BodyId {
        BodyId { origin: f, slot: 0 }
    }

    #[track_caller]
    fn check(case: &str, got: f64) {
        let (want, rel) = golden_volume(case);
        assert!(
            (got - want).abs() <= rel * want.abs().max(1.0),
            "{case}: volume {got}, golden {want} (rel {rel})"
        );
    }

    const PLATE: [f64; 4] = [0.0, 0.0, 40.0, 40.0];
    const INNER: [f64; 4] = [5.0, 5.0, 15.0, 25.0];

    #[test]
    fn dw6_sol01_goldens_rebuilt_through_add_command() {
        let mut b = Builder::new();
        let e = b.extrude(&[[0.0, 0.0, 10.0, 20.0]], &[], 30.0, "new_body", &[]);
        let v = b.volume(body0(e));
        check("new_body", v);
        for (case, op) in [
            ("join_box", "join"),
            ("cut_box", "cut"),
            ("intersect_box", "intersect"),
        ] {
            let mut b = Builder::new();
            let plate = body0(b.extrude(&[PLATE], &[], 10.0, "new_body", &[]));
            b.extrude(&[INNER], &[], 30.0, op, &[plate]);
            let v = b.volume(plate);
            check(case, v);
        }
        let mut b = Builder::new();
        let bar = body0(b.extrude(&[[0.0, 0.0, 100.0, 10.0]], &[], 10.0, "new_body", &[]));
        let cut = b.extrude(&[[60.0, -5.0, 70.0, 15.0]], &[], 20.0, "cut", &[bar]);
        let v0 = b.volume(bar);
        let v1 = b.volume(BodyId {
            origin: cut,
            slot: 1,
        });
        check("cut_split_piece0", v0);
        check("cut_split_piece1", v1);
        let mut b = Builder::new();
        let e = b.extrude(
            &[[0.0, 0.0, 10.0, 20.0]],
            &[[5.0, 0.0, 5.0, 20.0]],
            30.0,
            "new_body",
            &[],
        );
        let v = b.volume(body0(e));
        check("two_regions", v);
    }
}
