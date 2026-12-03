//! FEM-01: the `fem.study` record. Done-when items:
//! 1. round trip (`to_record`/`from_record`, `.amg` save→load→save with identical `design.json`),
//! 2. `SetExt` undo/redo, 3. out-of-date status rules, 4. pre-check table, 5. `TooNew`/`Decode`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::{Arc, OnceLock};

use amg_core::Vec3;
use amg_core::glam::DMat3;
use amg_doc::testing::{TestAddMesh, TestBox, TestCounter, TestParamBox};
use amg_doc::{
    BlobRef, BodyId, BodyProps, Command, CreatedId, Dependency, Design, Document, EntityRef, Expr,
    ExprSrc, ExtKey, ExtRecord, FeatureBox, FeatureId, ParamId, SaveOptions, assign_material, load,
    save,
};
use amg_features::sim::{
    BcDef, CaseSummary, LoadCaseDef, ResultSummary, ResultsHeader, STUDY_KIND, STUDY_VERSION,
    SimError, SimRef, Study, StudyStatus, StudyType, codes, delete_study_command, migrate_study,
    new_study_command, next_study_key, status_of, studies,
};
use amg_fem::Severity;
use amg_fem::mesh::SizeMode;
use amg_fem::model::{Axes, Constraint, ContactKind, Direction, Frame, Load, Target};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_materials::{Material, MaterialId, builtin};

// ---- fixtures ------------------------------------------------------------------------------

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn body(f: u64, slot: u32) -> BodyId {
    BodyId {
        origin: FeatureId(f),
        slot,
    }
}

fn mid(s: &str) -> MaterialId {
    MaterialId::parse(s).unwrap()
}

fn builtin_mat(local: &str) -> Arc<Material> {
    Arc::clone(
        builtin()
            .material(&mid(&format!("amg.builtin/{local}")))
            .unwrap(),
    )
}

fn fixed(name: &str, b: BodyId) -> BcDef<Constraint> {
    BcDef::new(
        name,
        vec![SimRef::Solid(EntityRef::Body(b))],
        Constraint::Fixed {
            target: Target::unresolved(),
            axes: Axes::ALL,
            frame: Frame::Global,
        },
    )
}

fn force(name: &str, b: BodyId, total: f64) -> BcDef<Load> {
    BcDef::new(
        name,
        vec![SimRef::Body(b)],
        Load::Force {
            target: Target::unresolved(),
            total,
            dir: Direction::Vector(Vec3::new(0.0, 0.0, -1.0)),
        },
    )
}

/// A static study on bodies `a` and `b`: 2 load cases, 5 BCs, a material override on `b`.
fn sample(a: BodyId, b: BodyId) -> Study {
    let mut s = Study::new("Bracket static", StudyType::Static);
    s.bodies = vec![a, b];
    s.materials.insert(b, mid("amg.builtin/petg.fff"));
    s.mesh.size = SizeMode::Absolute { mm: 1.0 / 3.0 };
    let c1 = &mut s.cases[0];
    c1.constraints.push(fixed("Fixed 1", a));
    c1.constraints.push(BcDef::new(
        "Pin 1",
        vec![SimRef::Body(b)],
        Constraint::Pin {
            target: Target::unresolved(),
            radial: true,
            tangential: false,
            axial: true,
        },
    ));
    c1.loads.push(force("Force 1", a, 100.0));
    let mut c2 = LoadCaseDef::new("Load Case 2");
    c2.constraints.push(BcDef::new(
        "Fixed 2",
        vec![SimRef::Solid(EntityRef::Body(a)), SimRef::Body(b)],
        Constraint::Fixed {
            target: Target::unresolved(),
            axes: Axes(0b101),
            // Exact entries (a libm `sin` could differ in the last bit between platforms).
            frame: Frame::Custom(DMat3::from_cols_array(&[
                0.6, 0.8, 0.0, -0.8, 0.6, 0.0, 0.0, 0.0, 1.0,
            ])),
        },
    ));
    c2.loads.push(BcDef::new(
        "Pressure 1",
        vec![SimRef::Body(b)],
        Load::Pressure {
            target: Target::unresolved(),
            p: 2.5,
        },
    ));
    s.cases.push(c2);
    s
}

fn results_header(hash: String) -> ResultsHeader {
    ResultsHeader {
        inputs_hash: hash,
        blob: BlobRef("ext/fem.study/1/results.bin".into()),
        summary: ResultSummary {
            cases: vec![CaseSummary {
                name: "Load Case 1".into(),
                max_displacement: 0.125,
                max_von_mises: 42.0,
                min_safety_factor: 1.5,
                reactions: Vec::new(),
            }],
            ..ResultSummary::default()
        },
        stats: Default::default(),
        quality: Default::default(),
        diagnostics: Vec::new(),
    }
}

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> TempDir {
        let p = std::env::temp_dir().join(format!("amg-fem01-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&p);
        std::fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn added_key(doc: &mut Document, cmd: Command) -> ExtKey {
    match &doc.apply(cmd).unwrap().created[..] {
        [CreatedId::Ext(k)] => k.clone(),
        other => panic!("{other:?}"),
    }
}

fn study_at(doc: &Document, key: &ExtKey) -> Study {
    Study::from_record(doc.design().ext(key).unwrap()).unwrap()
}

// ---- Done-when 1: round trips --------------------------------------------------------------

#[test]
fn record_round_trip_two_cases_five_bcs_material_override() {
    amg_features::sim::link();
    let s = sample(body(2, 0), body(3, 0));
    assert_eq!(s.cases.len(), 2);
    let bcs: usize = s
        .cases
        .iter()
        .map(|c| c.constraints.len() + c.loads.len())
        .sum();
    assert_eq!(bcs, 5);
    let r = s.to_record();
    assert_eq!((r.kind.as_str(), r.version), (STUDY_KIND, STUDY_VERSION));
    assert!(r.blobs.is_empty());
    let back = Study::from_record(&r).unwrap();
    assert_eq!(back, s);
    assert_eq!(back.to_record(), r);
    // Maps with struct keys are stored as pair arrays.
    assert_eq!(
        r.data["materials"],
        serde_json::json!([[{"origin": 3, "slot": 0}, "amg.builtin/petg.fff"]])
    );
    // With results, the blob is listed in the record.
    let mut solved = s.clone();
    solved.results = Some(results_header("ab".repeat(32)));
    let r = solved.to_record();
    assert_eq!(r.blobs, vec![BlobRef("ext/fem.study/1/results.bin".into())]);
    assert_eq!(Study::from_record(&r).unwrap(), solved);
}

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/sim_fixtures")
        .join(name)
}

#[test]
fn v1_fixture_decodes_and_reencodes_identically() {
    // Pins the v1 wire format: a schema change without a version bump fails here.
    // `AMG_BLESS=1` (never under CI) rewrites the fixture from `sample`.
    let path = fixture("study_v1.json");
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        let r = sample(body(2, 0), body(3, 0)).to_record();
        let mut text = serde_json::to_string_pretty(&r).unwrap();
        text.push('\n');
        std::fs::write(&path, text).unwrap();
    }
    let text = std::fs::read_to_string(&path).unwrap();
    let r: ExtRecord = serde_json::from_str(&text).unwrap();
    let s = Study::from_record(&r).unwrap();
    assert_eq!(s, sample(body(2, 0), body(3, 0)));
    assert_eq!(s.to_record(), r);
}

#[test]
fn amg_save_load_save_is_byte_identical() {
    let dir = TempDir::new("save");
    let mut doc = Document::new("fem");
    for m in [builtin_mat("pla.fff"), builtin_mat("petg.fff")] {
        doc.apply(Command::SetMaterial { material: m }).unwrap();
    }
    let s = sample(body(2, 0), body(3, 0));
    let (predicted, cmd) = new_study_command(doc.design(), &s);
    let key = added_key(&mut doc, cmd);
    assert_eq!(key, predicted);
    let mut s2 = Study::new("Modal", StudyType::Modal);
    s2.solver.modes = 12;
    let (_, cmd) = new_study_command(doc.design(), &s2);
    added_key(&mut doc, cmd);

    let design_json = |d: &Design| serde_json::to_vec(d).unwrap();
    let before = design_json(doc.design());
    let a = dir.0.join("a.amg");
    save(&a, &Arc::new(doc.design().clone()), &SaveOptions::default()).unwrap();
    let loaded = load(&a).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    assert_eq!(design_json(&loaded.design), before);
    let all = studies(&loaded.design);
    assert_eq!(all.len(), 2);
    assert_eq!(all[0].0, key);
    assert_eq!(all[0].1.as_ref().unwrap(), &s);
    assert_eq!(all[1].1.as_ref().unwrap(), &s2);
    let b = dir.0.join("b.amg");
    save(
        &b,
        &Arc::new(loaded.design.clone()),
        &SaveOptions::default(),
    )
    .unwrap();
    assert_eq!(design_json(&load(&b).unwrap().design), before);
}

// ---- Done-when 2: SetExt undo/redo ---------------------------------------------------------

#[test]
fn set_ext_edits_undo_redo_to_equal_records() {
    let mut doc = Document::new("fem");
    let v1 = sample(body(2, 0), body(3, 0));
    let (_, cmd) = new_study_command(doc.design(), &v1);
    let key = added_key(&mut doc, cmd);

    let mut v2 = v1.clone();
    v2.cases[1].loads.push(force("Force 2", body(3, 0), 50.0));
    doc.apply(v2.command(key.clone())).unwrap();
    let mut v3 = v2.clone();
    v3.name = "Renamed".into();
    v3.cases[0].constraints[0].suppressed = true;
    doc.apply(v3.command(key.clone())).unwrap();

    assert_eq!(study_at(&doc, &key), v3);
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v2);
    assert_eq!(doc.design().ext(&key).unwrap(), &v2.to_record());
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v1);
    assert!(doc.redo());
    assert_eq!(study_at(&doc, &key), v2);
    assert!(doc.redo());
    assert_eq!(study_at(&doc, &key), v3);

    doc.apply(delete_study_command(key.clone())).unwrap();
    assert!(doc.design().ext(&key).is_none());
    assert!(studies(doc.design()).is_empty());
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v3);
    // Undoing the creation removes the record.
    while doc.undo() {}
    assert!(doc.design().ext(&key).is_none());
}

#[test]
fn next_study_key_never_reuses_a_deleted_key() {
    let mut doc = Document::new("fem");
    let s = Study::new("s", StudyType::Static);
    let mut seen = Vec::new();
    for _ in 0..3 {
        let (predicted, cmd) = new_study_command(doc.design(), &s);
        let key = added_key(&mut doc, cmd);
        assert_eq!(key, predicted);
        assert_eq!(key.kind, STUDY_KIND);
        assert!(!seen.contains(&key));
        doc.apply(delete_study_command(key.clone())).unwrap();
        seen.push(key);
    }
    let fresh = next_study_key(doc.design());
    assert!(seen.iter().all(|k| k.id < fresh.id));
}

// ---- Done-when 3: out-of-date status --------------------------------------------------------

/// A parametric box (`w` × 10 × 10) whose body a downstream `test.counter` modifies, so the
/// body's producer is the counter and the box is upstream of it. Material PLA.
struct Rig {
    doc: Document,
    w: ParamId,
    boxf: FeatureId,
    reader: FeatureId,
    key: ExtKey,
}

impl Rig {
    fn new() -> Rig {
        amg_doc::testing::link();
        let mut d = Design::new("fem status");
        let root = d.root();
        let w = d.add_param("w", "10 mm", None, "").unwrap();
        let boxf = d
            .add_feature(
                None,
                FeatureBox::new(TestParamBox {
                    size: [
                        Expr::Param(w),
                        Expr::Inline(ExprSrc("10 mm".into())),
                        Expr::Inline(ExprSrc("10 mm".into())),
                    ],
                }),
                root,
                None,
            )
            .unwrap();
        let reader = d
            .add_feature(
                None,
                FeatureBox::new(TestCounter {
                    deps: vec![Dependency::Body(body(boxf.0, 0))],
                    value: 1,
                    fail: false,
                }),
                root,
                None,
            )
            .unwrap();
        let mut doc = Document::from_design(d);
        for c in assign_material(doc.design(), &[body(boxf.0, 0)], &builtin_mat("pla.fff")) {
            doc.apply(c).unwrap();
        }
        doc.recompute_blocking(jobs()).unwrap();
        let mut s = Study::new("Static 1", StudyType::Static);
        s.bodies = vec![body(boxf.0, 0)];
        s.cases[0]
            .constraints
            .push(fixed("Fixed 1", body(boxf.0, 0)));
        s.cases[0]
            .loads
            .push(force("Force 1", body(boxf.0, 0), 10.0));
        let (_, cmd) = new_study_command(doc.design(), &s);
        let mut rig = Rig {
            doc,
            w,
            boxf,
            reader,
            key: ExtKey {
                kind: STUDY_KIND.into(),
                id: 0,
            },
        };
        rig.key = added_key(&mut rig.doc, cmd);
        rig.mark_solved();
        rig
    }

    fn body(&self) -> BodyId {
        body(self.boxf.0, 0)
    }

    fn study(&self) -> Study {
        study_at(&self.doc, &self.key)
    }

    fn set_study(&mut self, s: &Study) {
        self.doc.apply(s.command(self.key.clone())).unwrap();
    }

    /// Stores a results header with the current inputs hash (what FEM-17 will do).
    fn mark_solved(&mut self) {
        let mut s = self.study();
        let h = s.inputs_hash(self.doc.design(), self.doc.evaluated());
        s.results = Some(results_header(h));
        self.set_study(&s);
        assert_eq!(self.status(), StudyStatus::Solved);
    }

    fn status(&self) -> StudyStatus {
        self.study().status(self.doc.design(), self.doc.evaluated())
    }

    fn set_w(&mut self, expr: &str) {
        self.doc
            .apply(Command::SetParamExpr {
                id: self.w,
                expr: expr.into(),
            })
            .unwrap();
        self.doc.recompute_blocking(jobs()).unwrap();
    }

    fn edit_study(&mut self, f: impl FnOnce(&mut Study)) {
        let mut s = self.study();
        f(&mut s);
        self.set_study(&s);
    }
}

#[test]
fn not_solved_without_results() {
    let s = Study::new("s", StudyType::Static);
    let d = Design::new("x");
    let e = amg_doc::Evaluated::default();
    assert_eq!(s.status(&d, &e), StudyStatus::NotSolved);
}

#[test]
fn body_key_follows_the_last_writer_and_its_upstream_inputs() {
    let mut r = Rig::new();
    let k0 = r.doc.evaluated().body_key(r.body()).unwrap();
    // The counter modifies the box's body, so the body's key is the counter's node key.
    assert_eq!(Some(k0), r.doc.evaluated().node(r.reader).unwrap().key);
    assert_ne!(Some(k0), r.doc.evaluated().node(r.boxf).unwrap().key);
    r.set_w("12 mm");
    let k1 = r.doc.evaluated().body_key(r.body()).unwrap();
    assert_ne!(k0, k1, "an upstream parameter changes the body key");
    r.set_w("10 mm");
    assert_eq!(r.doc.evaluated().body_key(r.body()), Some(k0));
    assert_eq!(r.doc.evaluated().body_key(body(999, 0)), None);
}

#[test]
fn upstream_feature_parameter_flips_to_out_of_date_and_back() {
    let mut r = Rig::new();
    r.set_w("12 mm");
    assert_eq!(r.status(), StudyStatus::OutOfDate);
    // Same inputs again (cache key is a pure function of them): the results match again.
    r.set_w("10 mm");
    assert_eq!(r.status(), StudyStatus::Solved);
}

#[test]
fn material_change_flips_to_out_of_date() {
    let mut r = Rig::new();
    for c in assign_material(r.doc.design(), &[r.body()], &builtin_mat("petg.fff")) {
        r.doc.apply(c).unwrap();
    }
    assert_eq!(r.status(), StudyStatus::OutOfDate);
    r.mark_solved();
    // A study material override counts as well.
    r.doc
        .apply(Command::SetMaterial {
            material: builtin_mat("pla.fff"),
        })
        .unwrap();
    let b = r.body();
    r.edit_study(|s| {
        s.materials.insert(b, mid("amg.builtin/pla.fff"));
    });
    assert_eq!(r.status(), StudyStatus::OutOfDate);
    r.mark_solved();
    // A material value edit (same id, new content) counts too.
    let mut pla = (*builtin_mat("pla.fff")).clone();
    pla.revision += 1;
    pla.density = amg_core::units::Density::from_canonical(pla.density.get() * 1.01);
    r.doc
        .apply(Command::SetMaterial {
            material: Arc::new(pla),
        })
        .unwrap();
    assert_eq!(r.status(), StudyStatus::OutOfDate);
}

#[test]
fn any_bc_or_setting_edit_flips_to_out_of_date() {
    let b = Rig::new().body();
    type Edit = Box<dyn Fn(&mut Study)>;
    let edits: Vec<(&str, Edit)> = vec![
        (
            "force value",
            Box::new(|s| {
                if let Load::Force { total, .. } = &mut s.cases[0].loads[0].item {
                    *total = 11.0;
                }
            }),
        ),
        (
            "suppress constraint",
            Box::new(|s| s.cases[0].constraints[0].suppressed = true),
        ),
        (
            "constraint axes",
            Box::new(|s| {
                if let Constraint::Fixed { axes, .. } = &mut s.cases[0].constraints[0].item {
                    *axes = Axes(0b011);
                }
            }),
        ),
        (
            "load target",
            Box::new(move |s| s.cases[0].loads[0].targets.push(SimRef::Body(b))),
        ),
        (
            "add load",
            Box::new(move |s| s.cases[0].loads.push(force("Force 2", b, 1.0))),
        ),
        (
            "add load case",
            Box::new(|s| s.cases.push(LoadCaseDef::new("Load Case 2"))),
        ),
        ("mesh size", Box::new(|s| s.mesh.growth = 1.4)),
        ("solver", Box::new(|s| s.solver.modes = 4)),
        (
            "contacts",
            Box::new(|s| s.contacts.default_kind = ContactKind::Separation),
        ),
        ("study type", Box::new(|s| s.kind = StudyType::Modal)),
    ];
    for (what, edit) in edits {
        let mut r = Rig::new();
        r.edit_study(|s| edit(s));
        assert_eq!(r.status(), StudyStatus::OutOfDate, "{what}");
    }
}

#[test]
fn ui_only_edits_keep_the_results_current() {
    let mut r = Rig::new();
    r.edit_study(|s| s.name = "Renamed study".into());
    assert_eq!(r.status(), StudyStatus::Solved);
    r.edit_study(|s| s.cases[0].loads[0].name = "Push".into());
    assert_eq!(r.status(), StudyStatus::Solved);
    // Body props that are not inputs (name, opacity) don't count either.
    let b = r.body();
    let mut props = r.doc.design().body_props(b);
    props.name = Some("Bracket".into());
    props.opacity = 0.5;
    r.doc
        .apply(Command::SetBodyProps { body: b, props })
        .unwrap();
    assert_eq!(r.status(), StudyStatus::Solved);
    // A recompute with nothing changed keeps it current as well.
    r.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(r.status(), StudyStatus::Solved);
}

#[test]
fn hash_is_hex_blake3_and_independent_of_result_contents() {
    let r = Rig::new();
    let s = r.study();
    let h = s.inputs_hash(r.doc.design(), r.doc.evaluated());
    assert_eq!(h.len(), 64);
    assert!(h.bytes().all(|c| c.is_ascii_hexdigit()));
    let mut t = s.clone();
    t.results = None;
    assert_eq!(t.inputs_hash(r.doc.design(), r.doc.evaluated()), h);
}

// ---- Done-when 4: pre-check table ----------------------------------------------------------

/// Two bodies: A (solid box, PLA) and B (mesh, PETG), hidden mesh bodies H (PETG) and U (no
/// material); a valid static study on the visible bodies fixing both and loading A.
struct Pre {
    doc: Document,
    a: BodyId,
    b: BodyId,
    h: BodyId,
    u: BodyId,
}

impl Pre {
    fn new() -> Pre {
        amg_doc::testing::link();
        let mut d = Design::new("precheck");
        let root = d.root();
        let fa = d
            .add_feature(
                None,
                FeatureBox::new(TestBox {
                    size: [10.0, 10.0, 10.0],
                }),
                root,
                None,
            )
            .unwrap();
        let fb = d
            .add_feature(
                None,
                FeatureBox::new(TestAddMesh {
                    bodies: 3,
                    label: "m".into(),
                }),
                root,
                None,
            )
            .unwrap();
        let mut doc = Document::from_design(d);
        let (a, b, h, u) = (body(fa.0, 0), body(fb.0, 0), body(fb.0, 1), body(fb.0, 2));
        for c in assign_material(doc.design(), &[a], &builtin_mat("pla.fff")) {
            doc.apply(c).unwrap();
        }
        for c in assign_material(doc.design(), &[b, h], &builtin_mat("petg.fff")) {
            doc.apply(c).unwrap();
        }
        for hidden in [h, u] {
            doc.apply(Command::SetBodyProps {
                body: hidden,
                props: BodyProps {
                    visible: false,
                    ..doc.design().body_props(hidden)
                },
            })
            .unwrap();
        }
        doc.recompute_blocking(jobs()).unwrap();
        Pre { doc, a, b, h, u }
    }

    fn base(&self) -> Study {
        let mut s = Study::new("Static", StudyType::Static);
        s.cases[0].constraints.push(fixed("Fixed A", self.a));
        s.cases[0].constraints.push(fixed("Fixed B", self.b));
        s.cases[0].loads.push(force("Force A", self.a, 100.0));
        s
    }

    fn codes(&self, s: &Study) -> Vec<(String, Severity)> {
        s.precheck(self.doc.design(), self.doc.evaluated())
            .into_iter()
            .map(|d| (d.code, d.severity))
            .collect()
    }
}

#[test]
fn study_bodies_resolves_all_visible_listed_excluded_and_missing() {
    let p = Pre::new();
    let (d, e) = (p.doc.design(), p.doc.evaluated());
    let mut s = Study::new("s", StudyType::Static);
    assert_eq!(s.study_bodies(d, e), vec![p.a, p.b], "all visible bodies");
    s.excluded = vec![p.a];
    assert_eq!(s.study_bodies(d, e), vec![p.b]);
    s.bodies = vec![p.h, body(999, 0), p.b, p.a];
    assert_eq!(
        s.study_bodies(d, e),
        vec![p.b, p.h],
        "listed hidden bodies stay, missing and excluded ones go"
    );
}

#[test]
fn precheck_table() {
    use Severity::{Error, Warning};
    let p = Pre::new();
    let (a, b, u) = (p.a, p.b, p.u);
    let petg = mid("amg.builtin/petg.fff");
    type Edit<'a> = Box<dyn Fn(&mut Study) + 'a>;
    type Row<'a> = (&'a str, Edit<'a>, Vec<(&'a str, Severity)>);
    let rows: Vec<Row<'_>> = vec![
        ("valid study", Box::new(|_| {}), vec![]),
        (
            "no bodies",
            Box::new(move |s| s.excluded = vec![a, b]),
            vec![
                (codes::NO_BODIES, Error),
                // Every BC now acts outside the study.
                (codes::TARGET_OUTSIDE_STUDY, Error),
                (codes::TARGET_OUTSIDE_STUDY, Error),
                (codes::TARGET_OUTSIDE_STUDY, Error),
            ],
        ),
        (
            "unassigned material",
            Box::new(move |s| {
                s.bodies = vec![a, b, u];
                s.cases[0].constraints.push(fixed("Fixed U", u));
            }),
            vec![(codes::UNASSIGNED_MATERIAL, Error)],
        ),
        (
            "unknown study material",
            Box::new(move |s| {
                s.materials.insert(a, mid("amg.builtin/not-in-design"));
            }),
            vec![(codes::UNKNOWN_MATERIAL, Error)],
        ),
        (
            "study material override in the design",
            Box::new(move |s| {
                s.materials.insert(a, petg.clone());
            }),
            vec![],
        ),
        (
            "no constraint on a body, automatic contacts on",
            Box::new(|s| {
                s.cases[0].constraints.remove(1);
            }),
            vec![(codes::UNCONSTRAINED_BODY, Warning)],
        ),
        (
            "no constraint on a body, automatic contacts off",
            Box::new(|s| {
                s.contacts.auto = false;
                s.cases[0].constraints.remove(1);
            }),
            vec![(codes::UNCONSTRAINED_BODY, Error)],
        ),
        (
            "a suppressed constraint does not hold",
            Box::new(|s| {
                s.contacts.auto = false;
                s.cases[0].constraints[1].suppressed = true;
            }),
            vec![(codes::UNCONSTRAINED_BODY, Error)],
        ),
        (
            "a manual contact to a held body holds",
            Box::new(move |s| {
                s.contacts.auto = false;
                s.cases[0].constraints.remove(1);
                s.contacts
                    .manual
                    .push((SimRef::Body(a), SimRef::Body(b), ContactKind::Bonded));
            }),
            vec![],
        ),
        (
            "no constraints at all",
            Box::new(|s| s.cases[0].constraints.clear()),
            vec![
                (codes::UNCONSTRAINED_BODY, Error),
                (codes::UNCONSTRAINED_BODY, Error),
            ],
        ),
        (
            "empty target",
            Box::new(|s| s.cases[0].loads[0].targets.clear()),
            vec![(codes::EMPTY_TARGET, Error)],
        ),
        (
            "empty constraint target",
            Box::new(|s| {
                s.contacts.auto = false;
                s.cases[0].constraints[1].targets.clear();
            }),
            vec![
                (codes::EMPTY_TARGET, Error),
                (codes::UNCONSTRAINED_BODY, Error),
            ],
        ),
        (
            "suppressed items are not checked",
            Box::new(|s| {
                s.cases[0].loads.push(BcDef {
                    suppressed: true,
                    ..force("Off", body(999, 0), 1.0)
                });
                s.cases[0].loads[1].targets.clear();
            }),
            vec![],
        ),
        (
            "gravity needs no target",
            Box::new(|s| {
                s.cases[0].loads[0] = BcDef::new(
                    "Gravity",
                    vec![],
                    Load::Gravity {
                        accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
                    },
                );
            }),
            vec![],
        ),
        (
            "target outside the study",
            Box::new(move |s| s.excluded = vec![b]),
            vec![(codes::TARGET_OUTSIDE_STUDY, Error)],
        ),
        (
            "no loads",
            Box::new(|s| s.cases[0].loads.clear()),
            vec![(codes::NO_LOADS, Error)],
        ),
        (
            "no load case",
            Box::new(|s| s.cases.clear()),
            vec![(codes::NO_LOAD_CASE, Error)],
        ),
        (
            "missing listed body",
            Box::new(move |s| s.bodies = vec![a, b, body(999, 0)]),
            vec![(codes::MISSING_BODY, Warning)],
        ),
        (
            "modal: free-free and unloaded is fine",
            Box::new(|s| {
                s.kind = StudyType::Modal;
                s.cases[0].constraints.clear();
                s.cases[0].loads.clear();
            }),
            vec![],
        ),
        (
            "thermal: needs a thermal case, no structural checks",
            Box::new(|s| {
                s.kind = StudyType::Thermal;
                s.cases.clear();
            }),
            vec![(codes::NO_THERMAL_CASE, Error)],
        ),
    ];
    for (what, edit, expected) in rows {
        let mut s = p.base();
        edit(&mut s);
        let mut got = p.codes(&s);
        let mut want: Vec<(String, Severity)> = expected
            .into_iter()
            .map(|(c, sev)| (c.to_owned(), sev))
            .collect();
        got.sort();
        want.sort();
        assert_eq!(got, want, "{what}");
    }
}

#[test]
fn precheck_unassigned_material_and_material_without_elastic_data() {
    let mut p = Pre::new();
    let s = p.base();
    // Unassign B's material (design-level): one named error about B.
    let mut props = p.doc.design().body_props(p.b);
    props.material = None;
    p.doc
        .apply(Command::SetBodyProps {
            body: p.b,
            props: props.clone(),
        })
        .unwrap();
    let diags = s.precheck(p.doc.design(), p.doc.evaluated());
    assert_eq!(diags.len(), 1, "{diags:?}");
    assert_eq!(diags[0].code, codes::UNASSIGNED_MATERIAL);
    assert_eq!(diags[0].severity, Severity::Error);
    assert_eq!(
        diags[0].target.as_deref(),
        Some(format!("Body {}.0", p.b.origin.0).as_str())
    );
    // A study override fixes it without touching the design.
    let mut s2 = s.clone();
    s2.materials.insert(p.b, mid("amg.builtin/pla.fff"));
    assert!(s2.precheck(p.doc.design(), p.doc.evaluated()).is_empty());

    // A material without mechanical data: an error for structural studies only.
    let mut bare = (*builtin_mat("pla.fff")).clone();
    bare.id = mid("test/bare");
    bare.mechanical = None;
    p.doc
        .apply(Command::SetMaterial {
            material: Arc::new(bare),
        })
        .unwrap();
    let mut s3 = s.clone();
    s3.materials.insert(p.b, mid("test/bare"));
    let got: BTreeSet<_> = s3
        .precheck(p.doc.design(), p.doc.evaluated())
        .into_iter()
        .map(|d| d.code)
        .collect();
    assert_eq!(got, BTreeSet::from([codes::MATERIAL_NO_ELASTIC.to_owned()]));
    s3.kind = StudyType::Thermal;
    s3.thermal.push(amg_fem::thermal::ThermalCase {
        name: "T".into(),
        bcs: Vec::new(),
    });
    assert!(s3.precheck(p.doc.design(), p.doc.evaluated()).is_empty());
}

#[test]
fn precheck_names_bodies_and_bcs() {
    let mut p = Pre::new();
    let mut props = p.doc.design().body_props(p.b);
    props.name = Some("Lever".into());
    p.doc
        .apply(Command::SetBodyProps { body: p.b, props })
        .unwrap();
    let mut s = p.base();
    s.contacts.auto = false;
    s.cases[0].constraints.remove(1);
    s.cases[0].loads[0].targets.clear();
    let diags = s.precheck(p.doc.design(), p.doc.evaluated());
    let unc = diags
        .iter()
        .find(|d| d.code == codes::UNCONSTRAINED_BODY)
        .unwrap();
    assert_eq!(unc.target.as_deref(), Some("Lever"));
    assert!(unc.message.contains("Lever"), "{}", unc.message);
    let empty = diags
        .iter()
        .find(|d| d.code == codes::EMPTY_TARGET)
        .unwrap();
    assert_eq!(empty.target.as_deref(), Some("Load Case 1 / Force A"));
}

// ---- Done-when 5: TooNew, Decode, registration ---------------------------------------------

#[test]
fn v2_fixture_is_too_new() {
    let r: ExtRecord =
        serde_json::from_str(&std::fs::read_to_string(fixture("study_v2.json")).unwrap()).unwrap();
    assert_eq!(r.version, 2);
    assert!(matches!(Study::from_record(&r), Err(SimError::TooNew(2))));
}

#[test]
fn garbled_fixtures_give_decode_without_panic() {
    let text = std::fs::read_to_string(fixture("study_garbled.json")).unwrap();
    let cases: Vec<serde_json::Value> = serde_json::from_str(&text).unwrap();
    assert!(cases.len() >= 8);
    for (i, data) in cases.into_iter().enumerate() {
        let r = ExtRecord {
            kind: STUDY_KIND.into(),
            version: 1,
            data,
            blobs: Vec::new(),
        };
        let res = Study::from_record(&r);
        assert!(matches!(res, Err(SimError::Decode(_))), "case {i}: {res:?}");
    }
    let good = sample(body(2, 0), body(3, 0)).to_record();
    let v0 = ExtRecord {
        version: 0,
        ..good.clone()
    };
    assert!(matches!(Study::from_record(&v0), Err(SimError::Decode(_))));
    let wrong_kind = ExtRecord {
        kind: "am.print_setup".into(),
        ..good
    };
    assert!(matches!(
        Study::from_record(&wrong_kind),
        Err(SimError::Decode(_))
    ));
}

#[test]
fn undecodable_records_in_a_design_are_listed_as_invalid() {
    let mut doc = Document::new("fem");
    let (_, cmd) = new_study_command(doc.design(), &Study::new("ok", StudyType::Static));
    added_key(&mut doc, cmd);
    let bad = ExtRecord {
        kind: STUDY_KIND.into(),
        version: 1,
        data: serde_json::json!({"name": 5}),
        blobs: Vec::new(),
    };
    let bad_key = added_key(&mut doc, Command::AddExt { record: bad });
    let future = ExtRecord {
        version: 7,
        ..sample(body(2, 0), body(3, 0)).to_record()
    };
    let future_key = added_key(&mut doc, Command::AddExt { record: future });
    let all = studies(doc.design());
    assert_eq!(all.len(), 3);
    assert!(all[0].1.is_ok());
    assert_eq!(all[1].0, bad_key);
    assert!(matches!(all[1].1, Err(SimError::Decode(_))));
    assert_eq!(all[2].0, future_key);
    assert!(matches!(all[2].1, Err(SimError::TooNew(7))));
    let e = doc.evaluated();
    assert_eq!(
        status_of(&all[0].1, doc.design(), e),
        StudyStatus::NotSolved
    );
    assert!(matches!(
        status_of(&all[2].1, doc.design(), e),
        StudyStatus::Invalid(m) if m.contains("v7")
    ));
}

#[test]
fn extension_is_registered_with_a_migration_stub() {
    amg_features::sim::link();
    let reg = amg_doc::ext_registration(STUDY_KIND).expect("fem.study registered");
    assert_eq!(reg.version, STUDY_VERSION);
    let v = serde_json::json!({"x": 1});
    assert_eq!((reg.migrate)(1, v.clone()).unwrap(), v);
    assert!(migrate_study(2, v.clone()).is_err());
    assert!(migrate_study(0, v).is_err());
    assert_eq!(
        amg_doc::ext_registrations()
            .filter(|r| r.kind == STUDY_KIND)
            .count(),
        1
    );
}

// ---- cost: status and pre-check run on the UI thread (busy-feedback rule: < 100 ms) ---------

#[test]
fn status_and_precheck_are_cheap_on_a_large_study() {
    let p = Pre::new();
    let mut s = p.base();
    for c in 0..20 {
        let mut case = LoadCaseDef::new(&format!("Case {c}"));
        for i in 0..25 {
            case.constraints.push(fixed(&format!("Fixed {i}"), p.a));
            case.constraints.push(fixed(&format!("Fixed B{i}"), p.b));
            case.loads
                .push(force(&format!("Force {i}"), p.a, f64::from(i)));
        }
        s.cases.push(case);
    }
    let (d, e) = (p.doc.design(), p.doc.evaluated());
    let t = std::time::Instant::now();
    let h = s.inputs_hash(d, e);
    let t_hash = t.elapsed();
    let t = std::time::Instant::now();
    let diags = s.precheck(d, e);
    let t_pre = t.elapsed();
    let t = std::time::Instant::now();
    let r = s.to_record();
    let back = Study::from_record(&r).unwrap();
    let t_rt = t.elapsed();
    assert_eq!(h.len(), 64);
    assert!(diags.is_empty(), "{diags:?}");
    assert_eq!(back, s);
    eprintln!(
        "1500 BCs: inputs_hash {t_hash:?}, precheck {t_pre:?}, to_record+from_record {t_rt:?}"
    );
    for (what, dt) in [("hash", t_hash), ("precheck", t_pre), ("round trip", t_rt)] {
        assert!(dt.as_millis() < 100, "{what} took {dt:?}");
    }
}
