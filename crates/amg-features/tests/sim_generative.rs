//! GEN-01: the `gen.study` record. Done-when items:
//! 1. round trip (`to_record`/`from_record`, `.amg` save→load→save with identical `design.json`),
//! 2. `SetExt` undo/redo, 3. out-of-date rules, 4. precheck table, 5. `TooNew`/`Decode`.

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

use amg_core::{Aabb3, Dir3, Plane, Point3, Vec3};
use amg_doc::testing::{TestAddMesh, TestBox, TestCounter, TestParamBox};
use amg_doc::{
    BlobRef, BodyGeom, BodyId, Command, ConstructionGeom, ConstructionId, CreatedId, Dependency,
    Design, Document, EntityRef, EvalBody, Evaluated, Expr, ExprSrc, ExtKey, ExtRecord, FeatureBox,
    FeatureId, OriginItem, ParamId, SaveOptions, TopoKind, TopoName, TopoRef, load, save,
};
use amg_features::sim::generative::{
    GEN_STUDY_KIND, GEN_STUDY_VERSION, GenError, GenKind, GenStudy, MemoryBudget, OutcomeHeader,
    OutcomeState, SpaceBodyDef, SymmetryDef, SymmetryIssue, codes, delete_gen_study_command,
    gen_studies, migrate_gen_study, new_gen_study_command, next_gen_study_key,
};
use amg_features::sim::{BcDef, LoadCaseDef, SimRef};
use amg_fem::Severity;
use amg_fem::model::{Axes, Constraint, Direction, Frame, Load, Target};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_materials::{Material, MaterialId, builtin};
use amg_topopt::grid::{MAX_VOXELS, Resolution};
use amg_topopt::opt::{
    Limits, Manufacturing, MassTarget, Objective, OutcomeMetrics, OutcomeStatus,
};
use amg_topopt::{Axis, AxisDir};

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

const ALSI: &str = "amg.builtin/alsi10mg.lpbf";
const TI: &str = "amg.builtin/ti6al4v.lpbf";
/// Built-in PLA has no yield strength (datasheet gives none).
const PLA: &str = "amg.builtin/pla.fff";

fn builtin_mat(id: &str) -> Arc<Material> {
    Arc::clone(builtin().material(&mid(id)).unwrap())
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

fn face_of(b: BodyId) -> SimRef {
    SimRef::Solid(EntityRef::Topo(TopoRef {
        body: b,
        kind: TopoKind::Face,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key: 1,
    }))
}

fn unrestricted(t: f64) -> Manufacturing {
    Manufacturing::Unrestricted {
        min_thickness: Some(t),
    }
}

/// 2 preserves (`p1`, `p2`), 1 obstacle (`ob`), 1 symmetry plane, 2 load cases, 2 materials and
/// 2 methods.
fn sample(p1: BodyId, p2: BodyId, ob: BodyId) -> GenStudy {
    let mut s = GenStudy::new("Bracket generative");
    s.preserves = vec![
        SpaceBodyDef::new(p1),
        SpaceBodyDef {
            body: p2,
            offset: 0.5,
        },
    ];
    s.obstacles = vec![SpaceBodyDef {
        body: ob,
        offset: 2.0,
    }];
    s.symmetry = vec![SymmetryDef {
        axis: Axis::X,
        at: 0.0,
        source: Some(EntityRef::Origin(OriginItem::YZPlane)),
    }];
    s.bounds = Some(Aabb3::new(
        Point3::new(-50.0, -20.0, 0.0),
        Point3::new(50.0, 20.0, 40.0),
    ));
    s.objective = Objective::MaxStiffness {
        mass_target: MassTarget::Fraction(0.25),
    };
    s.limits.max_displacement = Some(0.4);
    s.methods = vec![
        Manufacturing::Additive {
            build: AxisDir::PLUS_Z,
            // Exact radians of 50° are not needed; a short binary fraction keeps the JSON short.
            overhang: 0.875,
            min_thickness: 2.5,
        },
        unrestricted(3.0),
    ];
    s.materials = vec![mid(ALSI), mid(TI)];
    s.resolution = Resolution::Voxels(500_000);
    s.settings.max_iter = 80;
    let c1 = &mut s.cases[0];
    c1.constraints.push(fixed("Fixed bolts", p1));
    c1.loads.push(force("Push", p2, 250.0));
    let mut c2 = LoadCaseDef::new("Side load");
    c2.constraints.push(fixed("Fixed bolts", p1));
    c2.loads.push(BcDef::new(
        "Side",
        vec![face_of(p2)],
        Load::Pressure {
            target: Target::unresolved(),
            p: 1.5,
        },
    ));
    c2.loads.push(BcDef::new(
        "Gravity",
        vec![],
        Load::Gravity {
            accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
        },
    ));
    s.cases.push(c2);
    s
}

fn header(id: u32, material: &str, method: u32, hash: String) -> OutcomeHeader {
    OutcomeHeader {
        id,
        material: mid(material),
        method,
        status: OutcomeStatus::Converged,
        metrics: OutcomeMetrics {
            mass: 1.25e-4,
            volume: 46_000.0,
            compliance: vec![12.5, 3.25],
            max_von_mises: vec![88.0, 41.5],
            min_safety_factor: 3.0,
            max_displacement: vec![0.125, 0.0625],
            first_frequency_hz: None,
        },
        iterations: 80,
        inputs_hash: hash,
        blob: BlobRef(format!("ext/gen.study/1/outcome-{id}.bin")),
        blob_hash: "cd".repeat(32),
        validation: None,
    }
}

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> TempDir {
        let p = std::env::temp_dir().join(format!("amg-gen01-{tag}-{}", std::process::id()));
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

fn study_at(doc: &Document, key: &ExtKey) -> GenStudy {
    GenStudy::from_record(doc.design().ext(key).unwrap()).unwrap()
}

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/sim_fixtures")
        .join(name)
}

fn bless() -> bool {
    std::env::var("AMG_BLESS").is_ok_and(|v| v == "1")
}

fn sample_default() -> GenStudy {
    sample(body(2, 0), body(3, 0), body(4, 0))
}

// ---- Done-when 1: round trips --------------------------------------------------------------

#[test]
fn record_round_trip_full_study() {
    amg_features::sim::generative::link();
    let s = sample_default();
    assert_eq!(
        (
            s.preserves.len(),
            s.obstacles.len(),
            s.symmetry.len(),
            s.cases.len(),
            s.materials.len(),
            s.methods.len()
        ),
        (2, 1, 1, 2, 2, 2)
    );
    let r = s.to_record();
    assert_eq!(
        (r.kind.as_str(), r.version),
        (GEN_STUDY_KIND, GEN_STUDY_VERSION)
    );
    assert!(r.blobs.is_empty());
    let back = GenStudy::from_record(&r).unwrap();
    assert_eq!(back, s);
    assert_eq!(back.to_record(), r);
    // JSON text round trip as well (what the container stores).
    let text = serde_json::to_string(&r).unwrap();
    let r2: ExtRecord = serde_json::from_str(&text).unwrap();
    assert_eq!(GenStudy::from_record(&r2).unwrap(), s);
    assert_eq!(serde_json::to_string(&r2).unwrap(), text);

    // With outcomes, their blobs are listed in the record.
    let mut done = s.clone();
    done.outcomes.push(header(1, ALSI, 0, "ab".repeat(32)));
    done.outcomes.push(header(2, TI, 1, "ef".repeat(32)));
    let r = done.to_record();
    assert_eq!(
        r.blobs,
        vec![
            BlobRef("ext/gen.study/1/outcome-1.bin".into()),
            BlobRef("ext/gen.study/1/outcome-2.bin".into())
        ]
    );
    assert_eq!(GenStudy::from_record(&r).unwrap(), done);
    assert_eq!(done.next_outcome_id(), 3);
    assert_eq!(done.outcome(2).unwrap().material, mid(TI));
    assert!(done.outcome(7).is_none());
}

#[test]
fn v1_fixture_decodes_and_reencodes_identically() {
    // Pins the v1 wire format: a schema change without a version bump fails here.
    // `AMG_BLESS=1` (never under CI) rewrites the fixture from `sample`.
    let path = fixture("gen_study_v1.json");
    let mut s = sample_default();
    s.outcomes.push(header(1, ALSI, 0, "ab".repeat(32)));
    if bless() {
        let mut text = serde_json::to_string_pretty(&s.to_record()).unwrap();
        text.push('\n');
        std::fs::write(&path, text).unwrap();
    }
    let text = std::fs::read_to_string(&path).unwrap();
    let r: ExtRecord = serde_json::from_str(&text).unwrap();
    let back = GenStudy::from_record(&r).unwrap();
    assert_eq!(back, s);
    assert_eq!(back.to_record(), r);
}

#[test]
fn amg_save_load_save_is_byte_identical() {
    let dir = TempDir::new("save");
    let mut doc = Document::new("gen");
    for m in [ALSI, TI] {
        doc.apply(Command::SetMaterial {
            material: builtin_mat(m),
        })
        .unwrap();
    }
    let s = sample_default();
    let (predicted, cmd) = new_gen_study_command(doc.design(), &s);
    let key = added_key(&mut doc, cmd);
    assert_eq!(key, predicted);
    let mut s2 = GenStudy::new("Second");
    s2.kind = GenKind::ShapeOptimization { body: body(9, 0) };
    s2.resolution = Resolution::Size(0.75);
    let (_, cmd) = new_gen_study_command(doc.design(), &s2);
    added_key(&mut doc, cmd);

    let design_json = |d: &Design| serde_json::to_vec(d).unwrap();
    let before = design_json(doc.design());
    let a = dir.0.join("a.amg");
    save(&a, &Arc::new(doc.design().clone()), &SaveOptions::default()).unwrap();
    let loaded = load(&a).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    assert_eq!(design_json(&loaded.design), before);
    let all = gen_studies(&loaded.design);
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
    // The two containers hold the same design.json bytes.
    let read_design_json = |p: &PathBuf| {
        let mut zip = zip::ZipArchive::new(std::fs::File::open(p).unwrap()).unwrap();
        let mut entry = zip.by_name("design.json").unwrap();
        let mut v = Vec::new();
        std::io::Read::read_to_end(&mut entry, &mut v).unwrap();
        v
    };
    let (ja, jb) = (read_design_json(&a), read_design_json(&b));
    assert!(!ja.is_empty());
    assert_eq!(ja, jb);
}

// ---- Done-when 2: SetExt undo/redo ---------------------------------------------------------

#[test]
fn set_ext_edits_undo_redo_to_equal_records() {
    let mut doc = Document::new("gen");
    let v1 = sample_default();
    let (_, cmd) = new_gen_study_command(doc.design(), &v1);
    let key = added_key(&mut doc, cmd);

    let mut v2 = v1.clone();
    v2.obstacles[0].offset = 3.0;
    v2.methods.push(Manufacturing::Additive {
        build: AxisDir {
            axis: Axis::Y,
            positive: false,
        },
        overhang: 0.75,
        min_thickness: 2.0,
    });
    doc.apply(v2.command(key.clone())).unwrap();
    let mut v3 = v2.clone();
    v3.name = "Renamed".into();
    v3.outcomes.push(header(1, ALSI, 0, "ab".repeat(32)));
    v3.cases[0].loads[0].suppressed = true;
    doc.apply(v3.command(key.clone())).unwrap();

    assert_eq!(study_at(&doc, &key), v3);
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v2);
    assert_eq!(doc.design().ext(&key).unwrap(), &v2.to_record());
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v1);
    assert_eq!(doc.design().ext(&key).unwrap(), &v1.to_record());
    assert!(doc.redo());
    assert_eq!(study_at(&doc, &key), v2);
    assert!(doc.redo());
    assert_eq!(study_at(&doc, &key), v3);
    assert_eq!(doc.design().ext(&key).unwrap(), &v3.to_record());

    doc.apply(delete_gen_study_command(key.clone())).unwrap();
    assert!(doc.design().ext(&key).is_none());
    assert!(gen_studies(doc.design()).is_empty());
    assert!(doc.undo());
    assert_eq!(study_at(&doc, &key), v3);
    // Undoing the creation removes the record.
    while doc.undo() {}
    assert!(doc.design().ext(&key).is_none());
}

#[test]
fn next_key_never_reuses_a_deleted_key_and_kinds_do_not_mix() {
    let mut doc = Document::new("gen");
    let s = GenStudy::new("s");
    let mut seen = Vec::new();
    for _ in 0..3 {
        let (predicted, cmd) = new_gen_study_command(doc.design(), &s);
        let key = added_key(&mut doc, cmd);
        assert_eq!(key, predicted);
        assert_eq!(key.kind, GEN_STUDY_KIND);
        assert!(!seen.contains(&key));
        doc.apply(delete_gen_study_command(key.clone())).unwrap();
        seen.push(key);
    }
    let fresh = next_gen_study_key(doc.design());
    assert!(seen.iter().all(|k| k.id < fresh.id));
    // A `fem.study` in the same design is not listed as a generative study.
    let (_, cmd) = amg_features::sim::new_study_command(
        doc.design(),
        &amg_features::sim::Study::new("fem", amg_features::sim::StudyType::Static),
    );
    added_key(&mut doc, cmd);
    assert!(gen_studies(doc.design()).is_empty());
}

// ---- Done-when 3: out-of-date rules ---------------------------------------------------------

/// A parametric box P (`w` × 10 × 10, preserve) whose body a downstream `test.counter` modifies,
/// an unrelated parametric box U (`v` mm wide, in no role), materials AlSi10Mg and Ti6Al4V in
/// the design. The study has both materials and two methods, and four up-to-date outcomes.
struct Rig {
    doc: Document,
    w: ParamId,
    v: ParamId,
    boxf: FeatureId,
    key: ExtKey,
}

impl Rig {
    fn new() -> Rig {
        amg_doc::testing::link();
        let mut d = Design::new("gen status");
        let root = d.root();
        let w = d.add_param("w", "10 mm", None, "").unwrap();
        let v = d.add_param("v", "5 mm", None, "").unwrap();
        let mm = |s: &str| Expr::Inline(ExprSrc(s.into()));
        let boxf = d
            .add_feature(
                None,
                FeatureBox::new(TestParamBox {
                    size: [Expr::Param(w), mm("10 mm"), mm("10 mm")],
                }),
                root,
                None,
            )
            .unwrap();
        d.add_feature(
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
        d.add_feature(
            None,
            FeatureBox::new(TestParamBox {
                size: [Expr::Param(v), mm("10 mm"), mm("10 mm")],
            }),
            root,
            None,
        )
        .unwrap();
        let mut doc = Document::from_design(d);
        for m in [ALSI, TI] {
            doc.apply(Command::SetMaterial {
                material: builtin_mat(m),
            })
            .unwrap();
        }
        doc.recompute_blocking(jobs()).unwrap();
        let p = body(boxf.0, 0);
        let mut s = GenStudy::new("Generative 1");
        s.preserves = vec![SpaceBodyDef::new(p)];
        s.cases[0].constraints.push(fixed("Fixed 1", p));
        s.cases[0].loads.push(force("Force 1", p, 10.0));
        s.materials = vec![mid(ALSI), mid(TI)];
        s.methods = vec![Manufacturing::additive_default(), unrestricted(2.0)];
        let (_, cmd) = new_gen_study_command(doc.design(), &s);
        let mut rig = Rig {
            doc,
            w,
            v,
            boxf,
            key: ExtKey {
                kind: GEN_STUDY_KIND.into(),
                id: 0,
            },
        };
        rig.key = added_key(&mut rig.doc, cmd);
        rig.generate_pending();
        assert_eq!(rig.states(), vec![OutcomeState::Done; 4]);
        rig
    }

    fn preserve(&self) -> BodyId {
        body(self.boxf.0, 0)
    }

    fn study(&self) -> GenStudy {
        study_at(&self.doc, &self.key)
    }

    fn edit_study(&mut self, f: impl FnOnce(&mut GenStudy)) {
        let mut s = self.study();
        f(&mut s);
        self.doc.apply(s.command(self.key.clone())).unwrap();
    }

    /// Adds a header with the current inputs hash for every pending pair (what GEN-18 does).
    fn generate_pending(&mut self) {
        let mut s = self.study();
        let (d, e) = (self.doc.design(), self.doc.evaluated());
        for (m, k) in s.pending(d, e) {
            let h = s.inputs_hash(&m, k, d, e);
            let id = s.next_outcome_id();
            s.outcomes.push(header(id, m.as_str(), k, h));
        }
        assert!(s.pending(d, e).is_empty());
        self.doc.apply(s.command(self.key.clone())).unwrap();
    }

    /// States of every outcome in id order.
    fn states(&self) -> Vec<OutcomeState> {
        let s = self.study();
        let (d, e) = (self.doc.design(), self.doc.evaluated());
        s.outcomes
            .iter()
            .map(|o| s.outcome_state(o.id, d, e))
            .collect()
    }

    /// State of the outcome for (material, method).
    fn state_of(&self, material: &str, method: u32) -> OutcomeState {
        let s = self.study();
        let o = s
            .outcomes
            .iter()
            .find(|o| o.material == mid(material) && o.method == method)
            .unwrap();
        s.outcome_state(o.id, self.doc.design(), self.doc.evaluated())
    }

    fn pending(&self) -> Vec<(MaterialId, u32)> {
        self.study()
            .pending(self.doc.design(), self.doc.evaluated())
    }

    fn set_param(&mut self, id: ParamId, expr: &str) {
        self.doc
            .apply(Command::SetParamExpr {
                id,
                expr: expr.into(),
            })
            .unwrap();
        self.doc.recompute_blocking(jobs()).unwrap();
    }
}

const ALL_OUT_OF_DATE: [OutcomeState; 4] = [
    OutcomeState::OutOfDate,
    OutcomeState::OutOfDate,
    OutcomeState::OutOfDate,
    OutcomeState::OutOfDate,
];

#[test]
fn preserve_upstream_feature_edit_flips_outcomes_and_back() {
    let mut r = Rig::new();
    let w = r.w;
    r.set_param(w, "12 mm");
    assert_eq!(r.states(), ALL_OUT_OF_DATE);
    assert_eq!(r.pending().len(), 4);
    // Same inputs again (cache keys are pure functions of them): current again.
    r.set_param(w, "10 mm");
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    assert!(r.pending().is_empty());
}

#[test]
fn unrelated_body_edits_keep_outcomes_current() {
    let mut r = Rig::new();
    let v = r.v;
    r.set_param(v, "7 mm");
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
}

#[test]
fn material_edit_flips_only_that_materials_outcomes() {
    let mut r = Rig::new();
    let mut alsi = (*builtin_mat(ALSI)).clone();
    alsi.revision += 1;
    alsi.density = amg_core::units::Density::from_canonical(alsi.density.get() * 1.01);
    r.doc
        .apply(Command::SetMaterial {
            material: Arc::new(alsi),
        })
        .unwrap();
    assert_eq!(r.state_of(ALSI, 0), OutcomeState::OutOfDate);
    assert_eq!(r.state_of(ALSI, 1), OutcomeState::OutOfDate);
    assert_eq!(r.state_of(TI, 0), OutcomeState::Done);
    assert_eq!(r.state_of(TI, 1), OutcomeState::Done);
    assert_eq!(r.pending(), vec![(mid(ALSI), 0), (mid(ALSI), 1)]);
}

#[test]
fn bc_and_setting_edits_flip_outcomes() {
    let p = Rig::new().preserve();
    type Edit = Box<dyn Fn(&mut GenStudy)>;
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
            Box::new(move |s| s.cases[0].loads[0].targets.push(face_of(p))),
        ),
        (
            "add load case",
            Box::new(|s| s.cases.push(LoadCaseDef::new("Load Case 2"))),
        ),
        ("preserve offset", Box::new(|s| s.preserves[0].offset = 1.0)),
        (
            "obstacle",
            Box::new(|s| s.obstacles.push(SpaceBodyDef::new(body(99, 0)))),
        ),
        (
            "symmetry",
            Box::new(|s| {
                s.symmetry.push(SymmetryDef {
                    axis: Axis::Y,
                    at: 0.0,
                    source: None,
                });
            }),
        ),
        (
            "objective",
            Box::new(|s| {
                s.objective = Objective::MaxStiffness {
                    mass_target: MassTarget::Fraction(0.3),
                };
            }),
        ),
        ("limits", Box::new(|s| s.limits.safety_factor = Some(3.0))),
        (
            "resolution",
            Box::new(|s| s.resolution = Resolution::Size(1.0)),
        ),
        ("settings", Box::new(|s| s.settings.penal = 4.0)),
        (
            "bounds",
            Box::new(|s| s.bounds = Some(Aabb3::new(Point3::ZERO, Point3::ONE))),
        ),
        (
            "starting shape",
            Box::new(move |s| s.starting_shape = Some(p)),
        ),
    ];
    for (what, edit) in edits {
        let mut r = Rig::new();
        r.edit_study(|s| edit(s));
        assert_eq!(r.states(), ALL_OUT_OF_DATE, "{what}");
    }
}

#[test]
fn method_edits_flip_only_that_methods_outcomes() {
    let mut r = Rig::new();
    r.edit_study(|s| s.methods[1] = unrestricted(4.0));
    assert_eq!(r.state_of(ALSI, 0), OutcomeState::Done);
    assert_eq!(r.state_of(TI, 0), OutcomeState::Done);
    assert_eq!(r.state_of(ALSI, 1), OutcomeState::OutOfDate);
    assert_eq!(r.state_of(TI, 1), OutcomeState::OutOfDate);
    // Dropping the method: its outcomes are no longer requested (kept, out of date).
    r.edit_study(|s| {
        s.methods.pop();
    });
    assert_eq!(r.state_of(ALSI, 1), OutcomeState::OutOfDate);
    assert_eq!(r.state_of(ALSI, 0), OutcomeState::Done);
    assert!(r.pending().is_empty());
}

#[test]
fn adding_a_material_or_method_keeps_existing_outcomes_and_queues_the_new_pairs() {
    let mut r = Rig::new();
    let ss = "amg.builtin/316l.lpbf";
    r.doc
        .apply(Command::SetMaterial {
            material: builtin_mat(ss),
        })
        .unwrap();
    r.edit_study(|s| s.materials.push(mid(ss)));
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    assert_eq!(r.pending(), vec![(mid(ss), 0), (mid(ss), 1)]);
    r.edit_study(|s| {
        s.methods.push(Manufacturing::Additive {
            build: AxisDir {
                axis: Axis::X,
                positive: true,
            },
            overhang: 45f64.to_radians(),
            min_thickness: 2.0,
        });
    });
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    assert_eq!(
        r.pending(),
        vec![
            (mid(ALSI), 2),
            (mid(TI), 2),
            (mid(ss), 0),
            (mid(ss), 1),
            (mid(ss), 2)
        ]
    );
    // Removing a material: its outcomes stay, out of date, and are not pending.
    r.generate_pending();
    r.edit_study(|s| s.materials.retain(|m| m.as_str() != TI));
    assert_eq!(r.state_of(TI, 0), OutcomeState::OutOfDate);
    assert_eq!(r.state_of(ALSI, 0), OutcomeState::Done);
    assert!(r.pending().is_empty());
}

#[test]
fn renaming_keeps_outcomes_current() {
    let mut r = Rig::new();
    r.edit_study(|s| s.name = "Renamed study".into());
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    r.edit_study(|s| {
        s.cases[0].name = "Main".into();
        s.cases[0].loads[0].name = "Push".into();
        s.cases[0].constraints[0].name = "Bolts".into();
    });
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    // Body props that are not inputs (name, opacity) do not count either.
    let b = r.preserve();
    let mut props = r.doc.design().body_props(b);
    props.name = Some("Bracket".into());
    props.opacity = 0.5;
    r.doc
        .apply(Command::SetBodyProps { body: b, props })
        .unwrap();
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    r.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(r.states(), vec![OutcomeState::Done; 4]);
    // And the outcomes themselves are not inputs: a new outcome does not stale the others.
    r.edit_study(|s| {
        let id = s.next_outcome_id();
        s.outcomes.push(header(id, ALSI, 0, "00".repeat(32)));
    });
    assert_eq!(r.states()[..4], vec![OutcomeState::Done; 4]);
    assert_eq!(r.states()[4], OutcomeState::OutOfDate);
}

#[test]
fn unknown_outcome_is_not_generated_and_hash_is_hex() {
    let r = Rig::new();
    let s = r.study();
    let (d, e) = (r.doc.design(), r.doc.evaluated());
    assert_eq!(s.outcome_state(999, d, e), OutcomeState::NotGenerated);
    let h = s.inputs_hash(&mid(ALSI), 0, d, e);
    assert_eq!(h.len(), 64);
    assert!(h.bytes().all(|c| c.is_ascii_hexdigit()));
    assert_ne!(h, s.inputs_hash(&mid(TI), 0, d, e));
    assert_ne!(h, s.inputs_hash(&mid(ALSI), 1, d, e));
    // An out-of-range method index hashes as "missing", never as another method.
    assert_ne!(h, s.inputs_hash(&mid(ALSI), 9, d, e));
    let mut t = s.clone();
    t.outcomes.clear();
    assert_eq!(t.inputs_hash(&mid(ALSI), 0, d, e), h);
    assert_eq!(
        GenStudy::new("x").pending(d, e),
        Vec::<(MaterialId, u32)>::new()
    );
}

#[test]
fn symmetry_source_moves_the_plane_and_stales_outcomes() {
    let mut r = Rig::new();
    let cid = ConstructionId(FeatureId(777));
    let plane_at = |x: f64| {
        ConstructionGeom::Plane(Plane {
            origin: Point3::new(x, 3.0, -1.0),
            x: Dir3::new_unchecked(Vec3::Y),
            y: Dir3::new_unchecked(Vec3::Z),
            normal: Dir3::new_unchecked(Vec3::X),
        })
    };
    r.edit_study(|s| {
        s.symmetry.push(SymmetryDef {
            axis: Axis::X,
            at: 0.0,
            source: Some(EntityRef::Construction(cid)),
        });
    });
    let mut e1 = (**r.doc.evaluated()).clone();
    e1.set_construction(cid, plane_at(2.5));
    let s = r.study();
    let d = r.doc.design();
    assert_eq!(s.symmetry[0].resolve(&e1), Ok(2.5));
    let h1 = s.inputs_hash(&mid(ALSI), 0, d, &e1);
    let mut e2 = (**r.doc.evaluated()).clone();
    e2.set_construction(cid, plane_at(4.0));
    assert_ne!(s.inputs_hash(&mid(ALSI), 0, d, &e2), h1);
    e2.set_construction(cid, plane_at(2.5));
    assert_eq!(s.inputs_hash(&mid(ALSI), 0, d, &e2), h1);
}

// ---- Done-when 4: precheck table ------------------------------------------------------------

/// A (solid box) and B (mesh) are preserves, C (mesh) is the obstacle, N (mesh) is in no role.
/// Materials AlSi10Mg (yield), PLA (no yield) and a material without mechanical data in the
/// design. The evaluated state adds construction geometry: an X-normal plane (900), a tilted
/// plane (901) and an axis (902).
struct Pre {
    doc: Document,
    e: Evaluated,
    a: BodyId,
    b: BodyId,
    c: BodyId,
    n: BodyId,
}

const AXIS_PLANE: ConstructionId = ConstructionId(FeatureId(900));
const TILTED_PLANE: ConstructionId = ConstructionId(FeatureId(901));
const AN_AXIS: ConstructionId = ConstructionId(FeatureId(902));
/// A form (SubD) body the evaluated state holds next to the others.
const FORM_BODY: BodyId = BodyId {
    origin: FeatureId(950),
    slot: 0,
};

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
        for m in [ALSI, PLA] {
            doc.apply(Command::SetMaterial {
                material: builtin_mat(m),
            })
            .unwrap();
        }
        let mut bare = (*builtin_mat(ALSI)).clone();
        bare.id = mid("test/bare");
        bare.name = "Bare".into();
        bare.mechanical = None;
        doc.apply(Command::SetMaterial {
            material: Arc::new(bare),
        })
        .unwrap();
        doc.recompute_blocking(jobs()).unwrap();
        let mut e = (**doc.evaluated()).clone();
        let s = std::f64::consts::FRAC_1_SQRT_2;
        e.set_construction(
            AXIS_PLANE,
            ConstructionGeom::Plane(Plane {
                origin: Point3::new(5.0, 1.0, 2.0),
                x: Dir3::new_unchecked(Vec3::Y),
                y: Dir3::new_unchecked(Vec3::Z),
                normal: Dir3::new_unchecked(Vec3::X),
            }),
        );
        e.set_construction(
            TILTED_PLANE,
            ConstructionGeom::Plane(Plane {
                origin: Point3::ZERO,
                x: Dir3::new_unchecked(Vec3::new(-s, s, 0.0)),
                y: Dir3::new_unchecked(Vec3::Z),
                normal: Dir3::new_unchecked(Vec3::new(s, s, 0.0)),
            }),
        );
        e.set_construction(
            AN_AXIS,
            ConstructionGeom::Axis(amg_core::Line3 {
                point: Point3::ZERO,
                dir: Dir3::new_unchecked(Vec3::X),
            }),
        );
        let component = e.body(body(fa.0, 0)).unwrap().component;
        e.set_body(
            FORM_BODY,
            Arc::new(EvalBody {
                component,
                geom: BodyGeom::Form(Arc::new(amg_doc::stub::SubdMesh::default())),
                naming: None,
            }),
        );
        Pre {
            doc,
            e,
            a: body(fa.0, 0),
            b: body(fb.0, 0),
            c: body(fb.0, 1),
            n: body(fb.0, 2),
        }
    }

    /// A valid study: preserves A and B, obstacle C, A fixed, B loaded, AlSi10Mg, additive +Z.
    fn base(&self) -> GenStudy {
        let mut s = GenStudy::new("Generative");
        s.preserves = vec![SpaceBodyDef::new(self.a), SpaceBodyDef::new(self.b)];
        s.obstacles = vec![SpaceBodyDef {
            body: self.c,
            offset: 2.0,
        }];
        s.cases[0].constraints.push(fixed("Fixed A", self.a));
        s.cases[0].loads.push(BcDef::new(
            "Force B",
            vec![face_of(self.b)],
            Load::Force {
                target: Target::unresolved(),
                total: 100.0,
                dir: Direction::Normal,
            },
        ));
        s.materials = vec![mid(ALSI)];
        s
    }

    fn diags(&self, s: &GenStudy, budget: &MemoryBudget) -> Vec<amg_fem::FemDiagnostic> {
        s.precheck_with(self.doc.design(), &self.e, budget)
    }

    fn codes(&self, s: &GenStudy, budget: &MemoryBudget) -> Vec<(String, Severity)> {
        self.diags(s, budget)
            .into_iter()
            .map(|d| (d.code, d.severity))
            .collect()
    }
}

#[test]
fn precheck_table() {
    use Severity::Error;
    let p = Pre::new();
    let (a, b, c, n) = (p.a, p.b, p.c, p.n);
    let cpu = MemoryBudget::cpu();
    type Edit<'a> = Box<dyn Fn(&mut GenStudy) + 'a>;
    type Row<'a> = (&'a str, Edit<'a>, MemoryBudget, Vec<&'a str>);
    let sym = |axis, source| SymmetryDef {
        axis,
        at: 0.0,
        source,
    };
    let rows: Vec<Row<'_>> = vec![
        ("valid study", Box::new(|_| {}), cpu, vec![]),
        // ---- the six Done-when cases ----
        (
            "no preserve",
            Box::new(|s| {
                s.preserves.clear();
            }),
            cpu,
            // Every BC now sits on non-preserve geometry as well.
            vec![
                codes::NO_PRESERVE,
                codes::TARGET_NOT_PRESERVE,
                codes::TARGET_NOT_PRESERVE,
            ],
        ),
        (
            "load on a non-preserve face",
            Box::new(move |s| s.cases[0].loads[0].targets = vec![face_of(n)]),
            cpu,
            vec![codes::TARGET_NOT_PRESERVE],
        ),
        (
            "material without yield with MinMass",
            Box::new(|s| s.materials = vec![mid(PLA)]),
            cpu,
            vec![codes::MATERIAL_NO_YIELD],
        ),
        (
            "tilted symmetry plane",
            Box::new(|s| {
                s.symmetry = vec![sym(Axis::X, Some(EntityRef::Construction(TILTED_PLANE)))];
            }),
            cpu,
            vec![codes::TILTED_SYMMETRY],
        ),
        (
            "overhang 70°",
            Box::new(|s| {
                s.methods = vec![Manufacturing::Additive {
                    build: AxisDir::PLUS_Z,
                    overhang: 70f64.to_radians(),
                    min_thickness: 2.0,
                }];
            }),
            cpu,
            vec![codes::OVERHANG_ANGLE],
        ),
        (
            "memory estimate above the budget",
            Box::new(|_| {}),
            MemoryBudget::cpu().with_memory(100_000_000),
            vec![codes::MEMORY],
        ),
        // ---- the rest ----
        (
            "material without yield with MaxStiffness is fine",
            Box::new(|s| {
                s.materials = vec![mid(PLA)];
                s.objective = Objective::MaxStiffness {
                    mass_target: MassTarget::Fraction(0.3),
                };
            }),
            cpu,
            vec![],
        ),
        (
            "overhang 30° and 60° are in range",
            Box::new(|s| {
                s.methods = [30.0f64, 60.0]
                    .map(|deg| Manufacturing::Additive {
                        build: AxisDir::PLUS_Z,
                        overhang: deg.to_radians(),
                        min_thickness: 2.0,
                    })
                    .to_vec();
            }),
            cpu,
            vec![],
        ),
        (
            "overhang 25°",
            Box::new(|s| {
                s.methods = vec![Manufacturing::Additive {
                    build: AxisDir::PLUS_Z,
                    overhang: 25f64.to_radians(),
                    min_thickness: 2.0,
                }];
            }),
            cpu,
            vec![codes::OVERHANG_ANGLE],
        ),
        (
            "memory within the budget",
            Box::new(|s| s.resolution = Resolution::Voxels(125_000)),
            MemoryBudget::cpu().with_memory(100_000_000),
            vec![],
        ),
        (
            "largest buffer above the device limit",
            Box::new(|_| {}),
            MemoryBudget {
                total: None,
                max_buffer: Some(16 << 20),
                real_bytes: 8,
            },
            vec![codes::MEMORY],
        ),
        (
            "too many voxels",
            Box::new(|s| s.resolution = Resolution::Voxels(MAX_VOXELS * 2)),
            cpu,
            vec![codes::TOO_MANY_VOXELS],
        ),
        (
            "invalid resolution",
            Box::new(|s| s.resolution = Resolution::Size(-1.0)),
            cpu,
            vec![codes::INVALID_RESOLUTION],
        ),
        (
            "axis-aligned construction plane",
            Box::new(|s| {
                s.symmetry = vec![sym(Axis::X, Some(EntityRef::Construction(AXIS_PLANE)))];
            }),
            cpu,
            vec![],
        ),
        (
            "origin plane",
            Box::new(|s| {
                s.symmetry = vec![sym(Axis::Y, Some(EntityRef::Origin(OriginItem::XZPlane)))];
            }),
            cpu,
            vec![],
        ),
        (
            "plane normal to another axis",
            Box::new(|s| {
                s.symmetry = vec![sym(Axis::Y, Some(EntityRef::Construction(AXIS_PLANE)))];
            }),
            cpu,
            vec![codes::UNRESOLVED_SYMMETRY],
        ),
        (
            "symmetry source is an axis",
            Box::new(|s| {
                s.symmetry = vec![sym(Axis::X, Some(EntityRef::Construction(AN_AXIS)))];
            }),
            cpu,
            vec![codes::UNRESOLVED_SYMMETRY],
        ),
        (
            "symmetry source deleted",
            Box::new(|s| {
                s.symmetry = vec![sym(
                    Axis::X,
                    Some(EntityRef::Construction(ConstructionId(FeatureId(999)))),
                )];
            }),
            cpu,
            vec![codes::UNRESOLVED_SYMMETRY],
        ),
        (
            "non-finite symmetry position",
            Box::new(|s| {
                s.symmetry = vec![SymmetryDef {
                    axis: Axis::X,
                    at: f64::NAN,
                    source: None,
                }];
            }),
            cpu,
            vec![codes::UNRESOLVED_SYMMETRY],
        ),
        (
            "two planes on one axis",
            Box::new(|s| s.symmetry = vec![sym(Axis::X, None), sym(Axis::X, None)]),
            cpu,
            vec![codes::DUPLICATE_SYMMETRY],
        ),
        (
            "symmetry across the build direction",
            Box::new(|s| s.symmetry = vec![sym(Axis::Z, None)]),
            cpu,
            vec![codes::SYMMETRY_ACROSS_BUILD],
        ),
        (
            "no material",
            Box::new(|s| s.materials.clear()),
            cpu,
            vec![codes::NO_MATERIAL],
        ),
        (
            "unknown material",
            Box::new(|s| s.materials.push(mid("amg.builtin/not-in-design"))),
            cpu,
            vec![codes::UNKNOWN_MATERIAL],
        ),
        (
            "material without elastic data",
            Box::new(|s| s.materials = vec![mid("test/bare")]),
            cpu,
            vec![codes::MATERIAL_NO_ELASTIC],
        ),
        (
            "MinMass without safety factor",
            Box::new(|s| s.limits.safety_factor = None),
            cpu,
            vec![codes::NO_SAFETY_FACTOR],
        ),
        (
            "invalid limits",
            Box::new(|s| {
                s.limits = Limits {
                    safety_factor: Some(0.0),
                    max_displacement: Some(-1.0),
                    min_frequency_hz: Some(f64::NAN),
                };
            }),
            cpu,
            vec![
                codes::INVALID_LIMIT,
                codes::INVALID_LIMIT,
                codes::INVALID_LIMIT,
            ],
        ),
        (
            "invalid mass target",
            Box::new(|s| {
                s.objective = Objective::MaxStiffness {
                    mass_target: MassTarget::Fraction(1.5),
                };
            }),
            cpu,
            vec![codes::INVALID_MASS_TARGET],
        ),
        (
            "no method",
            Box::new(|s| s.methods.clear()),
            cpu,
            vec![codes::NO_METHOD],
        ),
        (
            "invalid minimum thickness",
            Box::new(|s| s.methods = vec![unrestricted(0.0)]),
            cpu,
            vec![codes::INVALID_MIN_THICKNESS],
        ),
        (
            "missing preserve body",
            Box::new(|s| s.preserves.push(SpaceBodyDef::new(body(999, 0)))),
            cpu,
            vec![codes::MISSING_BODY],
        ),
        (
            "form body as preserve",
            Box::new(|s| s.preserves.push(SpaceBodyDef::new(FORM_BODY))),
            cpu,
            vec![codes::UNSUPPORTED_BODY],
        ),
        (
            "missing starting shape",
            Box::new(|s| s.starting_shape = Some(body(998, 0))),
            cpu,
            vec![codes::MISSING_BODY],
        ),
        (
            "body both preserve and obstacle",
            Box::new(move |s| s.obstacles.push(SpaceBodyDef::new(b))),
            cpu,
            vec![codes::CONFLICTING_ROLES],
        ),
        (
            "negative offset",
            Box::new(|s| s.obstacles[0].offset = -1.0),
            cpu,
            vec![codes::INVALID_OFFSET],
        ),
        (
            "empty bounds",
            Box::new(|s| s.bounds = Some(Aabb3::new(Point3::ZERO, Point3::new(1.0, 0.0, 1.0)))),
            cpu,
            vec![codes::INVALID_BOUNDS],
        ),
        (
            "no load case",
            Box::new(|s| s.cases.clear()),
            cpu,
            vec![codes::NO_LOAD_CASE],
        ),
        (
            "no loads",
            Box::new(|s| s.cases[0].loads.clear()),
            cpu,
            vec![codes::NO_LOADS],
        ),
        (
            "no constraints",
            Box::new(|s| s.cases[0].constraints[0].suppressed = true),
            cpu,
            vec![codes::NO_CONSTRAINTS],
        ),
        (
            "empty target",
            Box::new(|s| s.cases[0].loads[0].targets.clear()),
            cpu,
            vec![codes::EMPTY_TARGET],
        ),
        (
            "constraint on the obstacle",
            Box::new(move |s| s.cases[0].constraints.push(fixed("Fixed C", c))),
            cpu,
            vec![codes::TARGET_NOT_PRESERVE],
        ),
        (
            "point target",
            Box::new(|s| s.cases[0].loads[0].targets = vec![SimRef::Point(Point3::ZERO)]),
            cpu,
            vec![codes::TARGET_NOT_PRESERVE],
        ),
        (
            "gravity needs no target",
            Box::new(|s| {
                s.cases[0].loads.push(BcDef::new(
                    "Gravity",
                    vec![],
                    Load::Gravity {
                        accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
                    },
                ));
            }),
            cpu,
            vec![],
        ),
        (
            "suppressed items are not checked",
            Box::new(move |s| {
                s.cases[0].loads.push(BcDef {
                    suppressed: true,
                    ..force("Off", n, 1.0)
                });
            }),
            cpu,
            vec![],
        ),
        (
            "unsupported load",
            Box::new(|s| {
                s.cases[0].loads.push(BcDef::new(
                    "Spin",
                    vec![],
                    Load::Rotation {
                        origin: Point3::ZERO,
                        axis: Vec3::Z,
                        omega: 10.0,
                        alpha: 0.0,
                    },
                ));
            }),
            cpu,
            vec![codes::UNSUPPORTED_LOAD],
        ),
        (
            "prescribed non-zero displacement",
            Box::new(move |s| {
                s.cases[0].constraints.push(BcDef::new(
                    "Move",
                    vec![SimRef::Body(a)],
                    Constraint::Prescribed {
                        target: Target::unresolved(),
                        frame: Frame::Global,
                        value: [Some(0.5), None, None],
                    },
                ));
            }),
            cpu,
            vec![codes::PRESCRIBED_DISPLACEMENT],
        ),
        (
            "prescribed zero displacement is a fixed support",
            Box::new(move |s| {
                s.cases[0].constraints.push(BcDef::new(
                    "Hold",
                    vec![SimRef::Body(a)],
                    Constraint::Prescribed {
                        target: Target::unresolved(),
                        frame: Frame::Global,
                        value: [Some(0.0), None, Some(0.0)],
                    },
                ));
            }),
            cpu,
            vec![],
        ),
    ];
    let mut named = BTreeSet::new();
    for (what, edit, budget, expected) in rows {
        let mut s = p.base();
        edit(&mut s);
        let mut got = p.codes(&s, &budget);
        let mut want: Vec<(String, Severity)> = expected
            .into_iter()
            .map(|c| (c.to_owned(), Error))
            .collect();
        got.sort();
        want.sort();
        assert_eq!(got, want, "{what}");
        named.extend(want.into_iter().map(|(c, _)| c));
    }
    // Every code the module defines is exercised by some row.
    for code in [
        codes::NO_PRESERVE,
        codes::MISSING_BODY,
        codes::UNSUPPORTED_BODY,
        codes::CONFLICTING_ROLES,
        codes::INVALID_OFFSET,
        codes::INVALID_BOUNDS,
        codes::NO_LOAD_CASE,
        codes::NO_LOADS,
        codes::NO_CONSTRAINTS,
        codes::EMPTY_TARGET,
        codes::TARGET_NOT_PRESERVE,
        codes::UNSUPPORTED_LOAD,
        codes::PRESCRIBED_DISPLACEMENT,
        codes::NO_MATERIAL,
        codes::UNKNOWN_MATERIAL,
        codes::MATERIAL_NO_ELASTIC,
        codes::MATERIAL_NO_YIELD,
        codes::NO_SAFETY_FACTOR,
        codes::INVALID_LIMIT,
        codes::INVALID_MASS_TARGET,
        codes::NO_METHOD,
        codes::OVERHANG_ANGLE,
        codes::INVALID_MIN_THICKNESS,
        codes::TILTED_SYMMETRY,
        codes::UNRESOLVED_SYMMETRY,
        codes::DUPLICATE_SYMMETRY,
        codes::SYMMETRY_ACROSS_BUILD,
        codes::INVALID_RESOLUTION,
        codes::TOO_MANY_VOXELS,
        codes::MEMORY,
    ] {
        assert!(named.contains(code), "no row for {code}");
    }
}

#[test]
fn precheck_messages_name_what_is_wrong() {
    let mut p = Pre::new();
    let cpu = MemoryBudget::cpu();
    let mut props = p.doc.design().body_props(p.n);
    props.name = Some("Housing".into());
    p.doc
        .apply(Command::SetBodyProps { body: p.n, props })
        .unwrap();
    let mut s = p.base();
    s.cases[0].loads[0].targets = vec![face_of(p.n)];
    s.materials = vec![mid(PLA)];
    s.methods = vec![Manufacturing::Additive {
        build: AxisDir::PLUS_Z,
        overhang: 70f64.to_radians(),
        min_thickness: 2.0,
    }];
    s.symmetry = vec![SymmetryDef {
        axis: Axis::X,
        at: 0.0,
        source: Some(EntityRef::Construction(TILTED_PLANE)),
    }];
    let diags = p.diags(&s, &cpu);
    let find = |c: &str| diags.iter().find(|d| d.code == c).unwrap();
    let t = find(codes::TARGET_NOT_PRESERVE);
    assert_eq!(t.target.as_deref(), Some("Load Case 1 / Force B"));
    assert!(t.message.contains("Housing"), "{}", t.message);
    let y = find(codes::MATERIAL_NO_YIELD);
    assert_eq!(y.target.as_deref(), Some(PLA));
    let o = find(codes::OVERHANG_ANGLE);
    assert!(o.message.contains("70.0°"), "{}", o.message);
    assert_eq!(
        find(codes::TILTED_SYMMETRY).target.as_deref(),
        Some("Symmetry 1 (X)")
    );
    assert!(diags.iter().all(|d| d.severity == Severity::Error));
    // The CPU entry point is the CPU budget.
    assert_eq!(s.precheck(p.doc.design(), &p.e, None), p.diags(&s, &cpu));
}

#[test]
fn symmetry_resolution_rules() {
    let p = Pre::new();
    let e = &p.e;
    let def = |axis, source| SymmetryDef {
        axis,
        at: 7.0,
        source,
    };
    assert_eq!(def(Axis::Z, None).resolve(e), Ok(7.0));
    assert_eq!(
        def(Axis::X, Some(EntityRef::Construction(AXIS_PLANE))).resolve(e),
        Ok(5.0)
    );
    assert_eq!(
        def(Axis::Z, Some(EntityRef::Origin(OriginItem::XYPlane))).resolve(e),
        Ok(0.0)
    );
    assert_eq!(
        def(Axis::X, Some(EntityRef::Construction(TILTED_PLANE))).resolve(e),
        Err(SymmetryIssue::Tilted)
    );
    assert!(matches!(
        def(Axis::X, Some(EntityRef::Origin(OriginItem::XAxis))).resolve(e),
        Err(SymmetryIssue::Unresolved(_))
    ));
    assert!(matches!(
        def(Axis::X, Some(EntityRef::Body(p.a))).resolve(e),
        Err(SymmetryIssue::Unresolved(_))
    ));
    assert!(matches!(
        GenError::from(SymmetryIssue::Tilted),
        GenError::TiltedSymmetry
    ));
}

/// Replaces `b` in `e` by a mesh body spanning `(0,0,0)..(10,20,30)`.
fn with_mesh_box(e: &mut Evaluated, b: BodyId) {
    let mesh = amg_mesh::IndexedMesh::new(
        vec![
            Point3::ZERO,
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(0.0, 20.0, 0.0),
            Point3::new(0.0, 0.0, 30.0),
        ],
        vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
    .unwrap();
    let old = e.body(b).unwrap();
    let new = EvalBody {
        component: old.component,
        geom: BodyGeom::Mesh(Arc::new(mesh)),
        naming: None,
    };
    e.set_body(b, Arc::new(new));
}

#[test]
fn design_bounds_and_size_checks_use_body_boxes() {
    let p = Pre::new();
    let mut e = p.e.clone();
    let mut s = p.base();
    // Stub solid and empty mesh bodies have no box: no bounds, Voxels(n) estimated as a cube.
    assert_eq!(s.design_bounds(&e), None);
    let f = s.estimate_frame(&s.methods[0], &e).unwrap();
    assert!((1_000_000..1_100_000).contains(&f.elem_count_u64()));
    with_mesh_box(&mut e, p.b);
    s.preserves[1].offset = 1.0;
    // Preserve B grown by its offset, padded 10 % of the largest side (32 mm) per side.
    let bb = s.design_bounds(&e).unwrap();
    let want = Aabb3::new(Point3::new(-4.2, -4.2, -4.2), Point3::new(14.2, 24.2, 34.2));
    assert!((bb.min - want.min).abs().max_element() < 1e-12, "{bb:?}");
    assert!((bb.max - want.max).abs().max_element() < 1e-12, "{bb:?}");
    // The obstacle does not grow the bounds.
    with_mesh_box(&mut e, p.c);
    s.obstacles[0].offset = 50.0;
    assert_eq!(s.design_bounds(&e), Some(bb));
    // Size(h) uses them: 18.4 × 28.4 × 38.4 mm at 1 mm.
    s.resolution = Resolution::Size(1.0);
    let f = s.estimate_frame(&unrestricted(2.0), &e).unwrap();
    assert_eq!(f.dims, [19, 29, 39]);
    let d = p.doc.design();
    assert!(s.precheck_with(d, &e, &MemoryBudget::cpu()).is_empty());
    s.resolution = Resolution::Size(0.05);
    let got: Vec<String> = s
        .precheck_with(d, &e, &MemoryBudget::cpu())
        .into_iter()
        .map(|d| d.code)
        .collect();
    assert_eq!(got, vec![codes::TOO_MANY_VOXELS.to_owned()]);
    // Explicit bounds win.
    s.bounds = Some(Aabb3::new(Point3::ZERO, Point3::splat(2.0)));
    assert_eq!(s.design_bounds(&e), s.bounds);
    assert!(s.precheck_with(d, &e, &MemoryBudget::cpu()).is_empty());
}

// ---- Done-when 5: TooNew, Decode, registration ---------------------------------------------

#[test]
fn v2_fixture_is_too_new() {
    let r: ExtRecord =
        serde_json::from_str(&std::fs::read_to_string(fixture("gen_study_v2.json")).unwrap())
            .unwrap();
    assert_eq!(r.version, 2);
    assert!(matches!(
        GenStudy::from_record(&r),
        Err(GenError::TooNew(2))
    ));
}

/// Garbled variants of the sample record's data: wrong types, unknown variants, missing
/// fields, broken invariants. `AMG_BLESS=1` rewrites the fixture.
fn garbled_cases() -> Vec<serde_json::Value> {
    let mut good = sample_default();
    good.outcomes.push(header(1, ALSI, 0, "ab".repeat(32)));
    let base = good.to_record().data;
    let edit = |f: &dyn Fn(&mut serde_json::Value)| {
        let mut v = base.clone();
        f(&mut v);
        v
    };
    vec![
        serde_json::json!(null),
        serde_json::json!(42),
        serde_json::json!("gen.study"),
        serde_json::json!([]),
        serde_json::json!({}),
        edit(&|v| v["name"] = serde_json::json!(5)),
        edit(&|v| {
            v.as_object_mut().unwrap().remove("methods");
        }),
        edit(&|v| v["preserves"][0]["offset"] = serde_json::Value::Null),
        edit(&|v| v["kind"] = serde_json::json!("Milling")),
        edit(&|v| v["methods"][0] = serde_json::json!({"DieCasting": {}})),
        edit(&|v| v["resolution"] = serde_json::json!({"Voxels": -5})),
        edit(&|v| v["symmetry"][0]["axis"] = serde_json::json!("W")),
        edit(&|v| v["materials"][0] = serde_json::json!("no slash")),
        edit(&|v| v["materials"][1] = v["materials"][0].clone()),
        edit(&|v| v["preserves"][1] = v["preserves"][0].clone()),
        edit(&|v| v["outcomes"][0]["inputs_hash"] = serde_json::json!("not hex")),
        edit(&|v| {
            let o = v["outcomes"][0].clone();
            v["outcomes"].as_array_mut().unwrap().push(o);
        }),
        edit(&|v| v["cases"][0]["loads"][0]["item"] = serde_json::json!({"Force": 3})),
    ]
}

#[test]
fn garbled_fixtures_give_decode_without_panic() {
    let path = fixture("gen_study_garbled.json");
    if bless() {
        let mut text = serde_json::to_string_pretty(&garbled_cases()).unwrap();
        text.push('\n');
        std::fs::write(&path, text).unwrap();
    }
    let text = std::fs::read_to_string(&path).unwrap();
    let cases: Vec<serde_json::Value> = serde_json::from_str(&text).unwrap();
    assert!(cases.len() >= 15);
    for (i, data) in cases.into_iter().enumerate() {
        let r = ExtRecord {
            kind: GEN_STUDY_KIND.into(),
            version: 1,
            data,
            blobs: Vec::new(),
        };
        let res = GenStudy::from_record(&r);
        assert!(matches!(res, Err(GenError::Decode(_))), "case {i}: {res:?}");
    }
    let good = sample_default().to_record();
    let v0 = ExtRecord {
        version: 0,
        ..good.clone()
    };
    assert!(matches!(
        GenStudy::from_record(&v0),
        Err(GenError::Decode(_))
    ));
    let wrong_kind = ExtRecord {
        kind: "fem.study".into(),
        ..good
    };
    assert!(matches!(
        GenStudy::from_record(&wrong_kind),
        Err(GenError::Decode(_))
    ));
}

#[test]
fn undecodable_records_in_a_design_are_listed_with_their_error() {
    let mut doc = Document::new("gen");
    let (_, cmd) = new_gen_study_command(doc.design(), &GenStudy::new("ok"));
    added_key(&mut doc, cmd);
    let bad = ExtRecord {
        kind: GEN_STUDY_KIND.into(),
        version: 1,
        data: serde_json::json!({"name": 5}),
        blobs: Vec::new(),
    };
    let bad_key = added_key(&mut doc, Command::AddExt { record: bad });
    let future = ExtRecord {
        version: 7,
        ..sample_default().to_record()
    };
    let future_key = added_key(&mut doc, Command::AddExt { record: future });
    let all = gen_studies(doc.design());
    assert_eq!(all.len(), 3);
    assert!(all[0].1.is_ok());
    assert_eq!(all[1].0, bad_key);
    assert!(matches!(all[1].1, Err(GenError::Decode(_))));
    assert_eq!(all[2].0, future_key);
    assert!(matches!(all[2].1, Err(GenError::TooNew(7))));
    assert!(all[2].1.as_ref().unwrap_err().to_string().contains("v7"));
}

#[test]
fn extension_is_registered_with_a_migration_stub() {
    amg_features::sim::generative::link();
    let reg = amg_doc::ext_registration(GEN_STUDY_KIND).expect("gen.study registered");
    assert_eq!(reg.version, GEN_STUDY_VERSION);
    let v = serde_json::json!({"x": 1});
    assert_eq!((reg.migrate)(1, v.clone()).unwrap(), v);
    assert!(migrate_gen_study(2, v.clone()).is_err());
    assert!(migrate_gen_study(0, v).is_err());
    assert_eq!(
        amg_doc::ext_registrations()
            .filter(|r| r.kind == GEN_STUDY_KIND)
            .count(),
        1
    );
}

// ---- cost: state, pending and precheck run on the UI thread (busy-feedback rule: < 100 ms) ---

#[test]
fn state_pending_and_precheck_are_cheap_on_a_large_study() {
    let p = Pre::new();
    let mut s = p.base();
    s.materials = vec![mid(ALSI), mid(PLA)];
    s.objective = Objective::MaxStiffness {
        mass_target: MassTarget::Fraction(0.3),
    };
    s.methods = AxisDir::ALL
        .iter()
        .map(|&build| Manufacturing::Additive {
            build,
            overhang: 45f64.to_radians(),
            min_thickness: 2.0,
        })
        .collect();
    for c in 0..20 {
        let mut case = LoadCaseDef::new(&format!("Case {c}"));
        for i in 0..25 {
            case.constraints.push(fixed(&format!("Fixed {i}"), p.a));
            case.loads
                .push(force(&format!("Force {i}"), p.b, f64::from(i)));
        }
        s.cases.push(case);
    }
    s.cases.remove(0);
    let (d, e) = (p.doc.design(), &p.e);
    for (m, k) in s.pending(d, e) {
        let h = s.inputs_hash(&m, k, d, e);
        let id = s.next_outcome_id();
        s.outcomes.push(header(id, m.as_str(), k, h));
    }
    assert_eq!(s.outcomes.len(), 12);
    let t = std::time::Instant::now();
    let pending = s.pending(d, e);
    let t_pending = t.elapsed();
    let t = std::time::Instant::now();
    let diags = s.precheck_with(d, e, &MemoryBudget::cpu());
    let t_pre = t.elapsed();
    let t = std::time::Instant::now();
    let back = GenStudy::from_record(&s.to_record()).unwrap();
    let t_rt = t.elapsed();
    assert!(pending.is_empty());
    assert!(diags.is_empty(), "{diags:?}");
    assert_eq!(back, s);
    eprintln!(
        "1000 BCs, 12 outcomes: pending (12 state checks) {t_pending:?}, precheck {t_pre:?}, \
         to_record+from_record {t_rt:?}"
    );
    for (what, dt) in [
        ("pending", t_pending),
        ("precheck", t_pre),
        ("round trip", t_rt),
    ] {
        assert!(dt.as_millis() < 100, "{what} took {dt:?}");
    }
}
