//! INS-05: Draft, Curvature Map and Accessibility Analysis in the real app (`AppHarness`,
//! kittest).
//!
//! - the three commands are in INSPECT ▸ Inspect and SOLID ▸ Inspect, with their own icons, and
//!   found by S-key search;
//! - the dialog previews live: draft through the RND-08 draft shader on the body's instance,
//!   curvature and accessibility as RND-08 scalar fields uploaded to the scene (job, then
//!   upload), with the legend in the dialog;
//! - OK lists the analysis in the browser "Analysis" folder (eye, rename, double-click edit,
//!   delete); Cancel drops the preview; a running computation can be cancelled.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, FeatureBox,
    FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_mesh::IndexedMesh;
use amg_render::{Analysis, ColorMap, OutOfRange, Shading};
use amg_ui::CommitBatch;
use amg_ui::command::Placement;
use amg_ui::inspect::analysis::{ACCESSIBLE_COLOR, CURVATURE_MAP, INACCESSIBLE_COLOR};
use amg_ui::inspect::{ACCESSIBILITY_CMD, AnalysisTool, CURVATURE_CMD, DRAFT_CMD, FieldLayer};
use amg_ui::module::GroupId;
use amg_ui::scene::{CpuSceneBackend, InstanceDesc};
use amg_ui::search::{Recency, SearchIndex};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use egui::accesskit::Role;
use serde::{Deserialize, Serialize};

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TestMesh {
    key: usize,
}

impl amg_doc::Feature for TestMesh {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let m = Arc::clone(&MESHES.lock().unwrap()[self.key]);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(m),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(TestMesh, "uitest.ins05_mesh", version = 1);

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Mesh".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(TestMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    newest_mesh_body(h.document().evaluated()).expect("a mesh body")
}

fn newest_mesh_body(ev: &Evaluated) -> Option<BodyId> {
    ev.bodies()
        .filter(|(_, b)| matches!(b.geom, BodyGeom::Mesh(_)))
        .map(|(id, _)| id)
        .max()
}

fn cube(min: Point3, size: f64) -> IndexedMesh {
    let s = amg_testkit::shapes::cube(min, size);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

fn sphere(r: f64, level: u32) -> IndexedMesh {
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, r, level);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

fn layer(h: &AppHarness) -> &FieldLayer {
    h.app().doc_layer::<FieldLayer>().expect("the field layer")
}

/// Steps frames until no job runs and the layer is idle, then hands the result to the scene.
fn settle(h: &mut AppHarness) {
    let t0 = Instant::now();
    loop {
        h.kittest().step();
        let app = h.app();
        let idle = app.jobs().jobs().is_empty()
            && app.scene().pending() == 0
            && app.doc_layer::<FieldLayer>().is_some_and(|l| !l.busy());
        if idle {
            for _ in 0..3 {
                h.kittest().step();
            }
            h.drive_until_idle();
            return;
        }
        assert!(t0.elapsed() < Duration::from_secs(120), "did not settle");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn cpu_backend(h: &AppHarness) -> &CpuSceneBackend {
    h.scene()
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .unwrap()
}

fn instance_of(h: &AppHarness, body: BodyId) -> InstanceDesc {
    let keys = h.scene().pick_map().body_keys(body);
    cpu_backend(h)
        .instances()
        .find(|(_, i)| keys.contains(&i.key))
        .map(|(_, i)| i.clone())
        .expect("an instance of the body")
}

fn start(h: &mut AppHarness, cmd: amg_ui::command::CmdId) {
    h.run_command(cmd);
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(cmd));
}

fn tool(h: &mut AppHarness) -> &mut AnalysisTool {
    h.app_mut()
        .active_tool_as::<AnalysisTool>()
        .expect("an analysis tool")
}

fn has_label(h: &mut AppHarness, label: &str) -> bool {
    h.kittest().step();
    h.kittest().query_all_by_label(label).next().is_some()
}

fn has_label_containing(h: &mut AppHarness, text: &str) -> bool {
    h.kittest().step();
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

fn click_button(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.kittest().step();
    h.drive_until_idle();
}

#[test]
fn the_analyses_are_in_the_inspect_groups_with_icons_and_found_by_search() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let reg = h.app().registry();
    let index = SearchIndex::build(reg);
    let recency = Recency::new();
    for (cmd, label, words) in [
        (DRAFT_CMD, "Draft Analysis", ["draft", "undercut", "mould"]),
        (
            CURVATURE_CMD,
            "Curvature Map Analysis",
            ["curvature", "gaussian", "mean"],
        ),
        (
            ACCESSIBILITY_CMD,
            "Accessibility Analysis",
            ["accessibility", "reach", "line of sight"],
        ),
    ] {
        let def = reg.command(cmd).expect("registered");
        assert_eq!(def.label, label);
        assert_ne!(
            def.icon,
            amg_ui::module::IconId::NONE,
            "{label} has an icon"
        );
        let groups: Vec<GroupId> = def
            .placements
            .iter()
            .filter_map(|p| match p {
                Placement::Toolbar { group, .. } => Some(*group),
                _ => None,
            })
            .collect();
        assert!(
            groups.contains(&GroupId("design.inspect.inspect")),
            "{label}"
        );
        assert!(groups.contains(&GroupId("design.solid.inspect")), "{label}");
        for w in words.into_iter().chain([label]) {
            assert!(
                index.search(w, &recency).iter().any(|x| x.id == cmd),
                "{label}: {w}"
            );
        }
    }
}

/// Draft: the live RND-08 draft shading on the instance, the legend with the class counts,
/// OK → the browser row (hide, show, edit by double-click, delete).
#[test]
fn draft_shades_the_body_and_lives_in_the_analysis_folder() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let body = add_mesh(&mut h, cube(Point3::ZERO, 10.0));
    assert_eq!(instance_of(&h, body).shading, Shading::Material);

    start(&mut h, DRAFT_CMD);
    settle(&mut h);
    let Shading::Analysis(Analysis::Draft {
        pull,
        max_angle,
        required,
    }) = instance_of(&h, body).shading
    else {
        panic!("draft shading, got {:?}", instance_of(&h, body).shading);
    };
    assert_eq!(pull, Dir3::Z);
    assert!((required - 1f64.to_radians()).abs() < 1e-12);
    assert!((max_angle - 10f64.to_radians()).abs() < 1e-12);
    // Legend: the cube has top (positive), walls (insufficient) and bottom (negative) faces.
    assert!(has_label_containing(&mut h, "Positive draft"));
    assert!(has_label_containing(&mut h, "Vertices: positive"));
    let legend = layer(&h).preview_legend().cloned().expect("a legend");
    let s = legend.draft.expect("draft statistics");
    assert!(s.positive > 0 && s.negative > 0, "{s:?}");

    // Flip: the pull reverses on the instance at once.
    click_button(&mut h, "Flip");
    settle(&mut h);
    let Shading::Analysis(Analysis::Draft { pull, .. }) = instance_of(&h, body).shading else {
        panic!("draft shading");
    };
    assert_eq!(pull, Dir3::NEG_Z);

    // OK keeps it under Analysis; "Show legend" on its row opens the legend panel.
    click_button(&mut h, "OK");
    settle(&mut h);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(layer(&h).analyses().len(), 1);
    let (id, a) = layer(&h).analyses()[0].clone();
    assert_eq!(a.name, "Draft 1");
    assert!(a.flip);
    assert!(matches!(
        instance_of(&h, body).shading,
        Shading::Analysis(Analysis::Draft { .. })
    ));
    assert!(has_label(&mut h, "Analysis"));
    click_button(&mut h, "Expand Analysis");
    assert!(has_label(&mut h, "Draft 1"));
    h.kittest().get_by_label("Draft 1").click_secondary();
    h.drive_until_idle();
    h.kittest()
        .get_by_role_and_label(Role::Button, "Show legend")
        .click();
    settle(&mut h);
    let dock = h.app().dock().expect("a dock");
    assert!(dock.contains(amg_ui::dock::DockTab::Panel(amg_ui::inspect::LEGEND_PANEL)));
    assert!(
        has_label(&mut h, "Draft 1 (Draft Analysis)"),
        "legend panel heading"
    );
    assert!(
        has_label_containing(&mut h, "Positive draft"),
        "the legend panel shows it"
    );

    // Hide and show with the eye.
    click_button(&mut h, "Hide Draft 1");
    settle(&mut h);
    assert!(!layer(&h).get(id).unwrap().visible);
    assert_eq!(instance_of(&h, body).shading, Shading::Material);
    click_button(&mut h, "Show Draft 1");
    settle(&mut h);
    assert!(matches!(
        instance_of(&h, body).shading,
        Shading::Analysis(Analysis::Draft { .. })
    ));

    // Edit: double-click opens the dialog on it; Cancel leaves it as it was.
    h.kittest().run_steps(60);
    h.kittest()
        .ctx
        .options_mut(|o| o.input_options.max_double_click_delay = 2.0);
    let node = h.kittest().get_by_label("Draft 1");
    node.click();
    node.click();
    h.kittest().run_steps(3);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(DRAFT_CMD));
    assert_eq!(tool(&mut h).editing(), Some(id));
    assert!(tool(&mut h).draft().flip);
    tool(&mut h).draft_mut().draft_angle = 3f64.to_radians();
    settle(&mut h);
    let Shading::Analysis(Analysis::Draft { required, .. }) = instance_of(&h, body).shading else {
        panic!("draft shading");
    };
    assert!(
        (required - 3f64.to_radians()).abs() < 1e-12,
        "the preview replaces it"
    );
    click_button(&mut h, "Cancel");
    settle(&mut h);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(layer(&h).get(id).unwrap().draft_angle, 1f64.to_radians());
    let Shading::Analysis(Analysis::Draft { required, .. }) = instance_of(&h, body).shading else {
        panic!("draft shading");
    };
    assert!((required - 1f64.to_radians()).abs() < 1e-12);

    // Delete from the context menu: the folder goes away with its last row.
    h.kittest().get_by_label("Draft 1").click_secondary();
    h.drive_until_idle();
    h.kittest()
        .get_by_role_and_label(Role::Button, "Delete")
        .click();
    settle(&mut h);
    assert!(layer(&h).analyses().is_empty());
    assert!(!has_label(&mut h, "Draft 1"));
    assert_eq!(instance_of(&h, body).shading, Shading::Material);
}

/// Curvature: the field is computed (Meyer et al. on the mesh), uploaded and bound with the
/// rainbow map over the automatic range; the mean curvature of an r = 10 sphere is 0.1.
#[test]
fn curvature_map_uploads_a_field_and_shows_its_legend() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let m = sphere(10.0, 4);
    let vertices = m.positions.len();
    let body = add_mesh(&mut h, m);
    start(&mut h, CURVATURE_CMD);
    settle(&mut h);
    let inst = instance_of(&h, body);
    let Shading::Field(b) = &inst.shading else {
        panic!("a field overlay, got {:?}", inst.shading);
    };
    assert_eq!(b.map, CURVATURE_MAP);
    assert_eq!(b.map, ColorMap::Rainbow);
    assert!(b.range.0 > 0.09 && b.range.1 < 0.11, "{:?}", b.range);
    let slot = inst.field.expect("a field slot");
    assert_eq!(cpu_backend(&h).field_len(slot), Some(vertices as u32));
    let values = layer(&h).values_of(body).expect("values");
    let mean = values.iter().sum::<f64>() / values.len() as f64;
    assert!((mean - 0.1).abs() < 0.002, "mean curvature {mean}");
    assert!(has_label_containing(&mut h, "Mean curvature"));

    // Gaussian: another upload of the same computation (no recompute).
    let jobs = layer(&h).jobs_started();
    tool(&mut h).draft_mut().curvature = amg_features::inspect::fields::CurvatureKind::Gaussian;
    settle(&mut h);
    assert_eq!(layer(&h).jobs_started(), jobs + 1, "one upload, no compute");
    let inst = instance_of(&h, body);
    let Shading::Field(b) = &inst.shading else {
        panic!("{:?}", inst.shading);
    };
    assert!(b.range.0 > 0.009 && b.range.1 < 0.011, "{:?}", b.range);
    // Bands and a typed range.
    {
        let a = tool(&mut h).draft_mut();
        a.banded = true;
        a.range = Some((0.0, 0.02));
    }
    settle(&mut h);
    let Shading::Field(b) = &instance_of(&h, body).shading else {
        panic!("a field");
    };
    assert_eq!(b.range, (0.0, 0.02));
    assert!(b.bands.is_some());
    click_button(&mut h, "OK");
    settle(&mut h);
    assert_eq!(layer(&h).analyses()[0].1.name, "Curvature Map 1");
    assert!(matches!(instance_of(&h, body).shading, Shading::Field(_)));
}

/// Accessibility from +Z of a cube: the upper corners are accessible, the lower ones not
/// (vertex normals average the faces); the field is 0/1 with green / red out-of-range colours.
#[test]
fn accessibility_marks_blocked_faces() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let block = add_mesh(&mut h, cube(Point3::ZERO, 10.0));
    start(&mut h, ACCESSIBILITY_CMD);
    settle(&mut h);
    let inst = instance_of(&h, block);
    let Shading::Field(b) = &inst.shading else {
        panic!("a field overlay, got {:?}", inst.shading);
    };
    assert_eq!(b.below, OutOfRange::Color(INACCESSIBLE_COLOR));
    assert_eq!(b.above, OutOfRange::Color(ACCESSIBLE_COLOR));
    let v = layer(&h).values_of(block).expect("values");
    let m = match &h.document().evaluated().body(block).unwrap().geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        _ => unreachable!(),
    };
    // A cube's corner vertices average the normals of three faces: those touching the top face
    // lean up (accessible), the bottom ones lean down (not).
    for (p, &a) in m.positions.iter().zip(&v) {
        assert_eq!(a > 0.5, p.z > 5.0, "{p:?}");
    }
    assert!(has_label_containing(&mut h, "Accessible vertices: 50.0 %"));
    // Flip: seen from below, the bottom half.
    click_button(&mut h, "Flip");
    settle(&mut h);
    let v = layer(&h).values_of(block).expect("values");
    for (p, &a) in m.positions.iter().zip(&v) {
        assert_eq!(a > 0.5, p.z < 5.0, "{p:?}");
    }
    click_button(&mut h, "Cancel");
    settle(&mut h);
    assert!(layer(&h).analyses().is_empty());
    assert_eq!(instance_of(&h, block).shading, Shading::Material);
}

/// A running computation shows a spinner and can be cancelled from the dialog; it is not
/// restarted until a setting changes.
#[test]
fn a_running_analysis_can_be_cancelled() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    // Large enough that the job is still running a few frames in.
    let body = add_mesh(
        &mut h,
        amg_mesh::corpus::bench::benchmark_sphere(amg_mesh::corpus::bench::BenchSize::M1, 1),
    );
    // Queue the command and step frames by hand (`run_command` would wait for the job).
    h.app_mut().request_command(ACCESSIBILITY_CMD);
    let t0 = Instant::now();
    while !layer(&h).busy() {
        h.kittest().step();
        assert!(t0.elapsed() < Duration::from_secs(30));
    }
    h.kittest().step();
    if layer(&h).busy() && h.kittest().query_by_label("Cancel analysis").is_some() {
        h.kittest().get_by_label("Cancel analysis").click();
        h.kittest().step();
        assert!(!layer(&h).busy(), "cancel drops the handles at once");
        let t0 = Instant::now();
        while layer(&h).busy() || !h.app().jobs().jobs().is_empty() {
            h.kittest().step();
            assert!(
                t0.elapsed() < Duration::from_secs(5),
                "cancel did not stop the job"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        eprintln!("cancelled after {:?}", t0.elapsed());
        assert!(layer(&h).values_of(body).is_none());
        assert_eq!(instance_of(&h, body).shading, Shading::Material);
        let jobs = layer(&h).jobs_started();
        for _ in 0..10 {
            h.kittest().step();
        }
        assert!(!layer(&h).busy());
        assert_eq!(layer(&h).jobs_started(), jobs, "not restarted");
        // A changed setting runs it again.
        tool(&mut h).draft_mut().flip = true;
        settle(&mut h);
        assert!(layer(&h).values_of(body).is_some());
        assert!(matches!(instance_of(&h, body).shading, Shading::Field(_)));
    } else {
        eprintln!("the job finished before the cancel click");
    }
}

/// Solids are analysed on their display tessellation (split per-face vertices with exact
/// normals): an extruded 20 × 10 × 10 box.
#[cfg(feature = "occt")]
mod solid {
    use amg_core::Point2;
    use amg_doc::stub::ProfileKey;
    use amg_doc::{CreatedId, Document, EntityRef, FeatureId, SketchId, naming::ProfileFp};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{BodyOp, Extrude, OpTarget};
    use amg_jobs::{JobSystem, JobSystemConfig};
    use amg_sketch::build;

    use super::*;

    fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
        let root = doc.design().root();
        let out = doc
            .apply(Command::AddFeature {
                at: None,
                feature: f,
                context: root,
                name: None,
            })
            .unwrap();
        doc.recompute_blocking(&JobSystem::new(JobSystemConfig::default()).unwrap())
            .unwrap();
        out.created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap()
    }

    fn box_doc() -> (Document, BodyId) {
        amg_features::sketch::link();
        let mut doc = Document::new("solid");
        let mut f = SketchFeature::new(PlaneInput::OriginXY);
        f.edit_sketch(|s| build::rectangle_2pt(s, Point2::new(0.0, 0.0), Point2::new(20.0, 10.0)))
            .unwrap();
        let sketch = add(&mut doc, FeatureBox::new(f));
        let g = doc.evaluated().sketch(SketchId(sketch)).unwrap();
        let profiles = g
            .profiles
            .profiles
            .iter()
            .map(|p| EntityRef::Profile {
                sketch: SketchId(sketch),
                profile: ProfileKey(p.id.0),
                fingerprint: Some(ProfileFp(p.fingerprint.clone())),
            })
            .collect();
        let target = OpTarget {
            op: BodyOp::NewBody,
            participants: Vec::new(),
        };
        let ext = add(
            &mut doc,
            FeatureBox::new(Extrude::distance(profiles, "10 mm", target)),
        );
        (
            doc,
            BodyId {
                origin: ext,
                slot: 0,
            },
        )
    }

    fn harness(doc: Document) -> AppHarness {
        amg_features::construct::link();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1600.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("ins05".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h
    }

    #[test]
    fn solids_are_analysed_on_their_display_tessellation() {
        let (doc, body) = box_doc();
        let mut h = harness(doc);
        settle(&mut h);
        let d = Arc::clone(h.scene().display_mesh(body).expect("a display mesh"));
        let n = d.data.positions.len();
        let z = |i: usize| f64::from(d.data.positions[i][2]) + d.data.origin.z;

        // Accessibility from +Z: exactly the top face's vertices (exact normals, split faces).
        start(&mut h, ACCESSIBILITY_CMD);
        settle(&mut h);
        let v = layer(&h).values_of(body).expect("values");
        assert_eq!(v.len(), n);
        for (i, &a) in v.iter().enumerate() {
            let up = d.data.normals[i][2] > 0.5;
            assert_eq!(a > 0.5, up, "vertex {i} at z = {}", z(i));
        }
        let inst = instance_of(&h, body);
        assert_eq!(
            cpu_backend(&h).field_len(inst.field.expect("a field")),
            Some(n as u32)
        );
        click_button(&mut h, "Cancel");
        settle(&mut h);

        // Curvature from the exact normals: a box is flat everywhere.
        start(&mut h, CURVATURE_CMD);
        settle(&mut h);
        let v = layer(&h).values_of(body).expect("values");
        assert_eq!(v.len(), n);
        let worst = v
            .iter()
            .filter(|x| x.is_finite())
            .fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(worst < 1e-6, "box curvature {worst}");
        click_button(&mut h, "Cancel");
        settle(&mut h);

        // Draft: shader shading, and the statistics: top positive, walls insufficient, bottom
        // undercut.
        start(&mut h, DRAFT_CMD);
        settle(&mut h);
        assert!(matches!(
            instance_of(&h, body).shading,
            Shading::Analysis(Analysis::Draft { .. })
        ));
        let s = layer(&h)
            .preview_legend()
            .and_then(|l| l.draft)
            .expect("draft statistics");
        let up = d.data.normals.iter().filter(|n| n[2] > 0.5).count();
        let down = d.data.normals.iter().filter(|n| n[2] < -0.5).count();
        assert_eq!((s.positive, s.negative), (up, down), "{s:?}");
        assert_eq!(s.insufficient, n - up - down);
        click_button(&mut h, "OK");
        settle(&mut h);
        assert_eq!(layer(&h).analyses().len(), 1);
    }
}
