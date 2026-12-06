//! IMP-15: the Volumetric Lattice dialog (`implicit.lattice`, UI-05 generic renderer) in the
//! app: the command and its pictogram in Design > Solid > Create; the cell gallery (icon rows
//! with generated pictograms, the six strut cells wrapped into two rows); the preselection fills
//! the body; the live guides draw one lattice cell; a wall thinner than the minimum feature
//! shows the warning under the fields and in the preview banner; the preview (body prepared in
//! the preview job, busy spinner after the grace) settles and OK commits one undo step.
//! IMP-09: the Mapping choice shows the fields of the chosen conformal mapping (cells around and
//! inner radius; path curves and path radius, which hide the orientation), the rotation fields
//! hide behind "Rotate lattice" (the dialog still fits 720 pt, `hit_targets.rs`), the guide note
//! gives the cell size around, and OK commits a cylindrical lattice.
//! IMP-14: the "Voronoi foam" family shows the Seed and hides the galleries, the per-axis
//! sizes, the mapping and the rotation; the guide describes the foam; the preview (the foam is
//! built in the preview job) settles without blocking frames and OK commits the seeded foam.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code; measurements are printed"
)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::dialog::{FieldKey, FieldValue};
use amg_features::implicit::{
    ConformalParam, LATTICE_KIND, LatticeCellParam, LatticeFeature, cell_option_ids,
};
use amg_implicit::{StrutCell, TpmsMode};
use amg_mesh::IndexedMesh;
use amg_ui::feature_dialog::{GenericFeatureTool, command_id, option_icon};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;
use serde::{Deserialize, Serialize};

/// Test-only mesh body source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct MeshSource(IndexedMesh);

impl Feature for MeshSource {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.0.clone())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(MeshSource, "test.imp15_ui_mesh", version = 1);

fn add(doc: &mut Document, f: impl Feature + 'static) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(f),
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn sphere_mesh(r: f64) -> MeshSource {
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, r, 4);
    MeshSource(IndexedMesh::new(s.positions, s.triangles).unwrap())
}

/// A harness on `doc` (recomputed) with `bodies` selected.
fn harness(doc: Document, bodies: &[BodyId]) -> AppHarness {
    amg_features::implicit::link();
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 1100.0))
        .build();
    let id = h.app_mut().add_document("imp15".into(), doc);
    h.app_mut().activate(id);
    settle_jobs(&mut h);
    let items: Vec<SelItem> = bodies
        .iter()
        .map(|b| {
            SelItem::from_target(PickTarget::Body {
                body: *b,
                instance: 0,
                sub: None,
            })
            .unwrap()
        })
        .collect();
    h.app_mut().active_document_mut().selection.set(items);
    settle_jobs(&mut h);
    h
}

/// Steps frames until the app's background jobs and scene updates are done for 20 frames in
/// a row (opening a large mesh body starts display and analysis jobs that can take longer
/// than `drive_until_idle`'s 10 s in a debug build); prints what ran and for how long. The
/// frames themselves are checked: the UI thread never waits for those jobs.
fn settle_jobs(h: &mut AppHarness) {
    let t0 = Instant::now();
    let mut seen: Vec<String> = Vec::new();
    let (mut idle, mut slowest) = (0, Duration::ZERO);
    while idle < 20 {
        let f0 = Instant::now();
        h.kittest().step();
        slowest = slowest.max(f0.elapsed());
        let jobs = h.app().jobs().jobs();
        for j in &jobs {
            if !seen.iter().any(|s| s == j.label.as_ref()) {
                seen.push(j.label.to_string());
            }
        }
        let busy = !jobs.is_empty() || h.app().input_busy() || h.app().scene().pending() > 0;
        idle = if busy { 0 } else { idle + 1 };
        assert!(
            t0.elapsed() < Duration::from_secs(300),
            "jobs never finish: {seen:?}"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
    if t0.elapsed() > Duration::from_secs(1) {
        println!(
            "IMP-15 UI: opening the document ran {seen:?} for {:?}, slowest frame {slowest:?}",
            t0.elapsed()
        );
    }
}

fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
    h.app_mut()
        .active_tool_as::<GenericFeatureTool>()
        .expect("the generic dialog is active")
}

fn start(h: &mut AppHarness) {
    h.app_mut().request_command(command_id(LATTICE_KIND));
    steps(h, 5);
}

fn steps(h: &mut AppHarness, n: usize) {
    for _ in 0..n {
        h.kittest().step();
    }
}

fn shown(h: &mut AppHarness, label: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(label)
        .next()
        .is_some()
}

fn set(h: &mut AppHarness, key: &'static str, v: FieldValue) {
    tool(h).values_mut().0.insert(FieldKey(key), v);
}

/// Steps frames until the preview of the current values is ready and OK is enabled; returns
/// (time, slowest frame, busy feedback shown).
fn settle(h: &mut AppHarness) -> (Duration, Duration, bool) {
    use amg_ui::preview::PreviewState;
    let t0 = Instant::now();
    let mut slowest = Duration::ZERO;
    let mut busy = false;
    loop {
        let f0 = Instant::now();
        h.kittest().step();
        slowest = slowest.max(f0.elapsed());
        let state = h.app_mut().preview_driver().state().clone();
        let t = tool(h);
        busy |= t.busy_shown();
        let settled = matches!(state, PreviewState::Ready(_) | PreviewState::Failed(_));
        if settled && !t.busy_shown() && t.ok_state().is_enabled() {
            if let PreviewState::Failed(m) = &state {
                panic!("the preview failed: {m}");
            }
            return (t0.elapsed(), slowest, busy);
        }
        assert!(
            t0.elapsed() < Duration::from_secs(300),
            "the preview never settles"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn nodes(h: &AppHarness) -> usize {
    h.document().design().timeline().nodes().count()
}

#[test]
fn the_lattice_command_and_every_cell_pictogram_are_registered() {
    amg_features::implicit::link();
    let reg = amg_ui::UiRegistry::build();
    let id = command_id(LATTICE_KIND);
    let c = reg
        .commands()
        .find(|c| c.id == id)
        .expect("Volumetric Lattice command");
    assert!(c.icon.0.contains("implicit-lattice"), "{}", c.icon.0);
    assert!(reg.has_icon(c.icon));
    for (field, option, _) in cell_option_ids() {
        let icon = option_icon(LATTICE_KIND, field, option);
        assert!(reg.has_icon(icon), "{}", icon.0);
    }
    for (field, option) in [
        ("family", "surface"),
        ("family", "strut"),
        ("family", "foam"),
        ("tpms_mode", "sheet"),
        ("tpms_mode", "network"),
        ("tpms_mode", "inverse"),
    ] {
        assert!(
            reg.has_icon(option_icon(LATTICE_KIND, field, option)),
            "{field} {option}"
        );
    }
}

/// The dialog on a preselected mesh body: fields and gallery, the strut gallery wrapped into
/// two rows of three, the live cell guide, the minimum-feature warning (notes and banner), the
/// preview settles without blocking frames, OK commits one undo step.
#[test]
fn lattice_dialog_shows_the_gallery_warns_previews_and_commits() {
    let mut doc = Document::new("imp15");
    let m = add(&mut doc, sphere_mesh(15.0));
    let mut h = harness(doc, &[body(m)]);
    start(&mut h);
    for label in [
        "Body",
        "Cell family",
        "Surface cell",
        "Surface mode",
        "Gyroid",
        "Schwarz P",
        "Lidinoid",
        "Sheet",
        "Cell size",
        "Thickness",
        "Skin",
        "Open faces",
        "Solid faces",
        "Minimum feature",
    ] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    assert!(!shown(&mut h, "Strut cell"), "struts hidden for surfaces");
    assert_eq!(
        tool(&mut h).values().get("body"),
        Some(&FieldValue::Selection(vec![amg_doc::EntityRef::Body(
            body(m)
        )])),
        "the preselection fills the body"
    );
    // The live guide: one cell (12 edges) at the body centre, and the cell count note.
    steps(&mut h, 3);
    let g = tool(&mut h).guides().cloned().expect("guides");
    assert_eq!(g.lines.len(), 12, "one lattice cell");
    assert!(
        g.notes.iter().any(|n| n.contains("cells across")),
        "{:?}",
        g.notes
    );
    let (t_preview, slowest, busy) = settle(&mut h);
    println!(
        "IMP-15 UI: gyroid preview of a 5 120-triangle mesh settled in {t_preview:?}, slowest \
         frame {slowest:?}, busy shown {busy}"
    );
    assert!(slowest < Duration::from_millis(250), "{slowest:?}");

    // Struts: the gallery of six wraps into two rows of three.
    set(&mut h, "family", FieldValue::Choice("strut"));
    set(&mut h, "strut_cell", FieldValue::Choice("kelvin"));
    steps(&mut h, 4);
    assert!(shown(&mut h, "Strut cell"));
    assert!(!shown(&mut h, "Surface mode"));
    let rect = |h: &mut AppHarness, l: &str| h.kittest().get_by_label(l).rect();
    let (cubic, fcc, octet, diamond) = (
        rect(&mut h, "Cubic"),
        rect(&mut h, "FCC"),
        rect(&mut h, "Octet"),
        rect(&mut h, "Diamond"),
    );
    assert!(
        (cubic.center().y - fcc.center().y).abs() < 1.0,
        "Cubic, BCC, FCC: one row"
    );
    assert!(
        octet.center().y > cubic.bottom() - 1.0,
        "Octet starts the second row"
    );
    assert!((octet.center().y - diamond.center().y).abs() < 1.0);
    assert!((octet.left() - cubic.left()).abs() < 2.0, "rows aligned");

    // A strut thinner than the minimum feature: warning under the fields and in the banner.
    set(&mut h, "value", FieldValue::expr("0.3 mm"));
    steps(&mut h, 3);
    assert!(
        shown(&mut h, "below the minimum feature size"),
        "the note warns live"
    );
    settle(&mut h);
    steps(&mut h, 2);
    let warnings = h
        .kittest()
        .query_all_by_label_contains("below the minimum feature size")
        .count();
    assert!(warnings >= 2, "note and preview banner ({warnings})");

    let before = nodes(&h);
    h.kittest().get_by_label("OK").click();
    settle_jobs(&mut h);
    assert_eq!(nodes(&h), before + 1, "one feature");
    let last = h.document().design().timeline().nodes().last().unwrap().id;
    let ev = h.document().evaluated();
    assert!(matches!(ev.node(last).unwrap().health, Health::Warning(_)));
    assert!(matches!(
        ev.body(body(m)).unwrap().geom,
        BodyGeom::Implicit(_)
    ));
    let f = h
        .document()
        .design()
        .timeline()
        .node(last)
        .unwrap()
        .1
        .feature
        .get()
        .as_any()
        .downcast_ref::<LatticeFeature>()
        .cloned()
        .unwrap();
    assert_eq!(f.cell, LatticeCellParam::Strut(StrutCell::Kelvin));
    assert!(f.skin.is_some(), "skin on by default");
    assert!(h.app_mut().active_document_mut().document.undo());
    settle_jobs(&mut h);
    assert_eq!(nodes(&h), before);
}

/// Editing a committed lattice: the dialog reads the feature back (network gyroid), and a
/// cell-size edit commits.
#[test]
fn lattice_dialog_edits_a_committed_lattice() {
    let mut doc = Document::new("imp15");
    let m = add(&mut doc, sphere_mesh(12.0));
    let lat = add(
        &mut doc,
        LatticeFeature::new(
            body(m),
            LatticeCellParam::Tpms {
                kind: amg_implicit::TpmsKind::Gyroid,
                mode: TpmsMode::Network,
            },
            "6 mm",
            "0.5 mm",
        ),
    );
    let mut h = harness(doc, &[]);
    h.app_mut().edit_feature(lat);
    steps(&mut h, 5);
    let v = tool(&mut h).values().clone();
    assert_eq!(v.get("tpms_mode"), Some(&FieldValue::Choice("network")));
    assert_eq!(v.get("skin"), Some(&FieldValue::Bool(false)));
    set(&mut h, "cell_size", FieldValue::expr("8 mm"));
    settle(&mut h);
    h.kittest().get_by_label("OK").click();
    settle_jobs(&mut h);
    let ev = h.document().evaluated();
    assert_eq!(ev.node(lat).unwrap().health, Health::Ok);
}

/// A large mesh (81 920 triangles) with the sampled body field (0.5 mm): the preview job prepares
/// the body (BVH, winding numbers) and bakes it while frames keep drawing; the dialog shows its
/// busy spinner after the grace. Timed from the command.
#[test]
fn lattice_dialog_prepares_a_large_mesh_in_the_preview_job() {
    let mut doc = Document::new("imp15");
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, 40.0, 6);
    let tris = s.triangles.len();
    let m = add(
        &mut doc,
        MeshSource(IndexedMesh::new(s.positions, s.triangles).unwrap()),
    );
    let mut h = harness(doc, &[body(m)]);
    amg_features::implicit::clear_prepared_bodies();
    let t0 = Instant::now();
    h.app_mut().request_command(command_id(LATTICE_KIND));
    let t_command = t0.elapsed();
    let f0 = Instant::now();
    h.kittest().step();
    let mut open_slowest = f0.elapsed();
    println!("IMP-15 UI: command request {t_command:?}, first dialog frame {open_slowest:?}");
    set(&mut h, "body_field", FieldValue::Choice("sampled"));
    set(&mut h, "body_cell", FieldValue::expr("0.5 mm"));
    for _ in 0..5 {
        let f0 = Instant::now();
        h.kittest().step();
        open_slowest = open_slowest.max(f0.elapsed());
    }
    let (t_settle, slowest, busy) = settle(&mut h);
    let t_preview = t0.elapsed();
    println!(
        "IMP-15 UI: lattice preview of a {tris}-triangle mesh (prepare + bake at 0.5 mm) {t_preview:?} \
         from the command ({t_settle:?} after the first 5 frames), slowest frame \
         {:?}, busy shown {busy}",
        slowest.max(open_slowest)
    );
    assert!(
        slowest.max(open_slowest) < Duration::from_millis(250),
        "frames keep drawing"
    );
    assert!(
        t_preview < amg_ui::busy::BUSY_GRACE || busy,
        "a slow preview shows the dialog spinner"
    );
    // The commit recomputes in a job and reuses the prepared body and the bake (cached per body
    // geometry); frames keep drawing.
    h.kittest().get_by_label("OK").click();
    let t1 = Instant::now();
    let mut commit_slowest = Duration::ZERO;
    loop {
        let f0 = Instant::now();
        h.kittest().step();
        commit_slowest = commit_slowest.max(f0.elapsed());
        if !h.app().input_busy()
            && t1.elapsed() > Duration::from_millis(50)
            && matches!(
                h.document().recompute_status(),
                amg_doc::RecomputeStatus::Idle
            )
        {
            break;
        }
        assert!(
            t1.elapsed() < Duration::from_secs(300),
            "the recompute never ends"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    let t_commit = t1.elapsed();
    println!("IMP-15 UI: commit + recompute {t_commit:?}, slowest frame {commit_slowest:?}");
    assert!(
        commit_slowest < Duration::from_millis(250),
        "{commit_slowest:?}"
    );
    let last = h.document().design().timeline().nodes().last().unwrap().id;
    assert_eq!(
        h.document().evaluated().node(last).unwrap().health,
        Health::Ok
    );
}

/// IMP-09: the Mapping choice and its conditional fields; a cylindrical gyroid previews and
/// commits.
#[test]
fn lattice_dialog_maps_the_cells_conformally() {
    let mut doc = Document::new("imp09");
    let m = add(&mut doc, sphere_mesh(15.0));
    let mut h = harness(doc, &[body(m)]);
    start(&mut h);
    assert!(shown(&mut h, "Mapping"));
    assert_eq!(
        tool(&mut h).values().get("mapping"),
        Some(&FieldValue::Choice("box")),
        "a box grid by default"
    );
    for label in ["Cells around", "Inner radius", "Path curves", "Path radius"] {
        assert!(!shown(&mut h, label), "{label} hidden for a box grid");
    }
    // The rotation fields hide behind "Rotate lattice" while the lattice is not rotated.
    assert!(shown(&mut h, "Rotate lattice"));
    assert!(!shown(&mut h, "Rotation X"));
    set(&mut h, "rotate", FieldValue::Bool(true));
    steps(&mut h, 3);
    assert!(shown(&mut h, "Rotation X"));

    set(&mut h, "mapping", FieldValue::Choice("cylindrical"));
    set(&mut h, "cells_around", FieldValue::expr("12"));
    set(&mut h, "inner_radius", FieldValue::expr("5 mm"));
    steps(&mut h, 4);
    for label in ["Cells around", "Inner radius", "Rotation X"] {
        assert!(
            shown(&mut h, label),
            "{label} shown for a cylindrical mapping"
        );
    }
    for label in ["Path curves", "Path radius"] {
        assert!(
            !shown(&mut h, label),
            "{label} hidden for a cylindrical mapping"
        );
    }
    steps(&mut h, 3);
    let g = tool(&mut h).guides().cloned().expect("guides");
    assert!(
        g.notes.iter().any(|n| n.contains("12 cells around")),
        "{:?}",
        g.notes
    );
    let (t, slowest, _) = settle(&mut h);
    println!("IMP-09 UI: cylindrical gyroid preview settled in {t:?}, slowest frame {slowest:?}");
    assert!(slowest < Duration::from_millis(250), "{slowest:?}");

    // Along a path: the path fields show, the orientation hides.
    set(&mut h, "mapping", FieldValue::Choice("path"));
    steps(&mut h, 4);
    for label in ["Path curves", "Path radius"] {
        assert!(shown(&mut h, label), "{label} shown for a path");
    }
    for label in ["Cells around", "Rotate lattice", "Rotation X"] {
        assert!(!shown(&mut h, label), "{label} hidden for a path");
    }

    set(&mut h, "mapping", FieldValue::Choice("cylindrical"));
    steps(&mut h, 2);
    settle(&mut h);
    let before = nodes(&h);
    h.kittest().get_by_label("OK").click();
    settle_jobs(&mut h);
    assert_eq!(nodes(&h), before + 1, "one feature");
    let last = h.document().design().timeline().nodes().last().unwrap().id;
    assert_eq!(
        h.document().evaluated().node(last).unwrap().health,
        Health::Ok
    );
    let f = h
        .document()
        .design()
        .timeline()
        .node(last)
        .unwrap()
        .1
        .feature
        .get()
        .as_any()
        .downcast_ref::<LatticeFeature>()
        .cloned()
        .unwrap();
    assert!(
        matches!(f.conformal, Some(ConformalParam::Cylindrical { .. })),
        "{:?}",
        f.conformal
    );
}

/// IMP-14: the Voronoi foam family: Seed shown, galleries, per-axis sizes, mapping and rotation
/// hidden, the foam guide note, the preview built in the job, OK commits the seeded foam.
#[test]
fn lattice_dialog_builds_a_voronoi_foam() {
    let mut doc = Document::new("imp14");
    let m = add(&mut doc, sphere_mesh(15.0));
    let mut h = harness(doc, &[body(m)]);
    start(&mut h);
    assert!(shown(&mut h, "Voronoi foam"), "the family option");
    assert!(!shown(&mut h, "Seed"), "no seed for surfaces");
    set(&mut h, "family", FieldValue::Choice("foam"));
    set(&mut h, "seed", FieldValue::Int(5));
    set(&mut h, "cell_size", FieldValue::expr("4 mm"));
    steps(&mut h, 4);
    for label in ["Seed", "Cell size", "Thickness", "Skin"] {
        assert!(shown(&mut h, label), "{label} shown for a foam");
    }
    for label in [
        "Surface cell",
        "Surface mode",
        "Strut cell",
        "Size per axis",
        "Mapping",
        "Rotate lattice",
    ] {
        assert!(!shown(&mut h, label), "{label} hidden for a foam");
    }
    steps(&mut h, 3);
    let g = tool(&mut h).guides().cloned().expect("guides");
    assert!(
        g.notes
            .iter()
            .any(|n| n.contains("Voronoi foam: mean strut 4.00 mm")),
        "{:?}",
        g.notes
    );
    assert_eq!(g.lines.len(), 12, "one foam cell");
    let (t, slowest, busy) = settle(&mut h);
    println!(
        "IMP-14 UI: foam preview of a 5 120-triangle sphere settled in {t:?}, slowest frame          {slowest:?}, busy shown {busy}"
    );
    assert!(slowest < Duration::from_millis(250), "{slowest:?}");
    let before = nodes(&h);
    h.kittest().get_by_label("OK").click();
    settle_jobs(&mut h);
    assert_eq!(nodes(&h), before + 1, "one feature");
    let last = h.document().design().timeline().nodes().last().unwrap().id;
    assert_eq!(
        h.document().evaluated().node(last).unwrap().health,
        Health::Ok
    );
    let f = h
        .document()
        .design()
        .timeline()
        .node(last)
        .unwrap()
        .1
        .feature
        .get()
        .as_any()
        .downcast_ref::<LatticeFeature>()
        .cloned()
        .unwrap();
    assert_eq!(f.cell, LatticeCellParam::Stochastic { seed: 5 });
    assert!(f.conformal.is_none());
}
