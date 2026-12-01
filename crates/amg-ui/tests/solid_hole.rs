//! S04 SOL-12 in the app: the Hole command opens its generated Fusion-style dialog with its
//! icon and the icon rows (placement, hole type, tap type, drill point); a sketch point in
//! "Sketch points" gives a preview; a modelled M6 tapped hole previews as a job with the busy
//! feedback (OK reads "Computing…", a spinner) while the UI keeps drawing frames; OK adds one
//! `solid.hole`. Needs a kernel (`occt`) for the plate.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_core::{Point2, Point3};
    use amg_doc::stub::SketchEntityKey;
    use amg_doc::{
        BodyId, Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId, SketchId,
    };
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{Extrude, Hole, OpTarget, TapType, ThreadSize};
    use amg_render::{Camera, Projection};
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::pick::PickTarget;
    use amg_ui::preview::PreviewState;
    use amg_ui::select::SelItem;
    use amg_ui::testing::AppHarness;
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;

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
        out.created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap()
    }

    /// A 40 × 40 × 20 plate on XY and a sketch on XY with a point at its centre. Returns the
    /// document, the plate's extrude and the point.
    fn hole_doc() -> (Document, FeatureId, EntityRef) {
        let mut doc = Document::new("sol12-ui");
        let mut s = SketchFeature::new(PlaneInput::OriginXY);
        s.edit_sketch(|sk| {
            let pts = [[0.0, 0.0], [40.0, 0.0], [40.0, 40.0], [0.0, 40.0]];
            for i in 0..4 {
                let (a, b) = (pts[i], pts[(i + 1) % 4]);
                sk.add_line(Point2::new(a[0], a[1]), Point2::new(b[0], b[1]))?;
            }
            Ok(())
        })
        .unwrap();
        let s = add(&mut doc, FeatureBox::new(s));
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        let g = doc.evaluated().sketch(SketchId(s)).unwrap();
        let profiles: Vec<EntityRef> = g
            .profiles
            .profiles
            .iter()
            .map(|p| EntityRef::Profile {
                sketch: SketchId(s),
                profile: amg_doc::stub::ProfileKey(p.id.0),
                fingerprint: Some(amg_doc::naming::ProfileFp(p.fingerprint.clone())),
            })
            .collect();
        let plate = add(
            &mut doc,
            FeatureBox::new(Extrude::distance(profiles, "20 mm", OpTarget::default())),
        );
        let mut p = SketchFeature::new(PlaneInput::OriginXY);
        let point = p
            .edit_sketch(|sk| sk.add_point(Point2::new(20.0, 20.0)))
            .unwrap();
        let sketch = add(&mut doc, FeatureBox::new(p));
        let point = EntityRef::SketchPoint {
            sketch: SketchId(sketch),
            point: SketchEntityKey(u64::from(point.0)),
        };
        (doc, plate, point)
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("sol12".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(20.0, -60.0, -60.0),
            target: Point3::new(20.0, 20.0, 10.0),
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        h.drive_until_idle();
        h
    }

    fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
        h.app_mut()
            .active_tool_as::<GenericFeatureTool>()
            .expect("the generic dialog is active")
    }

    fn faces(ev: &amg_doc::Evaluated, b: BodyId) -> u32 {
        match &ev.body(b).unwrap().geom {
            amg_doc::BodyGeom::Solid(s) => s.brep().unwrap().count(amg_brep::SubKind::Face),
            _ => 0,
        }
    }

    /// Steps until the preview is ready; returns (time, saw "Computing…" on OK, slowest frame).
    fn wait_preview(
        h: &mut AppHarness,
        done: impl Fn(&amg_doc::Evaluated) -> bool,
    ) -> (Duration, bool, Duration, std::sync::Arc<amg_doc::Evaluated>) {
        let t0 = Instant::now();
        let mut saw_busy = false;
        let mut slowest = Duration::ZERO;
        loop {
            let f0 = Instant::now();
            h.kittest().step();
            slowest = slowest.max(f0.elapsed());
            if h.kittest()
                .query_all_by_label("Computing…")
                .next()
                .is_some()
            {
                saw_busy = true;
            }
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
                && done(&ev)
            {
                return (t0.elapsed(), saw_busy, slowest, ev);
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn hole_dialog_has_its_icons_and_rows() {
        let (doc, _, _) = hole_doc();
        let mut h = harness(doc);
        let meta = amg_features::dialog::registration("solid.hole")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.hole", &meta),
            amg_ui::icons::cmd::SOLID_HOLE
        );
        h.run_command(feature_dialog::command_id("solid.hole"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("points")));
        for label in [
            "Placement",
            "From sketch",
            "Single hole",
            "At point",
            "Extents",
            "Hole type",
            "Simple hole",
            "Counterbore",
            "Countersink",
            "Hole tap type",
            "Clearance",
            "Tapped",
            "Taper tapped",
            "Drill point",
            "Flat",
            "Print clearance",
        ] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        // The option icons are registered with the app's icons.
        for (field, option) in [
            ("hole_type", "counterbore"),
            ("tap", "tapped"),
            ("drill_point", "angle"),
            ("placement", "sketch"),
        ] {
            let id = feature_dialog::option_icon("solid.hole", field, option);
            assert!(h.app().registry().has_icon(id), "{field}/{option}");
        }
        // A counterbore shows its sizes; a tapped hole its thread fields.
        h.kittest().get_by_label("Counterbore").click();
        h.drive_until_idle();
        assert!(
            h.kittest()
                .query_all_by_label_contains("Counterbore diameter")
                .next()
                .is_some()
        );
        h.kittest().get_by_label("Tapped").click();
        h.drive_until_idle();
        for label in ["Thread type", "Size", "Class", "Modeled", "Full tap depth"] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown for a tapped hole"
            );
        }
    }

    #[test]
    fn modeled_tapped_hole_previews_as_a_job_with_busy_feedback_and_commits() {
        let (doc, plate, point) = hole_doc();
        let plate = BodyId {
            origin: plate,
            slot: 0,
        };
        let mut h = harness(doc);
        h.run_command(feature_dialog::command_id("solid.hole"));
        h.drive_until_idle();
        let sketch = match &point {
            EntityRef::SketchPoint { sketch, .. } => *sketch,
            _ => unreachable!(),
        };
        // Sketch points have no viewport pick target yet (whole sketches only), so the pick goes
        // into the selection with the sketch as its stand-in target.
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![SelItem {
                target: PickTarget::Sketch(sketch),
                entity: point.clone(),
            }]);
        h.drive_until_idle();
        match tool(&mut h).values().get("points") {
            Some(FieldValue::Selection(s)) => assert_eq!(s, &vec![point.clone()]),
            other => panic!("{other:?}"),
        }
        // Drill into the plate (the sketch is on its bottom face) and preview a simple hole.
        h.kittest().get_by_label("Flip direction").click();
        let before = faces(h.document().evaluated(), plate);
        let (t_simple, _, _, _) = wait_preview(&mut h, |ev| faces(ev, plate) > before);
        // A modelled M6 thread: the preview is a job; OK reads "Computing…" meanwhile.
        h.kittest().get_by_label("Tapped").click();
        h.kittest().step();
        h.kittest().get_by_label("Modeled").click();
        let (t_thread, saw_busy, slowest, ev) = wait_preview(&mut h, |ev| faces(ev, plate) > 20);
        println!(
            "SOL-12 ui: simple hole preview {t_simple:?}, modeled M6 preview {t_thread:?}, \
             slowest UI frame meanwhile {slowest:?}"
        );
        assert!(saw_busy, "OK reads Computing… while the thread previews");
        assert!(
            faces(&ev, plate) > 20,
            "the preview has the thread faces ({})",
            faces(&ev, plate)
        );
        assert!(
            slowest < Duration::from_millis(250),
            "the UI keeps drawing: slowest frame {slowest:?}"
        );
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Hole"));
        let hole = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Hole>()
            .cloned()
            .expect("a hole was added");
        assert_eq!(
            hole.tap,
            TapType::Tapped {
                size: ThreadSize::iso("M6x1"),
                modeled: true,
                thread_depth: None,
            }
        );
        assert!(hole.flip);
        assert!(faces(h.document().evaluated(), plate) > 20);
    }
}
