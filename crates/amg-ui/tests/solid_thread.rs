//! S04 SOL-25 in the app: the Thread command opens its generated Fusion-style dialog (faces,
//! Modeled, Full length, Thread type, Size, Class, Direction, Print clearance) with its icon; a
//! preselected cylindrical face fills "Faces"; a modeled thread previews as a job with the busy
//! feedback (OK reads "Computing…") while the UI keeps drawing frames; OK adds one
//! `solid.thread`. Needs a kernel (`occt`) for the rod.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code"
)]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_brep::geom::Surface;
    use amg_core::Point3;
    use amg_doc::naming::{default_kernel, topo_ref_at};
    use amg_doc::{BodyId, Command, CreatedId, Document, EntityRef, FeatureBox, TopoKind};
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::solid::{CylinderPrim, OpTarget, PrimitiveFrame, Thread};
    use amg_render::{Camera, Projection};
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::pick::PickTarget;
    use amg_ui::preview::PreviewState;
    use amg_ui::select::SelItem;
    use amg_ui::testing::AppHarness;
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;

    /// A Ø6 × 20 rod on XY; returns the document and the rod's body.
    fn rod_doc() -> (Document, BodyId) {
        let mut doc = Document::new("sol25-ui");
        let root = doc.design().root();
        let out = doc
            .apply(Command::AddFeature {
                at: None,
                feature: FeatureBox::new(CylinderPrim::new(
                    PrimitiveFrame::xy(),
                    "3 mm",
                    "20 mm",
                    OpTarget::default(),
                )),
                context: root,
                name: None,
            })
            .unwrap();
        let f = out
            .created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap();
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        (doc, BodyId { origin: f, slot: 0 })
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("sol25".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(60.0, -60.0, 40.0),
            target: Point3::new(0.0, 0.0, 10.0),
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

    fn shown(h: &mut AppHarness, label: &str) -> bool {
        h.kittest()
            .query_all_by_label_contains(label)
            .next()
            .is_some()
    }

    /// Steps until the preview is ready and `done`; returns (time, saw "Computing…" on OK,
    /// slowest frame).
    fn wait_preview(
        h: &mut AppHarness,
        done: impl Fn(&amg_doc::Evaluated) -> bool,
    ) -> (Duration, bool, Duration) {
        let t0 = Instant::now();
        let mut saw_busy = false;
        let mut slowest = Duration::ZERO;
        loop {
            let f0 = Instant::now();
            h.kittest().step();
            slowest = slowest.max(f0.elapsed());
            if shown(h, "Computing…") {
                saw_busy = true;
            }
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
                && done(&ev)
            {
                return (t0.elapsed(), saw_busy, slowest);
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn thread_dialog_has_its_icon_and_fusions_fields() {
        let (doc, _) = rod_doc();
        let mut h = harness(doc);
        let meta = amg_features::dialog::registration("solid.thread")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.thread", &meta),
            amg_ui::icons::cmd::SOLID_THREAD
        );
        assert!(
            h.app()
                .registry()
                .has_icon(amg_ui::icons::cmd::SOLID_THREAD)
        );
        h.run_command(feature_dialog::command_id("solid.thread"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("faces")));
        for label in [
            "Faces",
            "Modeled",
            "Full length",
            "Thread type",
            "Direction",
            "Print clearance",
        ] {
            assert!(shown(&mut h, label), "{label} is shown");
        }
        assert!(!shown(&mut h, "Offset"), "Offset only without full length");
        h.kittest().get_by_label("Full length").click();
        h.drive_until_idle();
        for label in ["Length", "Offset", "Start at other end"] {
            assert!(
                shown(&mut h, label),
                "{label} is shown for a partial thread"
            );
        }
    }

    #[test]
    fn modeled_thread_previews_as_a_job_with_busy_feedback_and_commits() {
        let (doc, rod) = rod_doc();
        let mut h = harness(doc);
        // Preselect the rod's cylindrical face.
        let ev = h.document().evaluated().clone();
        let s = match &ev.body(rod).unwrap().geom {
            amg_doc::BodyGeom::Solid(s) => s.brep().unwrap().clone(),
            _ => unreachable!(),
        };
        let side = (0..s.count(amg_brep::SubKind::Face))
            .find(|i| matches!(s.surface(amg_brep::FaceId(*i)), Surface::Cylinder { .. }))
            .unwrap();
        let face = topo_ref_at(&*ev, default_kernel(), rod, TopoKind::Face, side).unwrap();
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![SelItem {
                target: PickTarget::Body {
                    body: rod,
                    instance: 0,
                    sub: Some((TopoKind::Face, side)),
                },
                entity: EntityRef::Topo(face.clone()),
            }]);
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.thread"));
        h.drive_until_idle();
        assert_eq!(
            tool(&mut h).values().get("faces"),
            Some(&FieldValue::Selection(vec![EntityRef::Topo(face.clone())]))
        );
        // Cosmetic: the preview leaves the rod's three faces.
        let (t_cosmetic, _, _) = wait_preview(&mut h, |ev| faces(ev, rod) == 3);
        // Modeled: the preview is a job; OK reads "Computing…" meanwhile.
        h.kittest().get_by_label("Modeled").click();
        let (t_modeled, saw_busy, slowest) = wait_preview(&mut h, |ev| faces(ev, rod) > 20);
        println!(
            "SOL-25 ui: cosmetic preview {t_cosmetic:?}, modeled M6x20 preview {t_modeled:?}, \
             slowest UI frame meanwhile {slowest:?}"
        );
        assert!(saw_busy, "OK reads Computing… while the thread previews");
        assert!(
            slowest < Duration::from_millis(250),
            "the UI keeps drawing: slowest frame {slowest:?}"
        );
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Thread"));
        let t = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Thread>()
            .cloned()
            .expect("a thread was added");
        assert!(t.modeled && t.full_length && t.right_handed && t.size.is_none());
        assert_eq!(t.faces, vec![face]);
        assert!(faces(h.document().evaluated(), rod) > 20);
    }
}
