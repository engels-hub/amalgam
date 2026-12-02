//! S04 SOL-19 in the app: the Coil and Pipe commands open their generated Fusion-style dialogs
//! with their pictograms and icon rows (rotation, section, section position); the default coil
//! previews as a job with the busy feedback (OK reads "Computing…") while the UI keeps drawing
//! frames, and OK adds one `solid.coil`; a picked path gives a pipe preview, "Hollow" shows the
//! section thickness, and OK adds one hollow `solid.pipe`. Needs a kernel (`occt`).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_core::{Point2, Point3};
    use amg_doc::stub::SketchEntityKey;
    use amg_doc::{Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId, SketchId};
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{Coil, CoilSection, Pipe};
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

    /// A document with a sketch on XZ: up 10, a quarter circle of radius 20, then 20 along X.
    /// Returns the document and a reference to the first line.
    fn path_doc() -> (Document, EntityRef) {
        let mut doc = Document::new("sol19-ui");
        let mut s = SketchFeature::new(PlaneInput::OriginXZ);
        let first = s
            .edit_sketch(|sk| {
                let p = Point2::new;
                let first = sk.add_line(p(0.0, 0.0), p(0.0, 10.0))?;
                sk.add_arc(p(20.0, 10.0), p(20.0, 30.0), p(0.0, 10.0))?;
                sk.add_line(p(20.0, 30.0), p(40.0, 30.0))?;
                Ok(first)
            })
            .unwrap();
        let s = add(&mut doc, FeatureBox::new(s));
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        let first = EntityRef::SketchCurve {
            sketch: SketchId(s),
            curve: SketchEntityKey(u64::from(first.0)),
        };
        (doc, first)
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("sol19".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(60.0, -60.0, 60.0),
            target: Point3::new(10.0, 0.0, 10.0),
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

    fn shown(h: &mut AppHarness, label: &str) -> bool {
        h.kittest()
            .query_all_by_label_contains(label)
            .next()
            .is_some()
    }

    type Eval = std::sync::Arc<amg_doc::Evaluated>;

    /// The current preview, if any.
    fn current(h: &mut AppHarness) -> Option<Eval> {
        match h.app_mut().preview_driver().state().clone() {
            PreviewState::Ready(ev) => Some(ev),
            _ => None,
        }
    }

    /// Steps until a preview other than `old` is ready with a body; returns (time, busy
    /// feedback shown: OK reads "Computing…", slowest frame, the preview).
    fn wait_preview(h: &mut AppHarness, old: Option<&Eval>) -> (Duration, bool, Duration, Eval) {
        let t0 = Instant::now();
        let mut saw_busy = false;
        let mut slowest = Duration::ZERO;
        loop {
            let f0 = Instant::now();
            h.kittest().step();
            slowest = slowest.max(f0.elapsed());
            if shown(h, "Computing…") || tool(h).busy_shown() {
                saw_busy = true;
            }
            if let Some(ev) = current(h)
                && !h.app_mut().preview_driver().is_busy()
                && old.is_none_or(|o| !std::sync::Arc::ptr_eq(o, &ev))
                && ev.bodies().next().is_some()
            {
                return (t0.elapsed(), saw_busy, slowest, ev);
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    fn last_feature<T: amg_doc::Feature + Clone>(h: &AppHarness) -> T {
        h.document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<T>()
            .cloned()
            .expect("the feature was added")
    }

    #[test]
    fn coil_dialog_has_its_icons_and_rows_previews_as_a_job_and_commits() {
        let mut h = harness(Document::new("coil"));
        let meta = amg_features::dialog::registration("solid.coil")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.coil", &meta),
            amg_ui::icons::cmd::SOLID_COIL
        );
        h.run_command(feature_dialog::command_id("solid.coil"));
        let (t_preview, _, slowest, first) = wait_preview(&mut h, None);
        for label in [
            "Diameter",
            "Type",
            "Revolutions",
            "Height",
            "Rotation",
            "Counterclockwise",
            "Clockwise",
            "Angle",
            "Section",
            "Circular",
            "Square",
            "Triangular (external)",
            "Triangular (internal)",
            "Section position",
            "Inside",
            "On center",
            "Outside",
            "Section size",
            "Operation",
        ] {
            assert!(shown(&mut h, label), "{label} is shown");
        }
        // Pitch is hidden for "revolution and height".
        assert!(!shown(&mut h, "Pitch"));
        for (field, option) in [
            ("handed", "cw"),
            ("section", "square"),
            ("section", "triangular_internal"),
            ("position", "outside"),
        ] {
            let id = feature_dialog::option_icon("solid.coil", field, option);
            assert!(h.app().registry().has_icon(id), "{field}/{option}");
        }
        println!(
            "SOL-19 ui: default coil (Ø20, 5 turns, Ø2 section) preview {t_preview:?}, slowest              UI frame {slowest:?}"
        );
        // A square section outside the diameter, clockwise: the preview follows.
        h.kittest().get_by_label("Square").click();
        h.kittest().step();
        h.kittest().get_by_label("Outside").click();
        h.kittest().step();
        h.kittest().get_by_label("Clockwise").click();
        let (t_square, _, slowest_square, square) = wait_preview(&mut h, Some(&first));
        println!("SOL-19 ui: square coil preview {t_square:?}, slowest frame {slowest_square:?}");
        // A long coil (100 turns) previews as a job for longer than the grace period: OK reads
        // "Computing…" meanwhile and the UI keeps drawing frames.
        {
            let v = tool(&mut h).values_mut();
            v.0.insert(FieldKey("revolutions"), FieldValue::expr("100"));
            v.0.insert(FieldKey("height"), FieldValue::expr("400 mm"));
        }
        let (t_long, saw_busy, slowest_long, _) = wait_preview(&mut h, Some(&square));
        println!(
            "SOL-19 ui: 100-turn coil preview {t_long:?}, busy shown {saw_busy}, slowest frame              {slowest_long:?}"
        );
        assert!(
            t_long < Duration::from_millis(150) || saw_busy,
            "OK reads Computing… while a long coil previews"
        );
        for s in [slowest, slowest_square, slowest_long] {
            assert!(
                s < Duration::from_millis(250),
                "the UI keeps drawing: slowest frame {s:?}"
            );
        }
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Coil"));
        let c: Coil = last_feature(&h);
        assert_eq!(c.section, CoilSection::Square);
        assert!(c.left_handed);
        assert_eq!(h.document().evaluated().bodies().count(), 1);
    }

    #[test]
    fn pipe_dialog_previews_a_picked_path_and_commits_a_hollow_pipe() {
        let (doc, first) = path_doc();
        let mut h = harness(doc);
        let meta = amg_features::dialog::registration("solid.pipe")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.pipe", &meta),
            amg_ui::icons::cmd::SOLID_PIPE
        );
        h.run_command(feature_dialog::command_id("solid.pipe"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("path")));
        for label in [
            "Path",
            "Chain selection",
            "Distance",
            "Section",
            "Triangular",
            "Hollow",
        ] {
            assert!(shown(&mut h, label), "{label} is shown");
        }
        assert!(!shown(&mut h, "Section thickness"));
        let sketch = match &first {
            EntityRef::SketchCurve { sketch, .. } => *sketch,
            _ => unreachable!(),
        };
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![SelItem {
                target: PickTarget::Sketch(sketch),
                entity: first.clone(),
            }]);
        h.drive_until_idle();
        match tool(&mut h).values().get("path") {
            Some(FieldValue::Selection(s)) => assert_eq!(s, &vec![first.clone()]),
            other => panic!("{other:?}"),
        }
        let (t_solid, _, _, solid) = wait_preview(&mut h, None);
        h.kittest().get_by_label("Hollow").click();
        h.kittest().step();
        assert!(shown(&mut h, "Section thickness"));
        let (t_hollow, saw_busy, slowest, _) = wait_preview(&mut h, Some(&solid));
        println!(
            "SOL-19 ui: pipe preview {t_solid:?}, hollow pipe preview {t_hollow:?}, busy shown \
             {saw_busy}, slowest UI frame {slowest:?}"
        );
        assert!(
            slowest < Duration::from_millis(250),
            "the UI keeps drawing: slowest frame {slowest:?}"
        );
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Pipe"));
        let p: Pipe = last_feature(&h);
        assert_eq!(p.path, vec![first]);
        assert!(p.hollow.is_some());
        assert_eq!(h.document().evaluated().bodies().count(), 1);
    }
}
