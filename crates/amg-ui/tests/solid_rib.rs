//! S04 SOL-13 in the app: the Rib and Web commands open their generated Fusion-style dialogs
//! with their icons; a sketch line across a U-channel in "Curves" gives the preview
//! (the channel with the rib joined) arrives and OK adds one `solid.rib`. Needs a kernel
//! (`occt`) for the channel.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_core::{Point2, Point3};
    use amg_doc::stub::{ProfileKey, SketchEntityKey};
    use amg_doc::{
        BodyId, Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId, SketchId,
    };
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{Extrude, OpTarget, Rib, RibDepth, RibMode};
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

    /// A U-channel open at z = 0 (inside x 2..18, floor top z = −10, y −30..0) and a sketch
    /// line across its opening on XY. Returns the document, the channel's extrude and the line.
    fn rib_doc() -> (Document, FeatureId, EntityRef) {
        let mut doc = Document::new("sol13-ui");
        let pts = [
            [0.0, -12.0],
            [20.0, -12.0],
            [20.0, 0.0],
            [18.0, 0.0],
            [18.0, -10.0],
            [2.0, -10.0],
            [2.0, 0.0],
            [0.0, 0.0],
        ];
        let mut s = SketchFeature::new(PlaneInput::OriginXZ);
        s.edit_sketch(|sk| {
            for i in 0..pts.len() {
                let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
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
                profile: ProfileKey(p.id.0),
                fingerprint: Some(amg_doc::naming::ProfileFp(p.fingerprint.clone())),
            })
            .collect();
        let ch = add(
            &mut doc,
            FeatureBox::new(Extrude::distance(profiles, "30 mm", OpTarget::default())),
        );
        let mut l = SketchFeature::new(PlaneInput::OriginXY);
        let line = l
            .edit_sketch(|sk| sk.add_line(Point2::new(6.0, -15.0), Point2::new(14.0, -15.0)))
            .unwrap();
        let sketch = add(&mut doc, FeatureBox::new(l));
        let curve = EntityRef::SketchCurve {
            sketch: SketchId(sketch),
            curve: SketchEntityKey(u64::from(line.0)),
        };
        (doc, ch, curve)
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol13".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(10.0, -15.0, 120.0),
            target: Point3::new(10.0, -15.0, 0.0),
            up: amg_core::Dir3::Y,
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

    #[test]
    fn rib_dialog_picks_a_curve_previews_and_commits() {
        let (doc, ch, line) = rib_doc();
        let mut h = harness(doc);
        h.run_command(feature_dialog::command_id("solid.rib"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("curves")));
        for label in [
            "Rib direction",
            "Thickness options",
            "Depth options",
            "Flip direction",
        ] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        // The line. Single sketch curves have no viewport pick target yet (whole sketches only,
        // as for SOL-18's thin curves), so the pick goes into the selection with the sketch as
        // its stand-in target; the active field takes it from there.
        let sketch = match &line {
            EntityRef::SketchCurve { sketch, .. } => sketch.0,
            _ => unreachable!(),
        };
        let item = SelItem {
            target: PickTarget::Sketch(SketchId(sketch)),
            entity: line.clone(),
        };
        h.app_mut().active_document_mut().selection.set(vec![item]);
        h.drive_until_idle();
        let picked = match tool(&mut h).values().get("curves") {
            Some(FieldValue::Selection(s)) => s.clone(),
            other => panic!("{other:?}"),
        };
        assert_eq!(picked.len(), 1, "{picked:?}");
        assert_eq!(picked[0], line);
        // The preview: the channel with the rib joined (more faces than before).
        let channel = BodyId {
            origin: ch,
            slot: 0,
        };
        let faces = |ev: &amg_doc::Evaluated| match &ev.body(channel).unwrap().geom {
            amg_doc::BodyGeom::Solid(s) => s.brep().unwrap().count(amg_brep::SubKind::Face),
            _ => 0,
        };
        let before = faces(h.document().evaluated());
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
            {
                assert!(faces(&ev) > before, "the preview joins the rib");
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(20), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
        println!("SOL-13 rib preview ready after {:?}", t0.elapsed());
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Rib"));
        let r = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Rib>()
            .cloned()
            .expect("a rib was added");
        assert_eq!(r.curves, picked);
        assert_eq!(
            (r.mode, r.depth),
            (RibMode::NormalToSketch, RibDepth::ToNext)
        );
    }

    #[test]
    fn web_command_opens_its_dialog_with_its_icon() {
        let (doc, _, _) = rib_doc();
        let mut h = harness(doc);
        for (kind, icon) in [
            ("solid.web", amg_ui::icons::cmd::SOLID_WEB),
            ("solid.rib", amg_ui::icons::cmd::SOLID_RIB),
        ] {
            let meta = amg_features::dialog::registration(kind).unwrap().command;
            assert_eq!(feature_dialog::icon_of(kind, &meta), icon, "{kind}");
        }
        h.run_command(feature_dialog::command_id("solid.web"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("curves")));
        assert!(
            h.kittest()
                .query_all_by_label_contains("Rib direction")
                .next()
                .is_none(),
            "a web has no direction chooser"
        );
    }
}
