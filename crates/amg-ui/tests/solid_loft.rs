//! S04 SOL-11 in the app: the Loft command opens the generated dialog; picking a square and a
//! circle in the viewport fills the profile list in pick order, the viewport shows S20's
//! correspondence lines and the dialog the twist; the preview (interactive policy) arrives and
//! OK adds one `solid.loft`. Needs a kernel (`occt`) for the sections' wires.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_core::{Point2, Point3};
    use amg_doc::{Command, ConstructionId, CreatedId, Document, EntityRef, FeatureBox, FeatureId};
    use amg_features::construct::{ConstructPlane, OriginEntity, PlaneDef, RefInput};
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::Loft;
    use amg_render::{Camera, Projection};
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::preview::PreviewState;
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

    /// A 20 × 20 square on XY and a circle r = 5 on a plane 30 mm above.
    fn loft_doc() -> Document {
        let mut doc = Document::new("sol11-ui");
        let mut s = SketchFeature::new(PlaneInput::OriginXY);
        s.edit_sketch(|sk| {
            amg_sketch::build::rectangle_2pt(sk, Point2::new(-10.0, -10.0), Point2::new(10.0, 10.0))
        })
        .unwrap();
        add(&mut doc, FeatureBox::new(s));
        let plane = add(
            &mut doc,
            FeatureBox::new(ConstructPlane {
                def: PlaneDef::Offset {
                    base: RefInput::Origin(OriginEntity::XYPlane),
                    distance: amg_doc::Expr::Inline(amg_doc::ExprSrc("30 mm".into())),
                },
            }),
        );
        let mut c = SketchFeature::new(PlaneInput::Ref(EntityRef::Construction(ConstructionId(
            plane,
        ))));
        c.edit_sketch(|sk| sk.add_circle(Point2::new(0.0, 0.0), 5.0))
            .unwrap();
        add(&mut doc, FeatureBox::new(c));
        doc
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol11".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(10.0, 5.0, 150.0),
            target: Point3::new(10.0, 5.0, 0.0),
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
    fn loft_dialog_picks_profiles_shows_correspondence_previews_and_commits() {
        let mut h = harness(loft_doc());
        h.run_command(feature_dialog::command_id("solid.loft"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("profiles")));
        // The square (seen past the circle's rim), then the circle.
        h.click_world(Point3::new(8.0, 8.0, 0.0));
        h.drive_until_idle();
        h.click_world(Point3::new(0.0, 0.0, 30.0));
        h.drive_until_idle();
        let picked = match tool(&mut h).values().get("profiles") {
            Some(FieldValue::Selection(s)) => s.clone(),
            other => panic!("{other:?}"),
        };
        assert_eq!(picked.len(), 2, "{picked:?}");
        // Live correspondence: one line per square corner, from z = 0 to z = 30.
        let g = tool(&mut h).guides().cloned().expect("live guides");
        assert_eq!(g.lines.len(), 4, "{g:?}");
        assert!(
            g.lines
                .iter()
                .all(|(p, q)| p.z.abs() < 1e-9 && (q.z - 30.0).abs() < 1e-9)
        );
        assert!(
            g.notes.iter().any(|n| n.starts_with("Twist 1 → 2")),
            "{g:?}"
        );
        assert!(
            h.kittest()
                .query_all_by_label_contains("Twist 1 → 2")
                .next()
                .is_some(),
            "the twist read-out is shown"
        );
        assert!(!h.app().tool_overlays().is_empty());
        // The preview arrives with the lofted body.
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
            {
                let committed = h.document().evaluated().clone();
                let new = ev
                    .bodies()
                    .filter(|(id, _)| committed.body(*id).is_none())
                    .count();
                assert_eq!(new, 1, "one previewed body");
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(20), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
        println!("SOL-11 loft preview ready after {:?}", t0.elapsed());
        // OK adds one loft through the two picks, in pick order.
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Loft"));
        let l = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Loft>()
            .cloned()
            .expect("a loft was added");
        assert_eq!(
            l.sections
                .iter()
                .map(|s| s.entity.clone())
                .collect::<Vec<_>>(),
            picked
        );
        // The square's sketch (the first feature) first.
        let first = h.document().design().timeline().nodes().next().unwrap().id;
        assert!(matches!(
            picked[0],
            EntityRef::Profile { sketch, .. } if sketch.0 == first
        ));
    }
}
