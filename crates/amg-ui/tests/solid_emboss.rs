//! S04 SOL-26 in the app: with a cylinder's side face preselected, the Emboss command opens the
//! generated dialog (Fusion's Emboss fields) with the face filled and the profile field active;
//! picking a square in the viewport fills it, the depth arrow sits on the face, the preview
//! (interactive policy) shows the boss, a deboss preview the pocket, and OK adds one
//! `solid.emboss` that undoes in one step. Needs a kernel (`occt`).

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code"
)]

#[cfg(feature = "occt")]
mod occt {
    use std::f64::consts::PI;
    use std::time::{Duration, Instant};

    use amg_brep::BrepKernel;
    use amg_core::{Point2, Point3, Vec3};
    use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::{
        BodyGeom, BodyId, Command, ConstructionId, CreatedId, Document, EntityRef, Evaluated,
        FeatureBox, FeatureId, SketchId, TopoKind,
    };
    use amg_features::construct::{ConstructPlane, OriginEntity, PlaneDef, RefInput};
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{CylinderPrim, Emboss, EmbossKind, OpTarget, PrimitiveFrame};
    use amg_render::{Camera, Projection};
    use amg_ui::SelItem;
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::pick::PickTarget;
    use amg_ui::preview::PreviewState;
    use amg_ui::testing::AppHarness;
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;

    const CYLINDER: f64 = PI * 400.0 * 40.0;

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

    /// A cylinder r 20, 40 high, and a 10 mm square sketched on a plane 30 mm off XZ.
    fn emboss_doc() -> (Document, BodyId, FeatureId) {
        let mut doc = Document::new("sol26-ui");
        let cyl = add(
            &mut doc,
            FeatureBox::new(CylinderPrim::new(
                PrimitiveFrame::xy(),
                "20 mm",
                "40 mm",
                OpTarget::default(),
            )),
        );
        let plane = add(
            &mut doc,
            FeatureBox::new(ConstructPlane {
                def: PlaneDef::Offset {
                    base: RefInput::Origin(OriginEntity::XZPlane),
                    distance: amg_doc::Expr::Inline(amg_doc::ExprSrc("30 mm".into())),
                },
            }),
        );
        let mut s = SketchFeature::new(PlaneInput::Ref(EntityRef::Construction(ConstructionId(
            plane,
        ))));
        s.edit_sketch(|sk| {
            amg_sketch::build::rectangle_2pt(sk, Point2::new(-5.0, 15.0), Point2::new(5.0, 25.0))
        })
        .unwrap();
        let sketch = add(&mut doc, FeatureBox::new(s));
        (
            doc,
            BodyId {
                origin: cyl,
                slot: 0,
            },
            sketch,
        )
    }

    fn volume(ev: &Evaluated, b: BodyId) -> f64 {
        match &ev.body(b).expect("the body").geom {
            BodyGeom::Solid(s) => {
                default_kernel()
                    .mass_props(s.brep().expect("a B-rep"))
                    .unwrap()
                    .volume
            }
            other => panic!("{other:?}"),
        }
    }

    fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
        h.app_mut()
            .active_tool_as::<GenericFeatureTool>()
            .expect("the generic dialog is active")
    }

    /// Steps until a preview is ready; the previewed volume of `body`.
    fn preview_volume(h: &mut AppHarness, body: BodyId) -> f64 {
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
            {
                println!("SOL-26 emboss preview ready after {:?}", t0.elapsed());
                return volume(&ev, body);
            }
            assert!(t0.elapsed() < Duration::from_secs(30), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn emboss_dialog_picks_the_profile_previews_and_commits_one_undoable_step() {
        let (doc, body, sketch) = emboss_doc();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol26".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        // The sketch plane and the square's centre; look at it from outside the cylinder.
        let plane = h
            .document()
            .evaluated()
            .sketch(SketchId(sketch))
            .unwrap()
            .plane;
        let centre = plane.to_world(Point2::new(0.0, 20.0));
        let away = Vec3::new(centre.x, centre.y, 0.0).normalize();
        h.app_mut().active_document_mut().camera = Camera {
            eye: centre + away * 150.0,
            target: centre,
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        // Preselect the cylinder's side face.
        let ev = h.document().evaluated().clone();
        let geom = KernelGeom::new(&*ev, default_kernel());
        let (side, _) = GeomSource::all(&geom, body, TopoKind::Face)
            .into_iter()
            .min_by(|a, b| {
                let d = |c: Point3| (c - Point3::new(0.0, 0.0, 20.0)).length();
                d(a.1.centroid).total_cmp(&d(b.1.centroid))
            })
            .unwrap();
        let face = topo_ref_at(&*ev, default_kernel(), body, TopoKind::Face, side).unwrap();
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![SelItem {
                target: PickTarget::Body {
                    body,
                    instance: 0,
                    sub: Some((TopoKind::Face, side)),
                },
                entity: EntityRef::Topo(face.clone()),
            }]);
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.emboss"));
        h.drive_until_idle();
        assert_eq!(
            tool(&mut h).values().get("face"),
            Some(&FieldValue::Selection(vec![EntityRef::Topo(face.clone())]))
        );
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("profiles")));
        // Fusion's Emboss fields, by label.
        for label in [
            "Sketch profiles",
            "Face",
            "Depth",
            "Effect",
            "Placement",
            "Horizontal distance",
            "Vertical distance",
            "Rotation angle",
        ] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        // Pick the square in the viewport.
        h.click_world(centre);
        h.drive_until_idle();
        let picked = match tool(&mut h).values().get("profiles") {
            Some(FieldValue::Selection(s)) => s.clone(),
            other => panic!("{other:?}"),
        };
        assert!(
            matches!(picked.as_slice(), [EntityRef::Profile { sketch: s, .. }] if s.0 == sketch),
            "{picked:?}"
        );
        // The depth arrow rises from the face under the square's centre: its handle sits at the
        // depth (r 20 + 1), pointing out of the face.
        h.kittest().step();
        let gizmo = tool(&mut h).gizmo_of("depth").expect("the depth arrow");
        let amg_ui::manip::GizmoPrim::Arrow { origin, dir, .. } = gizmo else {
            panic!("{gizmo:?}");
        };
        let radial = Vec3::new(origin.x, origin.y, 0.0);
        assert!((radial.length() - 21.0).abs() < 1e-6, "{origin}");
        assert!((origin.z - 20.0).abs() < 1e-6, "{origin}");
        assert!(dir.get().dot(radial.normalize()) > 0.999, "{dir:?}");
        // The preview raises the square by 1 mm, wrapped: 0.25 rad·(21² − 20²)·10.
        let boss = 0.5 * 0.5 * (441.0 - 400.0) * 10.0;
        let v = preview_volume(&mut h, body);
        assert!((v - CYLINDER - boss).abs() < 1e-6 * boss, "{v}");
        // Deboss previews a pocket.
        tool(&mut h)
            .values_mut()
            .0
            .insert(FieldKey("effect"), FieldValue::Choice("deboss"));
        h.drive_until_idle();
        let pocket = 0.5 * 0.5 * (400.0 - 361.0) * 10.0;
        let t0 = Instant::now();
        loop {
            let v = preview_volume(&mut h, body);
            if (v - (CYLINDER - pocket)).abs() < 1e-6 * pocket {
                break;
            }
            assert!(
                t0.elapsed() < Duration::from_secs(30),
                "no deboss preview: {v}"
            );
        }
        // OK adds one emboss (one undo step); undo removes it.
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Emboss"));
        let e = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Emboss>()
            .cloned()
            .expect("an emboss was added");
        assert_eq!(e.kind, EmbossKind::Deboss);
        assert_eq!(e.profiles, picked);
        assert_eq!(e.face, Some(face));
        let v = volume(h.document().evaluated(), body);
        assert!((v - (CYLINDER - pocket)).abs() < 1e-6 * pocket, "{v}");
        h.run_command(amg_ui::command::CmdId("edit.undo"));
        h.drive_until_idle();
        assert!(
            h.document()
                .design()
                .timeline()
                .nodes()
                .all(|n| n.feature.downcast_ref::<Emboss>().is_none()),
            "undo removes the emboss"
        );
        let v = volume(h.document().evaluated(), body);
        assert!((v - CYLINDER).abs() < 1e-6 * CYLINDER, "{v}");
    }
}
