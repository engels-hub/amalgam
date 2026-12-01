//! S04 SOL-14 in the app: the Boundary Fill command opens its generated Fusion-style dialog with
//! its icon; picking two crossing cylinders as tools lists their cells (a job) as check boxes
//! outlined in the viewport; OK stays off until a cell is checked; checking the lens previews it
//! and OK adds one `solid.boundary_fill` that removes the tools. Editing it lists the cells
//! again from the state before the fill (its tools are gone after it). Needs a kernel (`occt`).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_brep::BrepKernel;
    use amg_core::Point3;
    use amg_doc::{
        BodyGeom, BodyId, Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId,
    };
    use amg_features::construct::{OriginEntity, RefInput};
    use amg_features::dialog::FieldKey;
    use amg_features::solid::{BoundaryFill, CylinderPrim, OpTarget, PrimitiveFrame};
    use amg_render::{Camera, Projection};
    use amg_ui::command::Enablement;
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::pick::PickTarget;
    use amg_ui::preview::PreviewState;
    use amg_ui::select::SelItem;
    use amg_ui::testing::AppHarness;
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;

    /// The lens of two r 10 cylinders crossing at right angles: 16 r³ / 3.
    const LENS: f64 = 16.0 * 1000.0 / 3.0;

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

    fn cylinder(plane: OriginEntity) -> CylinderPrim {
        let ex = |s: &str| amg_doc::Expr::Inline(amg_doc::ExprSrc(s.to_owned()));
        let mut frame = PrimitiveFrame::on(RefInput::Origin(plane));
        frame.u = ex("30 mm");
        frame.v = ex("30 mm");
        CylinderPrim::new(frame, "10 mm", "60 mm", OpTarget::default())
    }

    /// Cylinders along X and Z through (30, 30, 30).
    fn doc() -> (Document, [BodyId; 2]) {
        let mut doc = Document::new("sol14-ui");
        let ids = [OriginEntity::YZPlane, OriginEntity::XYPlane]
            .map(|p| add(&mut doc, FeatureBox::new(cylinder(p))));
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        (doc, ids.map(|origin| BodyId { origin, slot: 0 }))
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol14".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(120.0, -90.0, 110.0),
            target: Point3::new(30.0, 30.0, 30.0),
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

    /// Steps until the check list is listed.
    fn wait_for_cells(h: &mut AppHarness) -> Vec<String> {
        let t0 = Instant::now();
        loop {
            h.drive_until_idle();
            let t = tool(h);
            if !t.check_list_busy()
                && let Some(items) = t.check_items()
            {
                return items.iter().map(|i| i.label.clone()).collect();
            }
            assert!(t0.elapsed() < Duration::from_secs(20), "no cell list");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    fn volume(ev: &amg_doc::Evaluated, b: BodyId) -> f64 {
        match &ev.body(b).unwrap().geom {
            BodyGeom::Solid(s) => {
                amg_doc::naming::default_kernel()
                    .mass_props(s.brep().unwrap())
                    .unwrap()
                    .volume
            }
            _ => 0.0,
        }
    }

    #[test]
    fn boundary_fill_lists_cells_previews_the_checked_cell_and_commits() {
        let meta = amg_features::dialog::registration("solid.boundary_fill")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.boundary_fill", &meta),
            amg_ui::icons::cmd::SOLID_BOUNDARY_FILL
        );
        let (doc, cyl) = doc();
        let mut h = harness(doc);
        h.run_command(feature_dialog::command_id("solid.boundary_fill"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("tools")));
        for label in ["Tools", "Remove tools", "Operation"] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        // Both cylinders as tools.
        let items: Vec<SelItem> = cyl
            .iter()
            .map(|b| SelItem {
                target: PickTarget::Body {
                    body: *b,
                    instance: 0,
                    sub: None,
                },
                entity: EntityRef::Body(*b),
            })
            .collect();
        h.app_mut().active_document_mut().selection.set(items);
        let t0 = Instant::now();
        let labels = wait_for_cells(&mut h);
        println!("SOL-14 cells listed after {:?}: {labels:?}", t0.elapsed());
        // The lens and the four arms.
        assert_eq!(labels.len(), 5, "{labels:?}");
        let lens = labels
            .iter()
            .position(|l| l.ends_with(&format!("{LENS:.2} mm³")))
            .expect("the lens is listed");
        for l in &labels {
            assert!(
                h.kittest().query_by_label(l).is_some(),
                "{l} has a check box"
            );
        }
        assert_eq!(tool(&mut h).check_flags(), vec![false; 5]);
        assert!(matches!(
            tool(&mut h).ok_state(),
            Enablement::Disabled(r) if r.contains("check at least one cell")
        ));
        // Every cell is outlined while the dialog is open (unchecked: thin and dashed).
        let outlined = h.app().tool_overlays().primitive_count();
        assert!(outlined >= 5, "{outlined} outline polylines");

        // Check the lens with its check box.
        h.kittest().get_by_label(&labels[lens]).click();
        h.drive_until_idle();
        let mut flags = vec![false; 5];
        flags[lens] = true;
        assert_eq!(tool(&mut h).check_flags(), flags);
        assert_eq!(tool(&mut h).ok_state(), &Enablement::Enabled);
        // The preview: a new body of the lens' volume, the tools removed (Fusion's default).
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
            {
                let bodies: Vec<BodyId> = ev.bodies().map(|(id, _)| id).collect();
                assert_eq!(bodies.len(), 1, "{bodies:?}");
                let v = volume(&ev, bodies[0]);
                assert!((v - LENS).abs() <= 1e-6 * LENS, "{v}");
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(20), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Boundary Fill"));
        let (fill_id, fill) = {
            let n = h.document().design().timeline().nodes().last().unwrap();
            (
                n.id,
                n.feature
                    .downcast_ref::<BoundaryFill>()
                    .cloned()
                    .expect("a boundary fill was added"),
            )
        };
        assert_eq!(fill.cells.len(), 1);
        assert!(fill.remove_tools);
        let ev = h.document().evaluated().clone();
        assert!(cyl.iter().all(|b| ev.body(*b).is_none()), "tools removed");
        let filled = BodyId {
            origin: fill_id,
            slot: 0,
        };
        assert!((volume(&ev, filled) - LENS).abs() <= 1e-6 * LENS);

        // Edit: the cells are listed from the state before the fill, the lens checked.
        h.app_mut().edit_feature(fill_id);
        let labels = wait_for_cells(&mut h);
        assert_eq!(labels.len(), 5, "{labels:?}");
        let flags = tool(&mut h).check_flags();
        assert_eq!(flags.iter().filter(|f| **f).count(), 1);
        assert!(
            labels[flags.iter().position(|f| *f).unwrap()].ends_with(&format!("{LENS:.2} mm³"))
        );
        // Check every cell: the fill becomes the union of the two cylinders.
        for i in 0..5 {
            assert!(tool(&mut h).set_check(i, true));
        }
        assert_eq!(tool(&mut h).check_flags(), vec![true; 5]);
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        let ev = h.document().evaluated().clone();
        let union = 2.0 * std::f64::consts::PI * 100.0 * 60.0 - LENS;
        let v = volume(&ev, filled);
        assert!((v - union).abs() <= 1e-6 * union, "{v} vs {union}");
    }
}
