//! S04 SOL-27 in the app: Patch, Stitch, Unstitch and Reverse Normal are generated commands on
//! the SURFACE tab (Create ▸ Patch, Modify ▸ the others) with their own pictograms; with an open
//! box, the Patch dialog shows Fusion's fields, its preview closes the box, OK commits one
//! `solid.patch` (merged: a solid again) that undoes in one step, and Stitch and Unstitch run
//! from a preselection. The geometry part needs a kernel (`occt`).

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code"
)]

use amg_ui::module::GroupId;
use amg_ui::registry::UiRegistry;
use amg_ui::{command::Placement, feature_dialog, icons};

#[test]
fn the_surface_tools_are_on_the_surface_tab_with_their_own_icons() {
    let reg = UiRegistry::build();
    for (kind, group, label) in [
        ("solid.patch", "design.surface.create", "Patch"),
        ("solid.stitch", "design.surface.modify", "Stitch"),
        ("solid.unstitch", "design.surface.modify", "Unstitch"),
        (
            "solid.reverse_normal",
            "design.surface.modify",
            "Reverse Surface Normal",
        ),
    ] {
        let id = feature_dialog::command_id(kind);
        let cmd = reg.command(id).unwrap_or_else(|| panic!("{kind}"));
        assert_eq!(cmd.label, label);
        assert!(
            cmd.placements
                .iter()
                .any(|p| matches!(p, Placement::Toolbar { group: g, .. } if *g == GroupId(group))),
            "{kind}: {:?}",
            cmd.placements
        );
        let want = icons::icon_for(icons::cmd::FEATURE_SET, kind).expect("a pictogram");
        assert_eq!(cmd.icon, want, "{kind}");
        assert!(
            reg.group_commands(GroupId(group)).any(|(_, c)| c.id == id),
            "{kind} in {group}"
        );
    }
}

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_brep::BrepKernel;
    use amg_core::Point3;
    use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::{
        BodyGeom, BodyId, Command, CreatedId, Document, EntityRef, Evaluated, FeatureBox,
        FeatureId, TopoKind, TopoRef,
    };
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::solid::{
        BoxPrim, DeleteFace, OpTarget, Patch, PrimitiveFrame, Stitch, Unstitch,
    };
    use amg_ui::SelItem;
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::pick::PickTarget;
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

    fn nearest(ev: &Evaluated, body: BodyId, kind: TopoKind, near: Point3) -> (u32, TopoRef) {
        let geom = KernelGeom::new(ev, default_kernel());
        let (i, _) = GeomSource::all(&geom, body, kind)
            .into_iter()
            .min_by(|a, b| {
                let d = |c: Point3| (c - near).length();
                d(a.1.centroid).total_cmp(&d(b.1.centroid))
            })
            .unwrap();
        (i, topo_ref_at(ev, default_kernel(), body, kind, i).unwrap())
    }

    fn brep_of(ev: &Evaluated, b: BodyId) -> amg_brep::Shape {
        match &ev.body(b).expect("the body").geom {
            BodyGeom::Solid(s) => s.brep().expect("a B-rep").clone(),
            other => panic!("{other:?}"),
        }
    }

    fn volume(ev: &Evaluated, b: BodyId) -> f64 {
        default_kernel().mass_props(&brep_of(ev, b)).unwrap().volume
    }

    /// A 10 × 20 × 30 box without its top face (an open surface body).
    fn open_box() -> (Document, BodyId) {
        let mut doc = Document::new("sol27-ui");
        let b = add(
            &mut doc,
            FeatureBox::new(BoxPrim::new(
                PrimitiveFrame::xy(),
                ["10 mm", "20 mm", "30 mm"],
                OpTarget::default(),
            )),
        );
        let body = BodyId { origin: b, slot: 0 };
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        let (_, top) = nearest(
            doc.evaluated(),
            body,
            TopoKind::Face,
            Point3::new(5.0, 10.0, 30.0),
        );
        add(&mut doc, FeatureBox::new(DeleteFace::new(vec![top], false)));
        (doc, body)
    }

    fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
        h.app_mut()
            .active_tool_as::<GenericFeatureTool>()
            .expect("the generic dialog is active")
    }

    /// Steps until a preview is ready; its evaluation.
    fn preview(h: &mut AppHarness) -> std::sync::Arc<Evaluated> {
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
            {
                println!("SOL-27 preview ready after {:?}", t0.elapsed());
                return ev;
            }
            assert!(t0.elapsed() < Duration::from_secs(30), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn patch_dialog_previews_and_commits_one_undoable_step() {
        let (doc, body) = open_box();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol27".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        let ev = h.document().evaluated().clone();
        assert!(brep_of(&ev, body).solids().is_empty(), "an open box");
        // Preselect the four rim edges.
        let rim: Vec<(u32, TopoRef)> = [
            Point3::new(5.0, 0.0, 30.0),
            Point3::new(10.0, 10.0, 30.0),
            Point3::new(5.0, 20.0, 30.0),
            Point3::new(0.0, 10.0, 30.0),
        ]
        .iter()
        .map(|p| nearest(&ev, body, TopoKind::Edge, *p))
        .collect();
        h.app_mut().active_document_mut().selection.set(
            rim.iter()
                .map(|(i, r)| SelItem {
                    target: PickTarget::Body {
                        body,
                        instance: 0,
                        sub: Some((TopoKind::Edge, *i)),
                    },
                    entity: EntityRef::Topo(r.clone()),
                })
                .collect(),
        );
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.patch"));
        h.drive_until_idle();
        let edges: Vec<EntityRef> = rim
            .iter()
            .map(|(_, r)| EntityRef::Topo(r.clone()))
            .collect();
        assert_eq!(
            tool(&mut h).values().get("boundary"),
            Some(&FieldValue::Selection(edges.clone()))
        );
        // Fusion's Patch fields, by label.
        for label in ["Boundary edges", "Continuity", "Merge"] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        // The preview: a new planar patch body of 200 mm².
        let ev = preview(&mut h);
        let patch_body = ev
            .bodies()
            .map(|(id, _)| id)
            .find(|id| *id != body)
            .expect("the patch body");
        let a = default_kernel()
            .mass_props(&brep_of(&ev, patch_body))
            .unwrap()
            .area;
        assert!((a - 200.0).abs() < 1e-9, "{a}");
        // Merge on: the preview closes the box into a solid.
        tool(&mut h)
            .values_mut()
            .0
            .insert(FieldKey("merge"), FieldValue::Bool(true));
        h.drive_until_idle();
        let t0 = Instant::now();
        loop {
            let ev = preview(&mut h);
            if ev.bodies().count() == 1 && (volume(&ev, body) - 6000.0).abs() < 1e-6 {
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(30), "no merged preview");
        }
        // OK: one patch, the box is a solid again; one undo restores the open box.
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Patch"));
        let p = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Patch>()
            .cloned()
            .expect("a patch was added");
        assert!(p.merge);
        assert_eq!(p.boundary, edges);
        let ev = h.document().evaluated().clone();
        assert_eq!(brep_of(&ev, body).solids().len(), 1);
        assert!((volume(&ev, body) - 6000.0).abs() < 1e-6);
        h.run_command(amg_ui::command::CmdId("edit.undo"));
        h.drive_until_idle();
        assert!(brep_of(h.document().evaluated(), body).solids().is_empty());
    }

    #[test]
    fn unstitch_and_stitch_run_from_a_preselection() {
        let (doc, body) = open_box();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("sol27b".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        let ev = h.document().evaluated().clone();
        let (i, side) = nearest(&ev, body, TopoKind::Face, Point3::new(10.0, 10.0, 15.0));
        let sel = |target| SelItem {
            target,
            entity: EntityRef::Topo(side.clone()),
        };
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![sel(PickTarget::Body {
                body,
                instance: 0,
                sub: Some((TopoKind::Face, i)),
            })]);
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.unstitch"));
        h.drive_until_idle();
        assert!(
            h.kittest()
                .query_all_by_label_contains("Faces")
                .next()
                .is_some()
        );
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.document().undo_label(), Some("Unstitch"));
        let u = h.document().design().timeline().nodes().last().unwrap();
        assert!(u.feature.downcast_ref::<Unstitch>().is_some());
        let split = BodyId {
            origin: u.id,
            slot: 0,
        };
        let ev = h.document().evaluated().clone();
        assert_eq!(brep_of(&ev, split).count(amg_brep::SubKind::Face), 1);
        assert_eq!(brep_of(&ev, body).count(amg_brep::SubKind::Face), 4);

        // Stitch the two bodies back from a body preselection.
        h.app_mut().active_document_mut().selection.set(
            [body, split]
                .iter()
                .map(|b| SelItem {
                    target: PickTarget::Body {
                        body: *b,
                        instance: 0,
                        sub: None,
                    },
                    entity: EntityRef::Body(*b),
                })
                .collect(),
        );
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.stitch"));
        h.drive_until_idle();
        for label in ["Stitch surfaces", "Tolerance", "Keep tools"] {
            assert!(
                h.kittest()
                    .query_all_by_label_contains(label)
                    .next()
                    .is_some(),
                "{label} is shown"
            );
        }
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.document().undo_label(), Some("Stitch"));
        let s = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Stitch>()
            .cloned()
            .unwrap();
        assert_eq!(s.bodies, vec![body, split]);
        let ev = h.document().evaluated().clone();
        assert_eq!(brep_of(&ev, body).count(amg_brep::SubKind::Face), 5);
        assert!(ev.body(split).is_none(), "consumed");
    }
}
