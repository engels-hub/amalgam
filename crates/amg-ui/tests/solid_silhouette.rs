//! S04 SOL-22 in the app: the Silhouette Split command opens its generated Fusion-style dialog
//! (target body, view direction, "Split body") with its icon; picking a cylinder and the front
//! view previews the faces split into two half cylinders as a job (the busy feedback shows while
//! a preview runs past the grace period, the UI keeps drawing frames); "Split body" previews two
//! bodies, and OK adds one `solid.silhouette_split`. Needs a kernel (`occt`).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use amg_brep::geom::Surface;
    use amg_core::Point3;
    use amg_doc::{
        BodyGeom, BodyId, Command, CreatedId, Document, EntityRef, Evaluated, FeatureBox, FeatureId,
    };
    use amg_features::construct::{OriginEntity, RefInput};
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::solid::{CylinderPrim, OpTarget, PrimitiveFrame, SilhouetteSplit};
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

    /// A cylinder r 10, 20 high, on XY at the origin.
    fn doc() -> (Document, BodyId) {
        let mut doc = Document::new("sol22-ui");
        let f = add(
            &mut doc,
            FeatureBox::new(CylinderPrim::new(
                PrimitiveFrame::on(RefInput::Origin(OriginEntity::XYPlane)),
                "10 mm",
                "20 mm",
                OpTarget::default(),
            )),
        );
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        (doc, BodyId { origin: f, slot: 0 })
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("sol22".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(60.0, -60.0, 50.0),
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

    fn shown(h: &mut AppHarness, label: &str) -> bool {
        h.kittest()
            .query_all_by_label_contains(label)
            .next()
            .is_some()
    }

    /// The faces of each body of `ev`, sorted.
    fn face_counts(ev: &Evaluated) -> Vec<u32> {
        let mut v: Vec<u32> = ev
            .bodies()
            .filter_map(|(_, b)| match &b.geom {
                BodyGeom::Solid(s) => s.brep().map(|s| s.count(amg_brep::SubKind::Face)),
                _ => None,
            })
            .collect();
        v.sort_unstable();
        v
    }

    /// Curved faces of every body of `ev`.
    fn curved_faces(ev: &Evaluated) -> usize {
        ev.bodies()
            .filter_map(|(_, b)| match &b.geom {
                BodyGeom::Solid(s) => s.brep().map(|s| {
                    s.faces()
                        .filter(|f| !matches!(s.surface(*f), Surface::Plane(_)))
                        .count()
                }),
                _ => None,
            })
            .sum()
    }

    /// Steps until a preview other than `old` is ready and `want` holds for it; returns (time the
    /// preview job ran, i.e. the state was `Computing` (the debounce wait before it is not work),
    /// busy feedback shown: OK reads "Computing…" or the dialog spinner, slowest frame, preview).
    fn wait_preview(
        h: &mut AppHarness,
        old: Option<&Arc<Evaluated>>,
        want: impl Fn(&Evaluated) -> bool,
    ) -> (Duration, bool, Duration, Arc<Evaluated>) {
        let t0 = Instant::now();
        let mut saw_busy = false;
        let mut slowest = Duration::ZERO;
        let mut computing: Option<Instant> = None;
        loop {
            let f0 = Instant::now();
            h.kittest().step();
            slowest = slowest.max(f0.elapsed());
            if computing.is_none()
                && matches!(
                    h.app_mut().preview_driver().state(),
                    PreviewState::Computing
                )
            {
                computing = Some(Instant::now());
            }
            if shown(h, "Computing…") || tool(h).busy_shown() {
                saw_busy = true;
            }
            if let PreviewState::Ready(ev) = h.app_mut().preview_driver().state().clone()
                && !h.app_mut().preview_driver().is_busy()
                && old.is_none_or(|o| !Arc::ptr_eq(o, &ev))
                && want(&ev)
            {
                let ran = computing.map_or(Duration::ZERO, |c| c.elapsed());
                return (ran, saw_busy, slowest, ev);
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no preview");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn silhouette_split_dialog_previews_the_halves_then_the_split_body_and_commits() {
        let meta = amg_features::dialog::registration("solid.silhouette_split")
            .unwrap()
            .command;
        assert_eq!(
            feature_dialog::icon_of("solid.silhouette_split", &meta),
            amg_ui::icons::cmd::SOLID_SILHOUETTE_SPLIT
        );
        let (doc, cyl) = doc();
        let mut h = harness(doc);
        assert!(
            h.app()
                .registry()
                .has_icon(amg_ui::icons::cmd::SOLID_SILHOUETTE_SPLIT)
        );
        h.run_command(feature_dialog::command_id("solid.silhouette_split"));
        h.drive_until_idle();
        assert_eq!(tool(&mut h).active_field(), Some(FieldKey("body")));
        for label in ["Target body", "View direction", "Split body"] {
            assert!(shown(&mut h, label), "{label} is shown");
        }
        // The direction pick is hidden until "Selected direction".
        assert!(!shown(&mut h, "Direction reference"));

        // Pick the cylinder as the target body.
        h.app_mut()
            .active_document_mut()
            .selection
            .set(vec![SelItem {
                target: PickTarget::Body {
                    body: cyl,
                    instance: 0,
                    sub: None,
                },
                entity: EntityRef::Body(cyl),
            }]);
        h.drive_until_idle();
        // Seen from the top (the default) a cylinder standing on XY has no silhouette: no
        // preview body changes; the front view splits the lateral face in two.
        let views = (amg_features::dialog::registration("solid.silhouette_split")
            .unwrap()
            .schema)()
        .fields
        .iter()
        .find(|f| f.key == FieldKey("view"))
        .map(|f| match &f.kind {
            amg_features::dialog::FieldKind::Choice { options, .. } => options.len(),
            _ => 0,
        });
        assert_eq!(views, Some(7), "planes, axes and a picked direction");
        {
            let t = tool(&mut h);
            *t.values_mut()
                .0
                .iter_mut()
                .find(|(k, _)| k.0 == "view")
                .unwrap()
                .1 = FieldValue::Choice("xz");
        }
        let (t_faces, busy_faces, slowest_faces, first) =
            wait_preview(&mut h, None, |ev| curved_faces(ev) == 2);
        assert_eq!(face_counts(&first), vec![4]);
        println!(
            "SOL-22 ui: face split preview {t_faces:?} (busy shown {busy_faces}), slowest UI \
             frame {slowest_faces:?}"
        );

        // Split body: two bodies, a half cylinder each.
        h.kittest().get_by_label("Split body").click();
        let (t_body, busy_body, slowest_body, _) =
            wait_preview(&mut h, Some(&first), |ev| face_counts(ev) == vec![4, 4]);
        println!(
            "SOL-22 ui: split body preview {t_body:?} (busy shown {busy_body}), slowest UI frame \
             {slowest_body:?}"
        );
        for (t, busy) in [(t_faces, busy_faces), (t_body, busy_body)] {
            assert!(
                t < amg_ui::busy::BUSY_GRACE || busy,
                "the busy feedback shows while a preview runs past the grace period ({t:?})"
            );
        }
        for s in [slowest_faces, slowest_body] {
            assert!(
                s < Duration::from_millis(250),
                "the UI keeps drawing: slowest frame {s:?}"
            );
        }

        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Silhouette Split"));
        let f = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<SilhouetteSplit>()
            .cloned()
            .expect("a silhouette split was added");
        assert_eq!(f.body, Some(cyl));
        assert_eq!(f.view, RefInput::Origin(OriginEntity::XZPlane));
        assert!(f.split_body);
        assert!(f.faces.is_empty());
        assert_eq!(face_counts(h.document().evaluated()), vec![4, 4]);
    }
}
