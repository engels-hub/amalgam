//! S04 SOL-21 in the app: the Fillet dialog has Fusion's *Corner type* (Rolling ball / Setback)
//! with the setback (Automatic / Distance) and its distance; picking the three edges of a box
//! corner previews rolling-ball corners, switching to Setback previews the setback patch as a
//! job with the busy feedback while the UI keeps drawing frames, a too small distance shows the
//! smallest that fits, and OK adds one `solid.fillet` with setback corners. Needs a kernel
//! (`occt`).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[cfg(feature = "occt")]
mod occt {
    use std::time::{Duration, Instant};

    use amg_core::Point3;
    use amg_doc::naming::{GeomClass, GeomSource, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::{
        BodyId, Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId, TopoKind,
    };
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::solid::{CornerType, Fillet};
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

    /// A box `size` (mm) at the origin with faces named by their normal (`XMin#0 … ZMax#0`),
    /// like amg-doc's `test.brep_box` (behind amg-doc's `test-features`, which amg-ui's tests
    /// don't enable).
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    struct Sol21Box {
        size: [f64; 3],
    }

    impl amg_doc::Feature for Sol21Box {
        fn inputs(&self) -> Vec<amg_doc::Dependency> {
            Vec::new()
        }

        fn compute(
            &self,
            ctx: &mut amg_doc::RecomputeCtx<'_>,
        ) -> Result<amg_doc::FeatureOutput, amg_doc::FeatureError> {
            use amg_brep::{SubKind, SubShape};
            let kerr = |e: amg_brep::KernelError| amg_doc::FeatureError::Kernel(e.to_string());
            let k = ctx.kernel();
            let r = k
                .make_box(&amg_core::Plane::XY, amg_core::Vec3::from_array(self.size))
                .map_err(kerr)?;
            let mut b = ctx.naming_builder();
            b.from_history(&[], &r.history);
            for f in 0..r.shape.count(SubKind::Face) {
                let g = k
                    .sub_geom(
                        &r.shape,
                        SubShape {
                            kind: SubKind::Face,
                            index: f,
                        },
                    )
                    .map_err(kerr)?;
                let a = g.axis.unwrap_or(amg_core::Vec3::ZERO).to_array();
                let (i, v) = a
                    .into_iter()
                    .enumerate()
                    .max_by(|x, y| x.1.abs().total_cmp(&y.1.abs()))
                    .unwrap();
                let tag =
                    ["XMin", "XMax", "YMin", "YMax", "ZMin", "ZMax"][2 * i + usize::from(v > 0.0)];
                b.generated(TopoKind::Face, f, amg_doc::naming::Role::new(tag, 0), None);
            }
            let (naming, _) = b
                .finish_report(k, &r.shape)
                .map_err(|e| amg_doc::FeatureError::Kernel(e.to_string()))?;
            Ok(amg_doc::FeatureOutput {
                bodies: vec![amg_doc::BodyChange {
                    id: ctx.new_body_id(0),
                    change: amg_doc::BodyChangeKind::Created {
                        geom: amg_doc::BodyGeom::Solid(amg_doc::stub::Shape::from_brep(r.shape)),
                        naming: Some(naming),
                    },
                }],
                ..amg_doc::FeatureOutput::default()
            })
        }
    }

    amg_doc::register_feature!(Sol21Box, "uitest.sol21_box", version = 1);

    /// A 40 mm box.
    fn box_doc() -> (Document, BodyId) {
        let mut doc = Document::new("sol21-ui");
        let f = add(
            &mut doc,
            FeatureBox::new(Sol21Box {
                size: [40.0, 40.0, 40.0],
            }),
        );
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        (doc, BodyId { origin: f, slot: 0 })
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("sol21".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(100.0, -80.0, 100.0),
            target: Point3::new(20.0, 20.0, 20.0),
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

    fn current(h: &mut AppHarness) -> Option<Eval> {
        match h.app_mut().preview_driver().state().clone() {
            PreviewState::Ready(ev) => Some(ev),
            _ => None,
        }
    }

    /// Steps until a preview other than `old` is ready; returns (time, busy feedback shown,
    /// slowest frame, the preview).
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

    /// Face classes of `body` in `ev`, counted: (spheres, others than planes/cylinders/spheres).
    fn corner_faces(ev: &amg_doc::Evaluated, body: BodyId) -> (usize, usize) {
        let geom = KernelGeom::new(ev, default_kernel());
        let all = GeomSource::all(&geom, body, TopoKind::Face);
        let spheres = all
            .iter()
            .filter(|(_, fp)| fp.class == GeomClass::Sphere)
            .count();
        let patches = all
            .iter()
            .filter(|(_, fp)| {
                !matches!(
                    fp.class,
                    GeomClass::Plane | GeomClass::Cylinder | GeomClass::Sphere
                )
            })
            .count();
        (spheres, patches)
    }

    /// The edge of `body` whose centroid is nearest `p`, as a selection item.
    fn edge_item(doc: &Document, body: BodyId, p: [f64; 3]) -> SelItem {
        let ev = doc.evaluated();
        let geom = KernelGeom::new(&**ev, default_kernel());
        let p = Point3::from_array(p);
        let (i, _) = GeomSource::all(&geom, body, TopoKind::Edge)
            .into_iter()
            .min_by(|a, b| {
                (a.1.centroid - p)
                    .length()
                    .total_cmp(&(b.1.centroid - p).length())
            })
            .unwrap();
        SelItem {
            target: PickTarget::Body {
                body,
                instance: 0,
                sub: Some((TopoKind::Edge, i)),
            },
            entity: EntityRef::Topo(
                topo_ref_at(&**ev, default_kernel(), body, TopoKind::Edge, i).unwrap(),
            ),
        }
    }

    #[test]
    fn fillet_dialog_offers_setback_corners_previews_them_as_a_job_and_commits() {
        let (doc, body) = box_doc();
        let items: Vec<SelItem> = [[20.0, 0.0, 40.0], [40.0, 20.0, 40.0], [40.0, 0.0, 20.0]]
            .iter()
            .map(|p| edge_item(&doc, body, *p))
            .collect();
        let mut h = harness(doc);
        h.app_mut().active_document_mut().selection.set(items);
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.fillet"));
        {
            let v = tool(&mut h).values_mut();
            v.0.insert(FieldKey("radius"), FieldValue::expr("5 mm"));
        }
        let (t_rb, _, _, rolling) = wait_preview(&mut h, None);
        // The dropdown shows its option as the combo box's value, not a label.
        assert!(shown(&mut h, "Corner type"));
        assert_eq!(
            tool(&mut h).values_mut().0.get(&FieldKey("corner_type")),
            Some(&FieldValue::Choice("rolling_ball"))
        );
        assert!(!shown(&mut h, "Setback distance"));
        assert_eq!(
            corner_faces(&rolling, body),
            (1, 0),
            "rolling ball: a sphere"
        );

        // Setback corners (automatic setback): the preview follows as a job.
        tool(&mut h)
            .values_mut()
            .0
            .insert(FieldKey("corner_type"), FieldValue::Choice("setback"));
        let (t_sb, saw_busy, slowest, setback) = wait_preview(&mut h, Some(&rolling));
        assert!(shown(&mut h, "Setback"));
        assert_eq!(
            tool(&mut h).values_mut().0.get(&FieldKey("setback_mode")),
            Some(&FieldValue::Choice("auto"))
        );
        assert_eq!(
            corner_faces(&setback, body),
            (0, 6),
            "setback: six patch quads"
        );
        println!(
            "SOL-21 ui: rolling-ball preview {t_rb:?}; setback preview {t_sb:?}, busy shown \
             {saw_busy}, slowest UI frame {slowest:?}"
        );
        assert!(
            t_sb < Duration::from_millis(150) || saw_busy,
            "OK reads Computing… while the setback corner previews"
        );
        assert!(
            slowest < Duration::from_millis(250),
            "the UI keeps drawing: slowest frame {slowest:?}"
        );

        // A distance below the smallest that fits: the dialog shows why.
        {
            let v = tool(&mut h).values_mut();
            v.0.insert(FieldKey("setback_mode"), FieldValue::Choice("distance"));
            v.0.insert(FieldKey("setback"), FieldValue::expr("2 mm"));
        }
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if shown(&mut h, "smallest that fits") {
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no misfit message");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(shown(&mut h, "Setback distance"));

        // 9 mm fits: preview, then OK.
        tool(&mut h)
            .values_mut()
            .0
            .insert(FieldKey("setback"), FieldValue::expr("9 mm"));
        let (t_d, _, _, nine) = wait_preview(&mut h, Some(&setback));
        assert_eq!(corner_faces(&nine, body), (0, 6));
        println!("SOL-21 ui: 9 mm setback preview {t_d:?}");
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None);
        assert_eq!(h.document().undo_label(), Some("Fillet"));
        let f: Fillet = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Fillet>()
            .cloned()
            .expect("the fillet was added");
        // OK promotes the typed distance to a named parameter (S11), like every dialog value.
        let CornerType::Setback {
            distance: Some(amg_doc::Expr::Param(p)),
            corners,
        } = &f.corner
        else {
            panic!("{:?}", f.corner);
        };
        assert!(corners.is_empty());
        assert_eq!(
            h.document()
                .design()
                .params()
                .get(*p)
                .unwrap()
                .expr
                .as_str(),
            "9 mm"
        );
        assert_eq!(corner_faces(h.document().evaluated(), body), (0, 6));
    }
}
