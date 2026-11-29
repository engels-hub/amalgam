//! CON-05: the origin in the real app (`AppHarness`, kittest, CPU scene backend and CPU
//! picking).
//!
//! - A new design draws the origin point and the three axes; the planes appear when their
//!   browser eye is turned on; the Origin folder eye hides all of it (drawn and picked).
//! - Origin items are picked in the view: a plane starts a sketch on it, and a plane, an axis
//!   and the point fill the matching CON-04 dialog inputs; Measure takes them too.
//! - The overlays carry the items' pick handles; the drawing is depth tested and the planes
//!   translucent (`origin_style`).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::sync::Arc;

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, Command, Dependency, Document, EntityRef, Feature,
    FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, OriginItem, RecomputeCtx, SketchId,
};
use amg_features::construct::{ConstructAxis, ConstructPlane, ConstructPoint, RefInput};
use amg_features::dialog::FieldValue;
use amg_features::inspect::measure::OperandKind;
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_mesh::IndexedMesh;
use amg_render::{Camera, DepthMode, Projection};
use amg_ui::CommitBatch;
use amg_ui::browser::visibility;
use amg_ui::command::CmdId;
use amg_ui::construct::{ConstructionLayer, ORIGIN_PLANE_ALPHA, origin_style};
use amg_ui::feature_dialog::GenericFeatureTool;
use amg_ui::inspect::{MEASURE_CMD, measure_snapshot};
use amg_ui::pick::{PickMode, PickService as _, PickTarget};
use amg_ui::scene::{RenderSub, RenderSubKind};
use amg_ui::select::EntityFilter;
use amg_ui::sketch::CREATE_SKETCH_CMD;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable as _};
use egui::accesskit::Role;
use serde::{Deserialize, Serialize};

// ---- fixtures -------------------------------------------------------------------------------

/// A cube mesh of side `size` mm with its corner at the origin.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Cube {
    size: u32,
}

impl Feature for Cube {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let s = f64::from(self.size);
        let v = (0..8)
            .map(|i| {
                Point3::new(
                    f64::from(i & 1),
                    f64::from((i >> 1) & 1),
                    f64::from((i >> 2) & 1),
                ) * s
            })
            .collect();
        let t = vec![
            [0, 2, 3],
            [0, 3, 1],
            [4, 5, 7],
            [4, 7, 6],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
        ];
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(IndexedMesh::new(v, t).unwrap())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Cube, "uitest.con05_cube", version = 1);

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
    match out.created[0] {
        amg_doc::CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

/// The app on `doc`, recomputed, looking down the Z axis at (x, y) from `height`.
fn harness(doc: Document, x: f64, y: f64, height: f64) -> AppHarness {
    amg_features::construct::link();
    amg_features::sketch::link();
    let mut h = AppHarness::builder()
        .size(egui::vec2(1600.0, 1000.0))
        .build();
    let id = h.app_mut().add_document("con05".into(), doc);
    h.app_mut().activate(id);
    h.drive_until_idle();
    look_down(&mut h, x, y, height);
    h
}

fn look_down(h: &mut AppHarness, x: f64, y: f64, height: f64) {
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(x, y, height),
        target: Point3::new(x, y, 0.0),
        up: amg_core::Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();
}

/// The origin items drawn in the last frame.
fn drawn(h: &AppHarness) -> Vec<OriginItem> {
    let layer = h.app().doc_layer::<ConstructionLayer>().unwrap();
    layer.origin().iter().map(|s| s.item).collect()
}

/// The origin items the CPU pick service can hit.
fn pickable(h: &AppHarness) -> Vec<OriginItem> {
    let mut v: Vec<_> = h.scene().origin_picks().iter().map(|o| o.item).collect();
    v.sort();
    v
}

fn click_button(h: &mut AppHarness, label: &str) {
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.drive_until_idle();
}

fn has_button(h: &mut AppHarness, label: &str) -> bool {
    h.kittest()
        .query_all_by_label(label)
        .any(|n| n.accesskit_node().role() == Role::Button)
}

fn show_item(h: &mut AppHarness, o: OriginItem, visible: bool) {
    let cmd = visibility::set_origin_item_command(h.document().design(), o, visible).unwrap();
    h.app_mut().submit(CommitBatch {
        label: "Show".into(),
        commands: vec![cmd],
    });
    h.drive_until_idle();
}

fn applied(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn feature_ids(h: &AppHarness) -> Vec<FeatureId> {
    h.document()
        .design()
        .timeline()
        .nodes()
        .map(|n| n.id)
        .collect()
}

fn new_feature(h: &AppHarness, before: &[FeatureId]) -> Option<FeatureId> {
    feature_ids(h).into_iter().find(|id| !before.contains(id))
}

fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
    h.app_mut()
        .active_tool_as::<GenericFeatureTool>()
        .expect("the generic dialog is active")
}

/// Everything the app's pick service hits under `p`, front to back (meshes, construction
/// geometry and the origin).
fn hits_at(h: &mut AppHarness, p: Point3) -> Vec<PickTarget> {
    let pos = h.world_to_screen(p);
    let view = h.camera_view();
    h.picks_mut().set_view(&view);
    let t = h
        .picks_mut()
        .request_point(pos, 5.0, EntityFilter::ALL, PickMode::AllAlongRay);
    h.poll_pick(t)
        .expect("answered")
        .iter()
        .map(|x| x.target)
        .collect()
}

const POINT_AND_AXES: [OriginItem; 4] = [
    OriginItem::Point,
    OriginItem::XAxis,
    OriginItem::YAxis,
    OriginItem::ZAxis,
];

// ---- Done-when 1: visibility ------------------------------------------------------------------

#[test]
fn a_new_design_shows_the_point_and_axes_and_the_browser_eyes_follow() {
    let mut h = harness(Document::new("origin"), 0.0, 0.0, 120.0);
    // Fusion's default: point and axes, no planes.
    assert_eq!(drawn(&h), POINT_AND_AXES);
    assert_eq!(pickable(&h), POINT_AND_AXES);
    // Each overlay carries the item's pick handle, and the GPU pick of it maps back.
    let layer = h.app().doc_layer::<ConstructionLayer>().unwrap();
    for s in layer.origin() {
        let (key, _) = h
            .scene()
            .pick_map()
            .render(&PickTarget::Origin(s.item))
            .expect("a pick key");
        assert_eq!(s.handle, Some(key.pick_id()));
        let sub = RenderSub {
            kind: RenderSubKind::Handle,
            index: 0,
        };
        assert_eq!(
            h.scene().pick_map().target(key, Some(sub)),
            Some(PickTarget::Origin(s.item))
        );
    }
    // Origin keys are not the adapter's dense keys.
    assert!(h.scene().pick_map().keys().is_empty());
    // Clicking the X axis in the view selects it.
    h.click_world(Point3::new(6.0, 0.0, 0.0));
    h.drive_until_idle();
    let selected: Vec<_> = h
        .app()
        .active_document()
        .selection
        .items()
        .iter()
        .map(|i| (i.target, i.entity.clone()))
        .collect();
    assert_eq!(
        selected,
        [(
            PickTarget::Origin(OriginItem::XAxis),
            EntityRef::Origin(OriginItem::XAxis)
        )]
    );

    // At the origin the point comes first, then the axes through it.
    let hits = hits_at(&mut h, Point3::ZERO);
    assert_eq!(
        hits.first(),
        Some(&PickTarget::Origin(OriginItem::Point)),
        "{hits:?}"
    );

    // The browser: each item has its own eye.
    click_button(&mut h, "Expand Origin");
    for label in [
        "Hide O", "Hide X", "Hide Y", "Hide Z", "Show XY", "Show XZ", "Show YZ",
    ] {
        assert!(has_button(&mut h, label), "missing `{label}`");
    }
    let depth = applied(&h);
    click_button(&mut h, "Show XY");
    assert_eq!(applied(&h), depth + 1, "one undo entry");
    assert_eq!(
        drawn(&h),
        [
            OriginItem::Point,
            OriginItem::XYPlane,
            OriginItem::XAxis,
            OriginItem::YAxis,
            OriginItem::ZAxis
        ]
    );
    click_button(&mut h, "Hide X");
    assert!(!drawn(&h).contains(&OriginItem::XAxis));
    assert!(!pickable(&h).contains(&OriginItem::XAxis));
    assert!(has_button(&mut h, "Show X") && has_button(&mut h, "Hide XY"));

    // The Origin folder eye hides all of it: not drawn, not picked.
    click_button(&mut h, "Hide Origin");
    assert!(drawn(&h).is_empty());
    assert!(pickable(&h).is_empty());
    assert!(
        hits_at(&mut h, Point3::new(0.0, 0.0, 0.0))
            .iter()
            .all(|t| !matches!(t, PickTarget::Origin(_)))
    );
    // Undo brings back what was shown before.
    h.app_mut().with_cx(|cx| cx.undo());
    h.drive_until_idle();
    assert_eq!(
        drawn(&h),
        [
            OriginItem::Point,
            OriginItem::XYPlane,
            OriginItem::YAxis,
            OriginItem::ZAxis
        ]
    );
}

#[test]
fn the_origin_is_sized_like_construction_geometry_and_stays_behind_bodies() {
    let mut doc = Document::new("sized");
    add(&mut doc, FeatureBox::new(Cube { size: 40 }));
    let mut h = harness(doc, 20.0, 20.0, 300.0);
    show_item(&mut h, OriginItem::XYPlane, true);
    let layer = h.app().doc_layer::<ConstructionLayer>().unwrap();
    let shape = |o| {
        layer
            .origin()
            .iter()
            .find(|s| s.item == o)
            .map(|s| s.shape)
            .unwrap()
    };
    // Centred at the origin, reaching past the 40 mm cube: 1.2 × 80 mm.
    let amg_features::construct::display::ConstructionDisplay::PlaneSquare { frame, half_size } =
        shape(OriginItem::XYPlane)
    else {
        panic!("a square");
    };
    assert_eq!(frame.origin, Point3::ZERO);
    assert!((half_size - 48.0).abs() < 1e-9, "{half_size}");
    let amg_features::construct::display::ConstructionDisplay::AxisSegment(seg) =
        shape(OriginItem::XAxis)
    else {
        panic!("a segment");
    };
    assert_eq!((seg.a + seg.b) * 0.5, Point3::ZERO);
    assert!(seg.b.x > 40.0);
    // A click on the cube's top face picks the cube, although the Z axis is behind it.
    let hits = hits_at(&mut h, Point3::new(0.2, 0.2, 40.0));
    assert!(matches!(hits[0], PickTarget::Body { .. }), "{hits:?}");
    // The axis is behind the body (drawn depth tested), so it is not picked through it.
    assert!(
        !hits.contains(&PickTarget::Origin(OriginItem::ZAxis)),
        "{hits:?}"
    );
    // On the cube's bottom face (z = 0, in the XY plane), the face wins over the plane.
    look_down(&mut h, 20.0, 20.0, -300.0);
    let hits = hits_at(&mut h, Point3::new(20.0, 20.0, 0.0));
    assert!(matches!(hits[0], PickTarget::Body { .. }), "{hits:?}");
    assert!(hits.contains(&PickTarget::Origin(OriginItem::XYPlane)));
}

// ---- Done-when 2: picking ---------------------------------------------------------------------

#[test]
fn clicking_an_origin_plane_starts_a_sketch_on_it() {
    // A large cube so the origin plane reaches past Create Sketch's own plane quads.
    let mut doc = Document::new("sketch");
    add(&mut doc, FeatureBox::new(Cube { size: 200 }));
    let mut h = harness(doc, 0.0, 0.0, 1500.0);
    let at = Point3::new(-200.0, -200.0, 0.0);
    let sketch_on = |h: &mut AppHarness| {
        let before = feature_ids(h);
        h.run_command(CREATE_SKETCH_CMD);
        h.drive_until_idle();
        // Move onto the point (a hover pick is made when the pointer moves).
        h.hover_at(h.world_to_screen(Point3::new(-150.0, 0.0, 0.0)));
        h.drive_until_idle();
        h.hover_at(h.world_to_screen(at));
        h.drive_until_idle();
        h.click_world(at);
        h.drive_until_idle();
        new_feature(h, &before)
    };
    // Plane hidden: nothing there to click.
    assert_eq!(sketch_on(&mut h), None);
    h.app_mut().finish_tool(amg_ui::FinishReason::Cancel);
    h.drive_until_idle();
    show_item(&mut h, OriginItem::XYPlane, true);
    assert!(hits_at(&mut h, at).contains(&PickTarget::Origin(OriginItem::XYPlane)));
    let sketch = sketch_on(&mut h).expect("a sketch");
    let (_, node) = h.document().design().timeline().node(sketch).unwrap();
    let f = node
        .feature
        .get()
        .as_any()
        .downcast_ref::<SketchFeature>()
        .unwrap()
        .clone();
    assert_eq!(f.plane, PlaneInput::OriginXY);
    assert_eq!(
        h.document().evaluated().node(sketch).unwrap().health,
        Health::Ok
    );
    assert_eq!(
        h.document()
            .evaluated()
            .sketch(SketchId(sketch))
            .unwrap()
            .plane,
        amg_core::Plane::XY
    );
}

/// Opens construction command `cmd`, clicks `at` and returns the field `key` and the stored
/// inputs after OK.
fn construct_by_click(
    h: &mut AppHarness,
    cmd: &'static str,
    key: &'static str,
    at: Point3,
) -> (FieldValue, Vec<RefInput>) {
    h.run_command(CmdId(cmd));
    h.drive_until_idle();
    assert_eq!(tool(h).active_field().map(|k| k.0), Some(key));
    h.click_world(at);
    h.drive_until_idle();
    let value = tool(h)
        .values()
        .get(key)
        .cloned()
        .expect("the field has a value");
    let before = feature_ids(h);
    click_button(h, "OK");
    assert!(h.app().active_tool().is_none(), "the dialog closed");
    let id = new_feature(h, &before).expect("a construction feature");
    assert_eq!(
        h.document().evaluated().node(id).unwrap().health,
        Health::Ok
    );
    let (_, node) = h.document().design().timeline().node(id).unwrap();
    let any = node.feature.get().as_any();
    let refs = if let Some(p) = any.downcast_ref::<ConstructPlane>() {
        p.def.refs().into_iter().cloned().collect()
    } else if let Some(a) = any.downcast_ref::<ConstructAxis>() {
        a.def.refs().into_iter().cloned().collect()
    } else {
        let p = any.downcast_ref::<ConstructPoint>().unwrap();
        p.def.refs().into_iter().cloned().collect()
    };
    (value, refs)
}

#[test]
fn origin_planes_axes_and_the_point_fill_construction_inputs() {
    let cases = [
        (
            "construct.offset_plane",
            "offset_base",
            Point3::new(6.0, 4.0, 0.0),
            OriginItem::XYPlane,
        ),
        (
            "construct.axis_through_edge",
            "axis_edge",
            Point3::new(5.0, 0.0, 0.0),
            OriginItem::XAxis,
        ),
        (
            "construct.point_at_vertex",
            "vertex",
            Point3::ZERO,
            OriginItem::Point,
        ),
    ];
    for (cmd, key, at, item) in cases {
        // A fresh design each time: the new geometry would lie over the next click.
        let mut h = harness(Document::new("inputs"), 0.0, 0.0, 120.0);
        show_item(&mut h, OriginItem::XYPlane, true);
        let (value, refs) = construct_by_click(&mut h, cmd, key, at);
        assert_eq!(
            value,
            FieldValue::Selection(vec![EntityRef::Origin(item)]),
            "{cmd}"
        );
        // Stored like the dialog's "from" chooser would store it.
        assert_eq!(refs, [RefInput::Origin(item)], "{cmd}");
    }
}

#[test]
fn measure_takes_origin_items_picked_in_the_view() {
    let mut doc = Document::new("measure");
    // Measure needs something measurable in the design.
    add(
        &mut doc,
        FeatureBox::new(ConstructPlane {
            def: amg_features::construct::PlaneDef::Offset {
                base: RefInput::Origin(OriginItem::XYPlane),
                distance: amg_doc::Expr::Inline(amg_doc::ExprSrc("2.5 mm".into())),
            },
        }),
    );
    let mut h = harness(doc, 0.0, 0.0, 80.0);
    h.run_command(MEASURE_CMD);
    h.kittest().step();
    assert_eq!(h.app().active_tool(), Some(MEASURE_CMD));
    h.drive_until_idle();
    // Off by default: the click reaches the construction plane over the axis only.
    h.kittest().step();
    let s = measure_snapshot(&h.kittest().ctx).expect("the Measure dialog");
    assert!(!s.origin);
    h.kittest()
        .get_by_role_and_label(Role::CheckBox, "Origin")
        .click();
    h.kittest().step();
    h.drive_until_idle();
    // The X axis is below the construction plane: look at it from below.
    look_down(&mut h, 0.0, 0.0, -80.0);
    h.click_world(Point3::new(5.0, 0.0, 0.0));
    h.drive_until_idle();
    h.kittest().step();
    let s = measure_snapshot(&h.kittest().ctx).expect("the Measure dialog");
    assert!(s.origin);
    assert_eq!(s.kinds, [Some(OperandKind::Construction)], "{s:?}");
    // The operand is the X axis line.
    let op = format!("{:?}", s.operands[0]);
    assert!(op.contains("Line"), "{op}");
}

// ---- Done-when 4: drawing ---------------------------------------------------------------------

#[test]
fn the_origin_is_depth_tested_and_its_planes_are_translucent() {
    for o in OriginItem::ALL {
        let s = origin_style(o);
        assert_eq!(s.line.depth, DepthMode::Test, "{o:?}");
        match s.fill {
            Some(fill) => {
                assert!(o.is_plane());
                assert!(fill[3] > 0.0 && fill[3] < 1.0, "{o:?}: {fill:?}");
                assert_eq!(fill[3], ORIGIN_PLANE_ALPHA);
            }
            None => assert!(!o.is_plane()),
        }
    }
    // X red, Y green, Z blue (the planes in their normal's colour).
    let dominant = |o| {
        let c = origin_style(o).line.color;
        (0..3).max_by(|a, b| c[*a].total_cmp(&c[*b])).unwrap()
    };
    assert_eq!(
        [OriginItem::XAxis, OriginItem::YAxis, OriginItem::ZAxis].map(dominant),
        [0, 1, 2]
    );
    assert_eq!(
        [
            OriginItem::YZPlane,
            OriginItem::XZPlane,
            OriginItem::XYPlane
        ]
        .map(dominant),
        [0, 1, 2]
    );
    // The overlays are drawn: four items in a new design, plus the plane when shown.
    let mut h = harness(Document::new("draw"), 0.0, 0.0, 120.0);
    // In the view's list, not in the tool's.
    assert!(h.app().tool_overlays().is_empty());
    let before = h.app().view_overlays().primitive_count();
    assert_eq!(before, 4);
    show_item(&mut h, OriginItem::XZPlane, true);
    assert_eq!(h.app().view_overlays().primitive_count(), 5);
    // Hidden with the Origin eye: nothing is drawn.
    let cmd = visibility::set_hidden_command(
        h.document().design(),
        &[visibility::ORIGIN_KEY.to_owned()],
        true,
    )
    .unwrap();
    h.app_mut().submit(CommitBatch {
        label: "Hide".into(),
        commands: vec![cmd],
    });
    h.drive_until_idle();
    assert!(h.app().view_overlays().is_empty());
}

// ---- GPU picking through the overlay handles --------------------------------------------------

mod gpu {
    use std::cell::RefCell;
    use std::rc::Rc;

    use amg_jobs::gpu::{Gpu, GpuConfig};
    use amg_render::{Renderer, RendererConfig, ViewId};
    use amg_ui::pick::{GpuPickService, PickService};
    use amg_ui::viewport::{NullViewport, ViewportBackend, ViewportFrame};

    use super::*;

    /// `NullViewport` plus what the app's viewport does for picking (as in the CON-04 test):
    /// the S10 view follows the camera and gets the frame's overlays.
    struct GpuViewport {
        r: Rc<RefCell<Renderer>>,
        view: ViewId,
    }

    impl ViewportBackend for GpuViewport {
        fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
            let resp = NullViewport.show(ui, frame);
            let ppp = ui.ctx().pixels_per_point();
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "a positive view size"
            )]
            let size = [
                (resp.rect.width() * ppp).round() as u32,
                (resp.rect.height() * ppp).round() as u32,
            ];
            let mut r = self.r.borrow_mut();
            r.set_view_size(self.view, size);
            if let Some(v) = r.view_mut(self.view) {
                v.camera = *frame.camera;
            }
            r.scene_mut().begin_overlays().clone_from(frame.overlays);
            resp
        }

        fn pick_service(&mut self) -> Option<Box<dyn PickService>> {
            let r = Rc::clone(&self.r);
            Some(Box::new(GpuPickService::new(
                Box::new(move |f| f(&mut r.borrow_mut())),
                self.view,
            )))
        }

        fn after_frame(&mut self) {
            let mut r = self.r.borrow_mut();
            if r.pending_picks() > 0 {
                let cap = r.capture(self.view).expect("encode");
                let _ = cap.wait().expect("frame");
            }
        }
    }

    #[test]
    fn gpu_picks_origin_planes_axes_and_the_point_by_their_handles() {
        if !amg_testkit::gpu_available() {
            eprintln!("no GPU adapter: skipped");
            return;
        }
        let mut cfg = GpuConfig::from_env();
        cfg.optional_features |= amg_render::OPTIONAL_FEATURES;
        let gpu = Gpu::new_blocking(&cfg).expect("adapter probed, device opens");
        eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
        let mut renderer = Renderer::new(Arc::clone(&gpu), &RendererConfig::default()).unwrap();
        let view = renderer.create_view([64, 64]);
        assert!(renderer.prepare_view(view), "pipeline variants");
        let r = Rc::new(RefCell::new(renderer));

        amg_features::construct::link();
        let mut doc = Document::new("gpu");
        let show =
            visibility::set_origin_item_command(doc.design(), OriginItem::XYPlane, true).unwrap();
        doc.apply(show).unwrap();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1600.0, 1000.0))
            .viewport(Box::new(GpuViewport {
                r: Rc::clone(&r),
                view,
            }))
            .build();
        let id = h.app_mut().add_document("gpu".into(), doc);
        h.app_mut().activate(id);
        // Tilted, so the Z axis is not seen end-on over the point (it is in front of it then).
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(40.0, -60.0, 110.0),
            target: Point3::ZERO,
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        h.drive_until_idle();
        assert!(r.borrow_mut().prepare_view(view));
        // The view draws the origin (its list is the background, then the tool's).
        assert_eq!(h.app().view_overlays().primitive_count(), 5);
        for (at, want) in [
            (Point3::new(6.0, 4.0, 0.0), OriginItem::XYPlane),
            (Point3::new(0.0, 7.0, 0.0), OriginItem::YAxis),
            (Point3::ZERO, OriginItem::Point),
        ] {
            h.app_mut().active_document_mut().selection.clear();
            h.drive_until_idle();
            h.click_world(at);
            h.drive_until_idle();
            let selected: Vec<PickTarget> = h
                .app()
                .active_document()
                .selection
                .items()
                .iter()
                .map(|i| i.target)
                .collect();
            assert_eq!(selected, [PickTarget::Origin(want)], "at {at:?}");
        }
        drop(h);
    }
}
