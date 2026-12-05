//! SCR-17: `ops::section_stats` (S05 `section_mesh` on a plane from a planar handle or a point
//! and a normal), one test per Done-when item plus a box with a hole. Solid bodies need the
//! `occt` feature (AMG_OCCT_DIR); the mesh face group test runs everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_doc::{
    BodyGeom, BodyId, BodyNaming, ComponentId, EvalBody, Evaluated, FeatureId, Revision, TopoKind,
};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{FaceGroupInfo, FaceGroups, GroupOrigin, IndexedMesh, Primitive};
use amg_script::ScriptError;
use amg_script::ops::{SectionPlane, section_stats_in};
use amg_script::select::{self, Filter, SelectView};

/// `|a - b| <= rel * |b|`.
fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs()
}

fn up() -> Filter {
    Filter::Normal {
        dir: Vec3::Z,
        tol_rad: 1f64.to_radians(),
    }
}

// ---- mesh face groups (everywhere) -------------------------------------------------------------

const MESH: BodyId = BodyId {
    origin: FeatureId(7),
    slot: 0,
};

/// A 40 × 30 × 10 mesh box at the origin in the root component, one plane-fitted face group per
/// side.
fn grouped_box() -> Evaluated {
    let t = amg_testkit::shapes::cube(Point3::ZERO, 1.0);
    let positions = t
        .positions
        .iter()
        .map(|p| *p * Vec3::new(40.0, 30.0, 10.0))
        .collect();
    let mut m = IndexedMesh::new(positions, t.triangles).unwrap();
    let mut groups = FaceGroups::new(m.tris.len());
    let mut by_normal: Vec<(Vec3, amg_mesh::FaceGroupId)> = Vec::new();
    for f in 0..m.tris.len() {
        let fid = amg_mesh::FaceId(f as u32);
        let n = m.face_normal(fid).normalize();
        let g = match by_normal.iter().find(|(m, _)| m.dot(n) > 0.999) {
            Some((_, g)) => *g,
            None => {
                let [a, ..] = m.triangle(fid);
                let mut info = FaceGroupInfo::new(GroupOrigin::Segmentation);
                info.primitive = Some(Primitive::Plane {
                    origin: a,
                    normal: n,
                });
                let g = groups.alloc(info);
                by_normal.push((n, g));
                g
            }
        };
        groups.set(fid, g);
    }
    m.groups = groups;
    let naming = BodyNaming::for_mesh(MESH.origin, &m.groups, None);
    let mut eval = Evaluated::new(Revision(4));
    eval.set_body(
        MESH,
        Arc::new(EvalBody {
            // The default placements' root component: identity placement.
            component: ComponentId(0),
            geom: BodyGeom::Mesh(Arc::new(m)),
            naming: Some(Arc::new(naming)),
        }),
    );
    eval
}

#[test]
fn mesh_box_cut_by_a_face_group_plane() {
    let eval = grouped_box();
    let v = SelectView::new(&eval, amg_doc::naming::default_kernel(), eval.revision);
    let ctx = JobCtx::with_token(CancelToken::new());
    let all = select::entities(&v, MESH, TopoKind::FaceGroup).unwrap();
    let top = select::filter(&v, &all, &up()).unwrap().0[0];
    let r = section_stats_in(
        &v,
        MESH,
        &SectionPlane::Face {
            face: top,
            offset: -5.0,
        },
        &ctx,
    )
    .unwrap();
    assert!(close(r.area_mm2, 1200.0, 1e-6), "{r:?}");
    assert!(close(r.perimeter_mm, 140.0, 1e-6), "{r:?}");
    assert_eq!((r.loops, r.open_loops), (1, 0));
    assert!((Point3::from_array(r.origin) - Point3::new(20.0, 15.0, 5.0)).length() < 1e-9);
    assert_eq!(r.normal, [0.0, 0.0, 1.0]);

    // A handle of another revision is stale, before anything is computed.
    let old = select::Handle {
        revision: Revision(3),
        ..top
    };
    assert!(matches!(
        section_stats_in(
            &v,
            MESH,
            &SectionPlane::Face {
                face: old,
                offset: -5.0
            },
            &ctx
        ),
        Err(ScriptError::StaleEntity { .. })
    ));
}

// ---- solids (OCCT) -----------------------------------------------------------------------------

#[cfg(feature = "occt")]
mod solids {
    use super::*;

    use amg_core::Point2;
    use amg_doc::naming::ProfileFp;
    use amg_doc::stub::ProfileKey;
    use amg_doc::{Command, CreatedId, EntityRef, FeatureBox, GeomClass, Health, SketchId};
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{BodyOp, Extrude, OpTarget};
    use amg_jobs::JobSystem;
    use amg_jobs::JobSystemConfig;
    use amg_script::host::ScriptDoc;
    use amg_script::ops::section_stats;
    use amg_script::select::{Handle, Order, Selection};

    fn jobs() -> Arc<JobSystem> {
        Arc::new(JobSystem::new(JobSystemConfig::default()).unwrap())
    }

    /// Applies one command and returns the feature it created.
    fn add(doc: &mut ScriptDoc, f: FeatureBox) -> FeatureId {
        let root = doc.document().design().root();
        let out = doc
            .apply(
                "add",
                vec![Command::AddFeature {
                    at: None,
                    feature: f,
                    context: root,
                    name: None,
                }],
            )
            .unwrap();
        out[0]
            .created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap()
    }

    /// The evaluated state (every feature computed) and its document revision.
    fn eval(doc: &mut ScriptDoc) -> (Arc<Evaluated>, Revision) {
        let e = doc.evaluated(&CancelToken::new()).unwrap();
        for (id, n) in e.nodes() {
            assert!(
                !matches!(n.health, Health::Error(_)),
                "feature {id:?} failed: {:?}",
                n.health
            );
        }
        (e, doc.document().history().revision())
    }

    /// A sketch on XY: the rectangle `[x0, y0]`–`[x1, y1]` and optional circles `(c, r)`.
    fn sketch(rect: [f64; 4], circles: &[([f64; 2], f64)]) -> SketchFeature {
        let mut f = SketchFeature::new(PlaneInput::OriginXY);
        f.edit_sketch(|s| {
            let [x0, y0, x1, y1] = rect;
            let pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                .map(|(x, y)| s.add_point(Point2::new(x, y)));
            let mut ids = Vec::new();
            for p in pts {
                ids.push(p?);
            }
            for i in 0..4 {
                s.add_line_between(ids[i], ids[(i + 1) % 4])?;
            }
            for (c, r) in circles {
                s.add_circle(Point2::new(c[0], c[1]), *r)?;
            }
            Ok(())
        })
        .unwrap();
        f
    }

    fn profile_at(doc: &mut ScriptDoc, sketch: FeatureId, at: [f64; 2]) -> EntityRef {
        let (e, _) = eval(doc);
        let g = e.sketch(SketchId(sketch)).expect("the sketch is evaluated");
        let id = g.profiles.at_point(Point2::new(at[0], at[1])).unwrap();
        let p = g.profiles.get(id).unwrap();
        EntityRef::Profile {
            sketch: SketchId(sketch),
            profile: ProfileKey(id.0),
            fingerprint: Some(ProfileFp(p.fingerprint.clone())),
        }
    }

    fn extrude(profile: EntityRef, h: f64) -> FeatureBox {
        FeatureBox::new(Extrude::distance(
            vec![profile],
            &format!("{h} mm"),
            OpTarget {
                op: BodyOp::NewBody,
                participants: Vec::new(),
            },
        ))
    }

    /// A 40 × 30 × 10 box from the origin (extruded from XY), optionally with a Ø5 through-hole
    /// at (20, 15): the document, the extrude and its profile.
    fn make_box(hole: bool) -> (ScriptDoc, FeatureId, EntityRef) {
        let mut doc = ScriptDoc::new("section", jobs());
        let circles: &[([f64; 2], f64)] = if hole { &[([20.0, 15.0], 2.5)] } else { &[] };
        let s = add(
            &mut doc,
            FeatureBox::new(sketch([0.0, 0.0, 40.0, 30.0], circles)),
        );
        let p = profile_at(&mut doc, s, [2.0, 2.0]);
        let ext = add(&mut doc, extrude(p.clone(), 10.0));
        (doc, ext, p)
    }

    fn body0(f: FeatureId) -> BodyId {
        BodyId { origin: f, slot: 0 }
    }

    fn top_face(v: &SelectView<'_>, b: BodyId) -> Handle {
        let faces = select::entities(v, b, TopoKind::Face).unwrap();
        let top = select::filter(v, &faces, &up()).unwrap();
        select::order(v, &top, Order::Largest).unwrap().0[0]
    }

    /// Done-when 1: the box cut by its mid plane parallel to the top face (the top face handle
    /// moved 5 mm down, and the same plane as a point and a normal, either sense): area
    /// 1 200 mm², perimeter 140 mm, 1 loop, within 1e-6 relative.
    #[test]
    fn dw1_box_cut_by_its_mid_plane() {
        let (mut doc, ext, _) = make_box(false);
        let b = body0(ext);
        let (e, rev) = eval(&mut doc);
        let v = SelectView::new(&e, amg_doc::naming::default_kernel(), rev);
        let top = top_face(&v, b);
        let cancel = CancelToken::new();
        let planes = [
            SectionPlane::Face {
                face: top,
                offset: -5.0,
            },
            SectionPlane::Point {
                origin: Point3::new(0.0, 0.0, 5.0),
                normal: Vec3::Z,
            },
            SectionPlane::Point {
                origin: Point3::new(100.0, -7.0, 5.0),
                normal: Vec3::new(0.0, 0.0, -2.0),
            },
        ];
        for plane in &planes {
            let r = section_stats(&mut doc, b, plane, &cancel).unwrap();
            assert!(close(r.area_mm2, 1200.0, 1e-6), "{plane:?}: {r:?}");
            assert!(close(r.perimeter_mm, 140.0, 1e-6), "{plane:?}: {r:?}");
            assert_eq!((r.loops, r.open_loops), (1, 0), "{plane:?}");
            assert_eq!(r.body, b);
        }
        let r = section_stats(&mut doc, b, &planes[0], &cancel).unwrap();
        assert!((Point3::from_array(r.origin) - Point3::new(20.0, 15.0, 5.0)).length() < 1e-9);
        assert!((Vec3::from_array(r.normal) - Vec3::Z).length() < 1e-12);
        // A plane outside the box has an empty section.
        let r = section_stats(
            &mut doc,
            b,
            &SectionPlane::Face {
                face: top,
                offset: 1.0,
            },
            &cancel,
        )
        .unwrap();
        assert_eq!((r.area_mm2, r.perimeter_mm, r.loops), (0.0, 0.0, 0));
        // Side planes through the middle: 40 × 10 and 30 × 10.
        let r = section_stats(
            &mut doc,
            b,
            &SectionPlane::Point {
                origin: Point3::new(20.0, 15.0, 5.0),
                normal: Vec3::Y,
            },
            &cancel,
        )
        .unwrap();
        assert!(close(r.area_mm2, 400.0, 1e-6) && close(r.perimeter_mm, 100.0, 1e-6));
        assert_eq!(r.loops, 1);
    }

    /// A Ø5 through-hole: two loops; area and perimeter of the tessellation within its
    /// deflection (≤ 0.01 mm on the Ø5 circle: area within ~0.16 mm², length within ~0.02 mm).
    #[test]
    fn box_with_a_hole_has_two_loops() {
        let (mut doc, ext, _) = make_box(true);
        let b = body0(ext);
        let (e, rev) = eval(&mut doc);
        let v = SelectView::new(&e, amg_doc::naming::default_kernel(), rev);
        let top = top_face(&v, b);
        let ctx = JobCtx::with_token(CancelToken::new());
        let plane = SectionPlane::Face {
            face: top,
            offset: -5.0,
        };
        let r = section_stats_in(&v, b, &plane, &ctx).unwrap();
        let hole = std::f64::consts::PI * 2.5 * 2.5;
        assert_eq!((r.loops, r.open_loops), (2, 0), "{r:?}");
        assert!((r.area_mm2 - (1200.0 - hole)).abs() < 0.2, "{r:?}");
        assert!(
            r.area_mm2 > 1200.0 - hole,
            "an inscribed polygon removes less"
        );
        let circ = 2.0 * std::f64::consts::PI * 2.5;
        assert!((r.perimeter_mm - (140.0 + circ)).abs() < 0.05, "{r:?}");
        assert!(r.perimeter_mm < 140.0 + circ);
        // The view's cache keeps the tessellation: a second plane does not tessellate again.
        let again = v
            .cache()
            .tessellation(b, || panic!("tessellated twice"))
            .unwrap();
        assert!(again.mesh().tris.len() > 12);
        let low = SectionPlane::Face {
            face: top,
            offset: -9.0,
        };
        let r2 = section_stats_in(&v, b, &low, &ctx).unwrap();
        assert_eq!(r2.loops, 2);
        assert!((r2.area_mm2 - r.area_mm2).abs() < 1e-6);
        // Through the hole's axis, across the box: two 17.5 × 10 rectangles (their inner
        // sides are where the plane meets the hole's polygon, within the deflection).
        let r3 = section_stats_in(
            &v,
            b,
            &SectionPlane::Point {
                origin: Point3::new(20.0, 15.0, 5.0),
                normal: Vec3::Y,
            },
            &ctx,
        )
        .unwrap();
        assert_eq!(r3.loops, 2, "{r3:?}");
        assert!((r3.area_mm2 - 350.0).abs() < 0.25, "{r3:?}");
    }

    /// Done-when 2: a handle of a face that is not planar (the hole's cylinder), of an edge
    /// or of a vertex is a `Field` error on `plane`.
    #[test]
    fn dw2_a_non_planar_handle_is_a_field_error() {
        let (mut doc, ext, _) = make_box(true);
        let b = body0(ext);
        let (e, rev) = eval(&mut doc);
        let v = SelectView::new(&e, amg_doc::naming::default_kernel(), rev);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let cyl = select::filter(&v, &faces, &Filter::Class(GeomClass::Cylinder)).unwrap();
        assert_eq!(cyl.len(), 1);
        let edges = select::children(&v, &Selection(vec![cyl.0[0]]), TopoKind::Edge).unwrap();
        let vertex = select::entities(&v, b, TopoKind::Vertex).unwrap().0[0];
        let cancel = CancelToken::new();
        for (h, what) in [
            (cyl.0[0], "not planar (cylinder)"),
            (edges.0[0], "edge is not a plane"),
            (vertex, "vertex is not a plane"),
        ] {
            let plane = SectionPlane::Face {
                face: h,
                offset: 0.0,
            };
            match section_stats(&mut doc, b, &plane, &cancel) {
                Err(ScriptError::Field { field, msg }) => {
                    assert_eq!(field, "plane");
                    assert!(msg.contains(what), "{msg}");
                }
                other => panic!("{h:?}: expected a Field error, got {other:?}"),
            }
        }
        // A zero normal too.
        assert!(matches!(
            section_stats(
                &mut doc,
                b,
                &SectionPlane::Point {
                    origin: Point3::ZERO,
                    normal: Vec3::ZERO
                },
                &cancel
            ),
            Err(ScriptError::Field { .. })
        ));
    }

    /// Done-when 3: a face handle used after an edit (and after an undo) raises
    /// `StaleEntity`; a new selection works and sees the edit.
    #[test]
    fn dw3_a_stale_handle_raises_stale_entity() {
        let (mut doc, ext, prof) = make_box(false);
        let b = body0(ext);
        let (e, rev) = eval(&mut doc);
        let top = top_face(
            &SelectView::new(&e, amg_doc::naming::default_kernel(), rev),
            b,
        );
        let cancel = CancelToken::new();
        let plane = SectionPlane::Face {
            face: top,
            offset: -5.0,
        };
        assert!(section_stats(&mut doc, b, &plane, &cancel).is_ok());
        doc.apply(
            "edit",
            vec![Command::EditFeature {
                id: ext,
                feature: extrude(prof, 20.0),
            }],
        )
        .unwrap();
        match section_stats(&mut doc, b, &plane, &cancel) {
            Err(ScriptError::StaleEntity { held, now }) => {
                assert_eq!(held, rev);
                assert_ne!(now, rev);
            }
            other => panic!("expected StaleEntity, got {other:?}"),
        }
        let (e2, rev2) = eval(&mut doc);
        let top2 = top_face(
            &SelectView::new(&e2, amg_doc::naming::default_kernel(), rev2),
            b,
        );
        let r = section_stats(
            &mut doc,
            b,
            &SectionPlane::Face {
                face: top2,
                offset: -15.0,
            },
            &cancel,
        )
        .unwrap();
        assert!(close(r.area_mm2, 1200.0, 1e-6));
        assert!((r.origin[2] - 5.0).abs() < 1e-9);
        assert!(doc.undo());
        assert!(matches!(
            section_stats(
                &mut doc,
                b,
                &SectionPlane::Face {
                    face: top2,
                    offset: -5.0
                },
                &cancel
            ),
            Err(ScriptError::StaleEntity { .. })
        ));
    }
}
