//! SCR-09: selectors (`amg_script::select`), one test per Done-when item (Done-when 5 is
//! `benches/select.rs`). Solid bodies need the `occt` feature (AMG_OCCT_DIR); the mesh face
//! group tests run everywhere.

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
    BodyGeom, BodyId, BodyNaming, ComponentId, EntityRef, EvalBody, Evaluated, FeatureId,
    GeomClass, Revision, TopoKind,
};
use amg_mesh::{FaceGroupInfo, FaceGroups, GroupOrigin, IndexedMesh, Primitive};
use amg_script::ScriptError;
use amg_script::select::{self, Filter, Handle, Order, SelectView, Selection};

// ---- mesh face groups (everywhere) -------------------------------------------------------------

const MESH: BodyId = BodyId {
    origin: FeatureId(7),
    slot: 0,
};

/// A 10 mm mesh cube at the origin with one face group per side, each fitted to its plane.
fn grouped_cube() -> Evaluated {
    let t = amg_testkit::shapes::cube(Point3::ZERO, 10.0);
    let mut m = IndexedMesh::new(t.positions, t.triangles).unwrap();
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
            component: ComponentId(1),
            geom: BodyGeom::Mesh(Arc::new(m)),
            naming: Some(Arc::new(naming)),
        }),
    );
    eval
}

#[test]
fn mesh_face_groups_are_selectable() {
    let eval = grouped_cube();
    let k = amg_doc::naming::default_kernel();
    let v = SelectView::new(&eval, k, eval.revision);
    let all = select::entities(&v, MESH, TopoKind::FaceGroup).unwrap();
    assert_eq!(all.len(), 6);
    assert!(all.iter().all(|h| h.revision == Revision(4)));

    let top = select::filter(
        &v,
        &all,
        &Filter::Normal {
            dir: Vec3::Z,
            tol_rad: 1f64.to_radians(),
        },
    )
    .unwrap();
    assert_eq!(top.len(), 1);
    let g = v.geometry(&top.0[0]).unwrap();
    assert_eq!(g.class, GeomClass::Plane);
    assert!((g.centroid - Point3::new(5.0, 5.0, 10.0)).length() < 1e-12);
    assert!((g.measure - 100.0).abs() < 1e-9);

    // Six equal areas: ties are broken by index.
    let by_area = select::order(&v, &all, Order::Largest).unwrap();
    assert_eq!(by_area, all, "ties keep index order");
    let near = select::nearest(&v, &all, Point3::new(5.0, 5.0, 30.0))
        .unwrap()
        .unwrap();
    assert_eq!(near, top.0[0]);
    let by_z = select::order(&v, &all, Order::Axis(2)).unwrap();
    assert_eq!(by_z.0.last(), Some(&top.0[0]));
    assert_eq!(
        select::filter(
            &v,
            &all,
            &Filter::At {
                p: Point3::new(5.0, 5.0, 10.0),
                tol: 1e-9
            }
        )
        .unwrap(),
        top
    );

    // A group reference resolves back to the group.
    let EntityRef::Topo(r) = select::to_entity_ref(&v, &top.0[0]).unwrap() else {
        panic!("a topo ref");
    };
    assert_eq!(r.kind, TopoKind::FaceGroup);
    let res = eval.resolve(&r).unwrap();
    assert_eq!(res.index, top.0[0].index);
    assert_eq!(res.quality, amg_doc::MatchQuality::Exact);

    // Meshes have no faces, edges or vertices; groups have no children.
    for kind in [TopoKind::Face, TopoKind::Edge, TopoKind::Vertex] {
        assert!(matches!(
            select::entities(&v, MESH, kind),
            Err(ScriptError::Field { .. })
        ));
        assert!(matches!(
            select::children(&v, &top, kind),
            Err(ScriptError::Field { .. })
        ));
    }
}

#[test]
fn handles_of_another_revision_are_stale() {
    let eval = grouped_cube();
    let k = amg_doc::naming::default_kernel();
    let v = SelectView::new(&eval, k, eval.revision);
    let all = select::entities(&v, MESH, TopoKind::FaceGroup).unwrap();
    let mut later = (**grouped_cube().body(MESH).unwrap()).clone();
    later.component = ComponentId(1);
    let mut eval2 = Evaluated::new(Revision(5));
    eval2.set_body(MESH, Arc::new(later));
    let v2 = SelectView::new(&eval2, k, eval2.revision);
    let stale = |r: Result<Selection, ScriptError>| {
        assert!(
            matches!(
                r,
                Err(ScriptError::StaleEntity {
                    held: Revision(4),
                    now: Revision(5)
                })
            ),
            "{r:?}"
        );
    };
    stale(select::filter(&v2, &all, &Filter::Class(GeomClass::Plane)));
    stale(select::order(&v2, &all, Order::Smallest));
    stale(select::children(&v2, &all, TopoKind::FaceGroup));
    assert!(matches!(
        select::to_entity_ref(&v2, &all.0[0]),
        Err(ScriptError::StaleEntity { .. })
    ));
    assert!(matches!(
        select::nearest(&v2, &all, Point3::ZERO),
        Err(ScriptError::StaleEntity { .. })
    ));
    let h = all.0[0];
    assert!(matches!(
        select::filter(
            &v,
            &all,
            &Filter::Adjacent(Handle {
                revision: Revision(9),
                ..h
            })
        ),
        Err(ScriptError::StaleEntity { .. })
    ));
}

#[test]
fn bad_filter_arguments_are_field_errors() {
    let eval = grouped_cube();
    let v = SelectView::new(&eval, amg_doc::naming::default_kernel(), eval.revision);
    let all = select::entities(&v, MESH, TopoKind::FaceGroup).unwrap();
    for f in [
        Filter::Normal {
            dir: Vec3::ZERO,
            tol_rad: 0.1,
        },
        Filter::Parallel {
            dir: Vec3::X,
            tol_rad: -1.0,
        },
        Filter::Radius {
            r: 1.0,
            tol: f64::NAN,
        },
    ] {
        assert!(matches!(
            select::filter(&v, &all, &f),
            Err(ScriptError::Field { .. })
        ));
    }
    assert!(matches!(
        select::order(&v, &all, Order::Axis(3)),
        Err(ScriptError::Field { .. })
    ));
    assert!(matches!(
        select::entities(
            &v,
            BodyId {
                origin: FeatureId(99),
                slot: 0
            },
            TopoKind::FaceGroup
        ),
        Err(ScriptError::NotFound { .. })
    ));
}

// ---- solids (occt) -----------------------------------------------------------------------------

#[cfg(feature = "occt")]
mod solids {
    use super::*;

    use amg_core::Point2;
    use amg_doc::naming::ProfileFp;
    use amg_doc::stub::ProfileKey;
    use amg_doc::testing::brep::TestProbe;
    use amg_doc::{
        Command, CreatedId, FeatureBox, Health, MatchQuality, ResolveError, SetPolicy, SketchId,
        TopoRef,
    };
    use amg_features::sketch::{PlaneInput, SketchFeature};
    use amg_features::solid::{BodyOp, Extrude, Fillet, OpTarget};
    use amg_jobs::{CancelToken, JobSystem, JobSystemConfig};
    use amg_script::host::ScriptDoc;

    fn jobs() -> Arc<JobSystem> {
        Arc::new(JobSystem::new(JobSystemConfig::default()).unwrap())
    }

    fn kernel() -> &'static amg_brep::OcctKernel {
        amg_doc::naming::default_kernel()
    }

    /// Applies one command and returns the feature it created.
    fn add(doc: &mut ScriptDoc, f: FeatureBox, at: Option<usize>) -> FeatureId {
        let root = doc.document().design().root();
        let out = doc
            .apply(
                "add",
                vec![Command::AddFeature {
                    at,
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

    /// An evaluated state with the document revision (`History::revision`) it belongs to.
    struct Ev {
        e: Arc<Evaluated>,
        rev: Revision,
    }

    impl std::ops::Deref for Ev {
        type Target = Evaluated;
        fn deref(&self) -> &Evaluated {
            &self.e
        }
    }

    /// The evaluated state, without checking feature health.
    fn eval_any(doc: &mut ScriptDoc) -> Ev {
        let e = doc.evaluated(&CancelToken::new()).unwrap();
        Ev {
            e,
            rev: doc.document().history().revision(),
        }
    }

    /// The evaluated state; every feature computed.
    fn eval(doc: &mut ScriptDoc) -> Ev {
        let e = eval_any(doc);
        for (id, n) in e.nodes() {
            assert!(
                !matches!(n.health, Health::Error(_)),
                "feature {id:?} failed: {:?}",
                n.health
            );
        }
        e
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
        let e = eval(doc);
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

    fn body0(f: FeatureId) -> BodyId {
        BodyId { origin: f, slot: 0 }
    }

    fn topo(r: EntityRef) -> TopoRef {
        match r {
            EntityRef::Topo(t) => t,
            other => panic!("not a topo ref: {other:?}"),
        }
    }

    fn view(e: &Ev) -> SelectView<'_> {
        SelectView::new(&e.e, kernel(), e.rev)
    }

    /// A view of a hand-built evaluated state (its own revision).
    fn pview(e: &Evaluated) -> SelectView<'_> {
        SelectView::new(e, kernel(), e.revision)
    }

    fn up() -> Filter {
        Filter::Normal {
            dir: Vec3::Z,
            tol_rad: 1f64.to_radians(),
        }
    }

    /// Done-when 1 part: a 40 × 30 × 10 box with a Ø5 through-hole at (20, 15) and its four
    /// top outer edges filleted with r = 2, the fillet's edges picked by selectors.
    struct HoleBox {
        doc: ScriptDoc,
        extrude: FeatureId,
        fillet: FeatureId,
    }

    fn hole_box() -> HoleBox {
        let mut doc = ScriptDoc::new("hole-box", jobs());
        let s = add(
            &mut doc,
            FeatureBox::new(sketch([0.0, 0.0, 40.0, 30.0], &[([20.0, 15.0], 2.5)])),
            None,
        );
        let p = profile_at(&mut doc, s, [2.0, 2.0]);
        let ext = add(&mut doc, extrude(p, 10.0), None);
        let e = eval(&mut doc);
        let v = view(&e);
        let b = body0(ext);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let top = select::filter(&v, &faces, &up()).unwrap();
        let top = select::order(&v, &top, Order::Largest).unwrap();
        let rim = select::children(&v, &Selection(vec![top.0[0]]), TopoKind::Edge).unwrap();
        let outer = select::filter(&v, &rim, &Filter::Class(GeomClass::Line)).unwrap();
        assert_eq!(outer.len(), 4, "4 straight edges around the top");
        let edges: Vec<TopoRef> = outer
            .iter()
            .map(|h| topo(select::to_entity_ref(&v, h).unwrap()))
            .collect();
        let fil = add(
            &mut doc,
            FeatureBox::new(Fillet::constant(edges, "2 mm")),
            None,
        );
        HoleBox {
            doc,
            extrude: ext,
            fillet: fil,
        }
    }

    #[test]
    fn dw1_selectors_on_a_box_with_a_hole_and_filleted_top_edges() {
        let mut hb = hole_box();
        let e = eval(&mut hb.doc);
        let v = view(&e);
        let b = body0(hb.extrude);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let edges = select::entities(&v, b, TopoKind::Edge).unwrap();

        // faces().normal("+z").largest() is the top face.
        let up_faces = select::filter(&v, &faces, &up()).unwrap();
        let top = select::order(&v, &up_faces, Order::Largest).unwrap().0[0];
        let g = v.geometry(&top).unwrap();
        assert_eq!(g.class, GeomClass::Plane);
        assert!((g.centroid.z - 10.0).abs() < 1e-9);
        assert!((g.axis.unwrap() - Vec3::Z).length() < 1e-12);
        let want = 36.0 * 26.0 - std::f64::consts::PI * 2.5 * 2.5;
        assert!(
            (g.measure - want).abs() < 1e-6 * want,
            "top area {}",
            g.measure
        );
        // Brute force: the top face is the planar +z face of maximal area.
        let mut best = None;
        for h in &faces {
            let fp = v.geometry(h).unwrap();
            if fp.class == GeomClass::Plane
                && fp.axis.is_some_and(|a| a.angle_between(Vec3::Z) < 1e-9)
                && best.is_none_or(|(m, _)| fp.measure > m)
            {
                best = Some((fp.measure, *h));
            }
        }
        assert_eq!(best.unwrap().1, top);

        // faces().kind("cylinder").radius(2.5) is exactly the hole.
        let cyl = select::filter(&v, &faces, &Filter::Class(GeomClass::Cylinder)).unwrap();
        assert_eq!(cyl.len(), 5, "4 fillets + the hole");
        let hole = select::filter(&v, &cyl, &Filter::Radius { r: 2.5, tol: 1e-6 }).unwrap();
        assert_eq!(hole.len(), 1);
        let hg = v.geometry(&hole.0[0]).unwrap();
        assert!((hg.centroid - Point3::new(20.0, 15.0, 5.0)).length() < 1e-6);
        assert!((hg.measure - 2.0 * std::f64::consts::PI * 2.5 * 10.0).abs() < 1e-6);

        // edges().created_by(fillet) counts the fillet's faces.
        let fillet_faces = select::filter(
            &v,
            &faces,
            &Filter::CreatedBy {
                feature: hb.fillet,
                role: None,
            },
        )
        .unwrap();
        let blends = select::filter(&v, &cyl, &Filter::Radius { r: 2.0, tol: 1e-6 }).unwrap();
        assert_eq!(fillet_faces, blends, "the fillet made the four r = 2 faces");
        let fillet_edges = select::filter(
            &v,
            &edges,
            &Filter::CreatedBy {
                feature: hb.fillet,
                role: None,
            },
        )
        .unwrap();
        assert_eq!(fillet_edges.len(), fillet_faces.len());
        // Each is the mitre between two blends.
        for h in &fillet_edges {
            let around = select::children(&v, &Selection(vec![*h]), TopoKind::Face).unwrap();
            assert!(around.iter().all(|f| fillet_faces.0.contains(f)));
        }
        // By role: the blends have one, the extrude's faces another.
        let role = |r: &str| {
            select::filter(
                &v,
                &faces,
                &Filter::CreatedBy {
                    feature: hb.fillet,
                    role: Some(r.to_owned()),
                },
            )
            .unwrap()
            .len()
        };
        assert_eq!(role("Blend"), 4);
        assert_eq!(role("Lateral"), 0);

        // nearest(p) against brute force on 1 000 random points (faces and edges).
        let mut rng = 0x9e37_79b9_7f4a_7c15_u64;
        let mut next = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 11) as f64 / (1u64 << 53) as f64
        };
        let shape = match &e.body(b).unwrap().geom {
            BodyGeom::Solid(s) => s.brep().unwrap().clone(),
            _ => unreachable!(),
        };
        let brute = |sel: &Selection, p: Point3| -> Handle {
            use amg_brep::BrepKernel;
            *sel.iter()
                .min_by_key(|h| {
                    let kind = match h.kind {
                        TopoKind::Edge => amg_brep::SubKind::Edge,
                        _ => amg_brep::SubKind::Face,
                    };
                    let sub = shape
                        .sub_shape(amg_brep::SubShape {
                            kind,
                            index: h.index,
                        })
                        .unwrap();
                    let d = kernel().closest_point(&sub, p).unwrap().distance;
                    ((d / 1e-6).round() as i64, h.index)
                })
                .unwrap()
        };
        let mut checked = 0;
        for i in 0..1000 {
            let p = Point3::new(
                -10.0 + 60.0 * next(),
                -10.0 + 50.0 * next(),
                -10.0 + 30.0 * next(),
            );
            let sel = if i % 2 == 0 { &faces } else { &edges };
            let got = select::nearest(&v, sel, p).unwrap().unwrap();
            assert_eq!(got, brute(sel, p), "point {p:?}");
            if i % 50 == 0 {
                let sorted = select::order(&v, sel, Order::Nearest(p)).unwrap();
                assert_eq!(sorted.0[0], got);
                let d: Vec<f64> = sorted.iter().map(|h| v.distance(h, p).unwrap()).collect();
                assert!(d.windows(2).all(|w| w[0] <= w[1] + 1e-6));
            }
            checked += 1;
        }
        assert_eq!(checked, 1000);

        // Topology walks: the hole wall is adjacent to the top and bottom faces only.
        let around_hole = select::filter(&v, &faces, &Filter::Adjacent(hole.0[0])).unwrap();
        assert_eq!(around_hole.len(), 2);
        assert!(around_hole.0.contains(&top));
        let hole_edges = select::children(&v, &hole, TopoKind::Edge).unwrap();
        assert!(
            select::filter(&v, &hole_edges, &Filter::Class(GeomClass::Circle))
                .unwrap()
                .len()
                >= 2
        );
        let verts = select::children(&v, &hole_edges, TopoKind::Vertex).unwrap();
        assert!(!verts.is_empty());
        // Vertical edges are parallel to z and perpendicular to x and y.
        let vertical = select::filter(
            &v,
            &edges,
            &Filter::Parallel {
                dir: Vec3::Z,
                tol_rad: select::ANGLE_TOL,
            },
        )
        .unwrap();
        assert!(
            vertical
                .iter()
                .all(|h| v.geometry(h).unwrap().class == GeomClass::Line)
        );
        let flat = select::filter(
            &v,
            &vertical,
            &Filter::Perpendicular {
                dir: Vec3::X,
                tol_rad: select::ANGLE_TOL,
            },
        )
        .unwrap();
        assert_eq!(flat, vertical);
        let on_corner = select::filter(
            &v,
            &faces,
            &Filter::At {
                p: Point3::new(20.0, 15.0 - 2.5, 5.0),
                tol: 1e-6,
            },
        )
        .unwrap();
        assert_eq!(on_corner, hole);
    }

    /// TNP base B1 on S04 features: a 100 × 60 sketch rectangle extruded by `h`.
    fn b1(doc: &mut ScriptDoc, h: f64) -> (FeatureId, FeatureId, EntityRef) {
        let s = add(
            doc,
            FeatureBox::new(sketch([0.0, 0.0, 100.0, 60.0], &[])),
            None,
        );
        let p = profile_at(doc, s, [50.0, 30.0]);
        let ext = add(doc, extrude(p.clone(), h), None);
        (s, ext, p)
    }

    fn edge_near(doc: &mut ScriptDoc, body: BodyId, p: Point3) -> TopoRef {
        let e = eval(doc);
        let v = view(&e);
        let edges = select::entities(&v, body, TopoKind::Edge).unwrap();
        let h = select::nearest(&v, &edges, p).unwrap().unwrap();
        assert_eq!(v.geometry(&h).unwrap().class, GeomClass::Line);
        topo(select::to_entity_ref(&v, &h).unwrap())
    }

    fn records(doc: &mut ScriptDoc, f: FeatureId) -> Arc<[amg_doc::ResolutionRecord]> {
        let e = doc.evaluated(&CancelToken::new()).unwrap();
        Arc::clone(&e.node(f).unwrap().resolutions)
    }

    /// Done-when 2, TNP-27 (the SOL-05 corpus edit with an `Ok` expectation): the corner patch
    /// of a three-edge fillet, picked with `faces().kind("sphere")` into a probe, still
    /// resolves Exact to the moved patch after the box height edit; the fillet's three edges,
    /// picked with `edges().nearest(p)`, resolve Exact too.
    #[test]
    fn dw2_tnp27_selector_refs_survive_the_height_edit_exactly() {
        let mut doc = ScriptDoc::new("tnp27", jobs());
        let (_, ext, prof) = b1(&mut doc, 40.0);
        let b = body0(ext);
        let edges = [
            Point3::new(50.0, 0.0, 40.0),
            Point3::new(100.0, 30.0, 40.0),
            Point3::new(100.0, 0.0, 20.0),
        ]
        .map(|p| edge_near(&mut doc, b, p));
        let fil = add(
            &mut doc,
            FeatureBox::new(Fillet::constant(edges.to_vec(), "5 mm")),
            None,
        );
        let e = eval(&mut doc);
        let v = view(&e);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let sphere = select::filter(&v, &faces, &Filter::Class(GeomClass::Sphere)).unwrap();
        assert_eq!(sphere.len(), 1, "one corner patch");
        let corner = topo(select::to_entity_ref(&v, &sphere.0[0]).unwrap());
        let probe = add(
            &mut doc,
            FeatureBox::new(TestProbe {
                body: b,
                refs: vec![corner],
                policy: SetPolicy::AllOrError,
            }),
            None,
        );
        let _ = eval(&mut doc);

        // The corpus edit: box height 40 -> 50.
        doc.apply(
            "edit",
            vec![Command::EditFeature {
                id: ext,
                feature: extrude(prof, 50.0),
            }],
        )
        .unwrap();
        let e = eval(&mut doc);
        let v = view(&e);
        let rec = records(&mut doc, probe);
        let got = rec[0].result.as_ref().unwrap()[0];
        assert_eq!(got.quality, MatchQuality::Exact);
        assert_eq!(got.warning, None);
        // The same entity: the sphere patch of the new revision, at the moved corner.
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let sphere = select::filter(&v, &faces, &Filter::Class(GeomClass::Sphere)).unwrap();
        assert_eq!(sphere.len(), 1);
        assert_eq!(got.index, sphere.0[0].index);
        let g = v.geometry(&sphere.0[0]).unwrap();
        assert!((g.centroid - Point3::new(97.5, 2.5, 47.5)).length() < 1e-4);
        assert!((g.measure - 39.26991).abs() < 1e-4);
        for r in records(&mut doc, fil).iter() {
            let x = r.result.as_ref().unwrap();
            assert!(
                x.iter()
                    .all(|x| x.quality == MatchQuality::Exact && x.warning.is_none())
            );
        }
    }

    /// Done-when 2, TNP-11 (the other SOL-05 corpus edit): a 3 mm fillet inserted before the
    /// 5 mm one on the same edge. The edge itself is gone, so the selector-made ref meets the
    /// corpus expectation (`NotFound`, removed by the new fillet: never a silent wrong pick);
    /// refs made by selectors to entities the edit keeps (the top face, the front face and
    /// the vertical edge at the far corner) resolve Exact to the same entities.
    #[test]
    fn dw2_tnp11_selector_refs_survive_the_inserted_fillet() {
        let mut doc = ScriptDoc::new("tnp11", jobs());
        let (_, ext, _) = b1(&mut doc, 40.0);
        let b = body0(ext);
        let picked = edge_near(&mut doc, b, Point3::new(50.0, 0.0, 40.0));
        let fil = add(
            &mut doc,
            FeatureBox::new(Fillet::constant(vec![picked.clone()], "5 mm")),
            None,
        );
        let e = eval(&mut doc);
        let v = view(&e);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let top = select::order(
            &v,
            &select::filter(&v, &faces, &up()).unwrap(),
            Order::Largest,
        )
        .unwrap()
        .0[0];
        let front = select::nearest(&v, &faces, Point3::new(50.0, -1.0, 10.0))
            .unwrap()
            .unwrap();
        let edges = select::entities(&v, b, TopoKind::Edge).unwrap();
        let far = select::nearest(&v, &edges, Point3::new(0.0, 60.0, 20.0))
            .unwrap()
            .unwrap();
        let refs: Vec<TopoRef> = [top, front, far]
            .iter()
            .map(|h| topo(select::to_entity_ref(&v, h).unwrap()))
            .collect();
        let probe = add(
            &mut doc,
            FeatureBox::new(TestProbe {
                body: b,
                refs,
                policy: SetPolicy::AllOrError,
            }),
            None,
        );
        let _ = eval(&mut doc);

        // The corpus edit: a 3 mm fillet on the same edge, before the 5 mm one.
        let at = doc.document().design().timeline().node(fil).unwrap().0;
        let fil0 = add(
            &mut doc,
            FeatureBox::new(Fillet::constant(vec![picked], "3 mm")),
            Some(at),
        );
        let e = eval_any(&mut doc);
        let v = view(&e);
        let rec = records(&mut doc, fil);
        assert!(
            matches!(
                rec[0].result,
                // The corpus expects NotFound; `removed_by` names the inserted fillet when
                // its naming records the tombstone, and is `None` otherwise.
                Err(ResolveError::NotFound {
                    kind: TopoKind::Edge,
                    removed_by,
                }) if removed_by.is_none_or(|f| f == fil0)
            ),
            "{:?}",
            rec[0].result
        );
        let rec = records(&mut doc, probe);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let edges = select::entities(&v, b, TopoKind::Edge).unwrap();
        let now = [
            select::order(
                &v,
                &select::filter(&v, &faces, &up()).unwrap(),
                Order::Largest,
            )
            .unwrap()
            .0[0],
            select::nearest(&v, &faces, Point3::new(50.0, -1.0, 10.0))
                .unwrap()
                .unwrap(),
            select::nearest(&v, &edges, Point3::new(0.0, 60.0, 20.0))
                .unwrap()
                .unwrap(),
        ];
        assert_eq!(rec.len(), 3);
        for (r, h) in rec.iter().zip(now) {
            let x = r.result.as_ref().unwrap()[0];
            assert_eq!(x.quality, MatchQuality::Exact, "{r:?}");
            assert_eq!(x.warning, None);
            assert_eq!((x.body, x.kind, x.index), (h.body, h.kind, h.index));
        }
    }

    /// Done-when 3: a handle used after an edit raises `StaleEntity` (the document's revision
    /// moved), in every selector and in `to_entity_ref`; a new selection works.
    #[test]
    fn dw3_a_handle_used_after_an_edit_is_stale() {
        let mut doc = ScriptDoc::new("stale", jobs());
        let (_, ext, prof) = b1(&mut doc, 40.0);
        let b = body0(ext);
        let e = eval(&mut doc);
        let v = view(&e);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let held = e.rev;
        doc.apply(
            "edit",
            vec![Command::EditFeature {
                id: ext,
                feature: extrude(prof, 45.0),
            }],
        )
        .unwrap();
        let e2 = eval(&mut doc);
        assert_ne!(e2.rev, held);
        let v2 = view(&e2);
        let is_stale = |r: &ScriptError| matches!(r, ScriptError::StaleEntity { held: h, now } if *h == held && *now == e2.rev);
        assert!(is_stale(&select::filter(&v2, &faces, &up()).unwrap_err()));
        assert!(is_stale(
            &select::order(&v2, &faces, Order::Largest).unwrap_err()
        ));
        assert!(is_stale(
            &select::nearest(&v2, &faces, Point3::ZERO).unwrap_err()
        ));
        assert!(is_stale(
            &select::children(&v2, &faces, TopoKind::Edge).unwrap_err()
        ));
        assert!(is_stale(
            &select::to_entity_ref(&v2, &faces.0[0]).unwrap_err()
        ));
        assert!(is_stale(&v2.geometry(&faces.0[0]).unwrap_err()));
        let hint =
            amg_core::Diagnostic::hint(&select::to_entity_ref(&v2, &faces.0[0]).unwrap_err());
        assert!(hint.is_some());
        // Undo is an edit too.
        assert!(doc.undo());
        let e3 = eval(&mut doc);
        let v3 = view(&e3);
        let again = select::entities(&v3, b, TopoKind::Face).unwrap();
        assert!(select::filter(&v3, &again, &up()).is_ok());
        assert!(matches!(
            select::filter(&v3, &faces, &up()),
            Err(ScriptError::StaleEntity { .. })
        ));
    }

    /// The selectors whose results the determinism test compares.
    #[test]
    fn measure_wraps_inspect_measure_for_handles() {
        let mut doc = ScriptDoc::new("measure", jobs());
        let (_, ext, prof) = b1(&mut doc, 40.0);
        let b = body0(ext);
        let e = eval(&mut doc);
        let v = view(&e);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let pick = |dir: Vec3| {
            let f = Filter::Normal { dir, tol_rad: 1e-6 };
            select::filter(&v, &faces, &f).unwrap().0[0]
        };
        let (top, bottom) = (pick(Vec3::Z), pick(-Vec3::Z));
        let cancel = CancelToken::new();
        let r = amg_script::ops::measure(&mut doc, &top, Some(&bottom), &cancel).unwrap();
        let area = v.geometry(&top).unwrap().measure;
        assert!((r.first.area.unwrap().get() - area).abs() <= 1e-9 * area);
        let pair = r.pair.unwrap();
        assert!((pair.min_distance.distance.to_mm() - 40.0).abs() < 1e-6);
        assert!((pair.center_distance.to_mm() - 40.0).abs() < 1e-6);
        let one = amg_script::ops::measure(&mut doc, &top, None, &cancel).unwrap();
        assert!(one.second.is_none() && one.pair.is_none());
        doc.apply(
            "edit",
            vec![Command::EditFeature {
                id: ext,
                feature: extrude(prof, 45.0),
            }],
        )
        .unwrap();
        assert!(matches!(
            amg_script::ops::measure(&mut doc, &top, None, &cancel),
            Err(ScriptError::StaleEntity { .. })
        ));
    }

    fn run_all(v: &SelectView<'_>, b: BodyId) -> Vec<Selection> {
        let faces = select::entities(v, b, TopoKind::Face).unwrap();
        let edges = select::entities(v, b, TopoKind::Edge).unwrap();
        let verts = select::entities(v, b, TopoKind::Vertex).unwrap();
        let mut out = vec![
            select::order(v, &faces, Order::Largest).unwrap(),
            select::order(v, &faces, Order::Smallest).unwrap(),
            select::order(v, &faces, Order::Size).unwrap(),
            select::order(v, &edges, Order::Largest).unwrap(),
            select::order(v, &verts, Order::Largest).unwrap(),
            select::order(v, &faces, Order::Axis(2)).unwrap(),
            select::order(v, &edges, Order::Axis(0)).unwrap(),
            select::order(v, &verts, Order::Axis(1)).unwrap(),
            select::filter(v, &faces, &Filter::Class(GeomClass::Cylinder)).unwrap(),
            select::children(v, &faces, TopoKind::Edge).unwrap(),
        ];
        for p in [
            Point3::new(20.0, 20.0, 5.0),
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(-5.0, 20.0, 5.0),
        ] {
            out.push(select::order(v, &faces, Order::Nearest(p)).unwrap());
            out.push(Selection(
                select::nearest(v, &faces, p).unwrap().into_iter().collect(),
            ));
        }
        out
    }

    /// Done-when 4: ties are broken by index, and every selector gives the same result over
    /// two documents built separately and on 1 vs 16 threads. The parts are full of ties: a
    /// cube (six equal faces, twelve equal edges) and a 10 × 10 perforated plate (50 holes of
    /// each radius); the plate's 106 faces also take the whole-body (`sub_geom_all`) path.
    #[test]
    fn dw4_ties_break_by_index_deterministically_on_1_and_16_threads() {
        let cube = |doc: &mut ScriptDoc| {
            let s = add(
                doc,
                FeatureBox::new(sketch([0.0, 0.0, 20.0, 20.0], &[])),
                None,
            );
            let p = profile_at(doc, s, [10.0, 10.0]);
            body0(add(doc, extrude(p, 20.0), None))
        };
        let pool = |n| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .unwrap()
        };
        let mut results = Vec::new();
        for (run, threads) in [(0, 1), (0, 16), (1, 16), (1, 1)] {
            let _ = run;
            let mut doc = ScriptDoc::new("ties", jobs());
            let b = cube(&mut doc);
            let e = eval(&mut doc);
            let rows = pool(threads).install(|| run_all(&view(&e), b));
            // Re-key the handles by index only: two documents have different revisions.
            let rows: Vec<Vec<u32>> = rows
                .iter()
                .map(|s| s.iter().map(|h| h.index).collect())
                .collect();
            results.push(rows);
        }
        assert!(results.windows(2).all(|w| w[0] == w[1]));
        let rows = &results[0];
        // A cube: all six faces tie on area and keep index order; the twelve edges too.
        assert_eq!(rows[0], (0..6).collect::<Vec<_>>());
        assert_eq!(rows[1], (0..6).collect::<Vec<_>>());
        assert_eq!(rows[3], (0..12).collect::<Vec<_>>());
        assert_eq!(rows[4], (0..8).collect::<Vec<_>>());

        // The plate, as one evaluated body built twice (2 runs).
        let k = kernel();
        let mut plate_rows = Vec::new();
        for (run, threads) in [(0, 1), (0, 16), (1, 16), (1, 1)] {
            let _ = run;
            let shape = pool(threads).install(|| plate::plate(k, 10));
            let e = plate::evaluated(&shape);
            let rows = pool(threads).install(|| run_all(&pview(&e), plate::BODY));
            plate_rows.push(rows);
        }
        assert!(plate_rows.windows(2).all(|w| w[0] == w[1]));
        let v_shape = plate::plate(k, 10);
        let e = plate::evaluated(&v_shape);
        let v = pview(&e);
        let largest = &plate_rows[0][0];
        // Within equal areas, ascending index.
        let areas: Vec<i64> = largest
            .iter()
            .map(|h| (v.geometry(h).unwrap().measure / 1e-6).round() as i64)
            .collect();
        for (w, a) in largest.0.windows(2).zip(areas.windows(2)) {
            assert!(a[0] > a[1] || (a[0] == a[1] && w[0].index < w[1].index));
        }
        let cyl = &plate_rows[0][8];
        assert_eq!(cyl.len(), 100);
        let small = select::filter(
            &v,
            cyl,
            &Filter::Radius {
                r: plate::R_SMALL,
                tol: 1e-6,
            },
        )
        .unwrap();
        assert_eq!(small.len(), 50);

        // `nearest` on the plate takes the bulk box path (106 faces, 300+ edges): it agrees
        // with brute force (minimum distance, ties by index), on a fresh cache each time.
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for kind in [TopoKind::Face, TopoKind::Edge] {
            let v = pview(&e);
            let all = select::entities(&v, plate::BODY, kind).unwrap();
            assert!(all.len() > 32);
            for _ in 0..100 {
                let p = Point3::new(rnd() * 50.0 - 5.0, rnd() * 50.0 - 5.0, rnd() * 16.0 - 3.0);
                let got = select::nearest(&v, &all, p).unwrap().unwrap();
                let brute = all
                    .iter()
                    .map(|h| ((v.distance(h, p).unwrap() / 1e-6).round() as i64, h.index))
                    .min()
                    .unwrap();
                assert_eq!(got.index, brute.1, "{kind:?} at {p:?}");
            }
        }
    }

    #[path = "../common/plate.rs"]
    mod plate;

    /// `feature.resolutions` and Accept match (`ops::accept_matches`, naming note §7): a probe
    /// whose reference lost its name resolves by fingerprint only (a warning); accepting
    /// re-anchors it in one undoable edit, after which it resolves Exact with no warning.
    #[test]
    fn accept_matches_reanchors_warned_references() {
        let mut doc = ScriptDoc::new("accept", jobs());
        let (_, ext, _) = b1(&mut doc, 40.0);
        let b = body0(ext);
        let e = eval(&mut doc);
        let v = view(&e);
        let faces = select::entities(&v, b, TopoKind::Face).unwrap();
        let top = select::order(
            &v,
            &select::filter(&v, &faces, &up()).unwrap(),
            Order::Largest,
        )
        .unwrap()
        .0[0];
        let good = topo(select::to_entity_ref(&v, &top).unwrap());
        let mut lost = good.clone();
        lost.name = amg_doc::TopoName::new(vec![amg_doc::NameSeg::Gen {
            feature: FeatureId(999),
            role: amg_doc::Role::new("Gone", 0),
            from: None,
        }]);
        lost.key = 1;
        let probe = add(
            &mut doc,
            FeatureBox::new(TestProbe {
                body: b,
                refs: vec![lost],
                policy: SetPolicy::AllOrError,
            }),
            None,
        );
        let cancel = CancelToken::new();
        let rec = amg_script::ops::resolutions(&mut doc, probe, &cancel).unwrap();
        let x = rec[0].result.as_ref().unwrap()[0];
        assert_eq!(x.quality, MatchQuality::FingerprintOnly);
        assert!(x.warning.is_some());
        assert_eq!(x.index, top.index);
        let undo_before = doc.document().history().stack().applied();

        assert_eq!(
            amg_script::ops::accept_matches(&mut doc, probe, &cancel).unwrap(),
            1
        );
        assert_eq!(doc.document().history().stack().applied(), undo_before + 1);
        let rec = amg_script::ops::resolutions(&mut doc, probe, &cancel).unwrap();
        let x = rec[0].result.as_ref().unwrap()[0];
        assert_eq!((x.quality, x.warning), (MatchQuality::Exact, None));
        assert_eq!(x.index, top.index);
        let EntityRef::Topo(now) = &rec[0].r else {
            panic!("topo")
        };
        assert_eq!(now.key, 1, "Accept match keeps the key");
        assert_eq!(now.name, good.name);
        // Nothing left to accept; undo restores the warned reference.
        assert_eq!(
            amg_script::ops::accept_matches(&mut doc, probe, &cancel).unwrap(),
            0
        );
        assert!(doc.undo());
        let rec = amg_script::ops::resolutions(&mut doc, probe, &cancel).unwrap();
        assert!(rec[0].result.as_ref().unwrap()[0].warning.is_some());
        assert!(matches!(
            amg_script::ops::resolutions(&mut doc, FeatureId(12345), &cancel),
            Err(ScriptError::NotFound { .. })
        ));
    }
}
