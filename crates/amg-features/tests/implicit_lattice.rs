//! IMP-15: the Volumetric Lattice feature `implicit.lattice` in a real `Document`: registration
//! and JSON round trips, undo/redo, parametric edits and save/load on a corpus mesh and on a
//! corpus STEP part (BREP-08), the skin / open-face and solid-region Done-whens measured by
//! sampling, the minimum-feature warning, the R3 budget (`AMG_STRICT_TIMING=1`) and the goldens
//! `tests/golden/implicit/lattice_feature_*.toml`.
//!
//! Corpus files that are un-fetched git-LFS pointers are skipped unless
//! `AMG_REQUIRE_TESTDATA=1`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

use std::collections::HashMap;
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_doc::naming::{BodyNaming, default_kernel, topo_ref_at};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document, Expr,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx, SaveOptions,
    TopoKind, TopoRef, load, save,
};
use amg_features::implicit::{
    BodyFieldParam, FieldParam, ImplicitPrimitiveFeature, ImplicitToMeshFeature, LatticeCellParam,
    LatticeFeature, OutputMode, PlacementParams, PrimitiveParams, RampParams, ThicknessParam,
    lattice_rotation, sub_mesh,
};
use amg_implicit::{
    GraphBuilder, LatticeNode, MeshSdf, Node, Scalar, SdfGraph, StrutCell, TpmsKind, TpmsMode,
    UnitCell,
};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, read_mesh};

use amg_mesh::{BvhOpts, FaceGroupId, IndexedMesh, MeshSpatial, SegmentOpts, segment_face_groups};
use amg_testkit::{TriSoup, assert_golden, metrics, shapes};
use serde::{Deserialize, Serialize};

// ----------------------------------------------------------------------------- fixtures

/// Test-only mesh body source with face-group naming (stands in for a mesh import).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Src {
    mesh: IndexedMesh,
}

impl Feature for Src {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let naming = BodyNaming::for_mesh(ctx.feature_id(), &self.mesh.groups, None);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.mesh.clone())),
                    naming: Some(naming),
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Src, "test.imp15_source", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1")
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

struct Fx {
    doc: Document,
}

impl Fx {
    fn new() -> Fx {
        amg_features::implicit::link();
        Fx {
            doc: Document::new("imp15"),
        }
    }

    fn add(&mut self, f: impl Feature + 'static) -> FeatureId {
        let root = self.doc.design().root();
        let out = self
            .doc
            .apply(Command::AddFeature {
                at: None,
                feature: FeatureBox::new(f),
                context: root,
                name: None,
            })
            .unwrap();
        match out.created[0] {
            CreatedId::Feature(id) => id,
            ref other => panic!("{other:?}"),
        }
    }

    fn recompute(&mut self) {
        self.doc.recompute_blocking(jobs()).unwrap();
    }

    fn geom(&self, b: BodyId) -> &BodyGeom {
        &self.doc.evaluated().body(b).unwrap().geom
    }

    fn graph(&self, b: BodyId) -> Arc<SdfGraph> {
        match self.geom(b) {
            BodyGeom::Implicit(g) => Arc::clone(g),
            other => panic!("not implicit: {other:?}"),
        }
    }

    fn mesh(&self, b: BodyId) -> Arc<IndexedMesh> {
        match self.geom(b) {
            BodyGeom::Mesh(m) => Arc::clone(m),
            other => panic!("not a mesh: {other:?}"),
        }
    }

    fn health(&self, f: FeatureId) -> Health {
        self.doc.evaluated().node(f).unwrap().health.clone()
    }

    fn computed(&self) -> Vec<FeatureId> {
        self.doc.last_run().unwrap().computed.clone()
    }

    /// The first model parameter of the stored feature `f` (a lattice's cell size).
    fn first_param(&self, f: FeatureId) -> amg_doc::ParamId {
        let node = self.doc.design().timeline().node(f).unwrap().1;
        node.feature
            .get()
            .exprs()
            .into_iter()
            .find_map(|e| match e {
                Expr::Param(p) => Some(*p),
                Expr::Inline(_) => None,
            })
            .expect("a parameter")
    }

    fn set_param(&mut self, p: amg_doc::ParamId, src: &str) {
        self.doc
            .apply(Command::SetParamExpr {
                id: p,
                expr: src.to_owned(),
            })
            .unwrap();
    }

    fn face_ref(&self, body: BodyId, kind: TopoKind, index: u32) -> TopoRef {
        topo_ref_at(&**self.doc.evaluated(), default_kernel(), body, kind, index)
            .expect("the face is named")
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn watertight(m: &IndexedMesh) -> bool {
    let mm = metrics(soup(m));
    m.face_count() > 0 && mm.boundary_edges == 0 && mm.non_manifold_edges == 0
}

/// Health of an `implicit.to_mesh` of a lattice: Ok, or IMP-08's note that dual contouring at
/// this cell left self-intersecting triangle pairs (walls a few cells thick; the mesh is still
/// watertight, which the tests check).
fn assert_mesh_ok(h: &Health) {
    match h {
        Health::Ok => {}
        Health::Warning(w)
            if w.iter()
                .all(|d| d.message.contains("intersecting triangle")) =>
        {
            eprintln!("to_mesh: {}", w[0].message);
        }
        other => panic!("{other:?}"),
    }
}
fn icosphere(center: Point3, radius: f64, sub: u32) -> IndexedMesh {
    let s = shapes::icosphere(center, radius, sub);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

/// A box mesh `min..max` with one face group per side (z−, z+, y−, y+, x−, x+).
fn grouped_box(min: Point3, max: Point3) -> (IndexedMesh, [FaceGroupId; 6]) {
    let corner = |i: u32| {
        Point3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let tris = quads
        .iter()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
        .collect();
    let mut mesh = IndexedMesh::new((0..8).map(corner).collect(), tris).unwrap();
    let ids = std::array::from_fn(|side| {
        let g = mesh
            .groups
            .alloc(amg_mesh::FaceGroupInfo::new(amg_mesh::GroupOrigin::User));
        let first = u32::try_from(side).unwrap() * 2;
        mesh.groups.set(amg_mesh::FaceId(first), g);
        mesh.groups.set(amg_mesh::FaceId(first + 1), g);
        g
    });
    (mesh, ids)
}

/// Midpoint subdivision (each triangle into four), shared edge midpoints: same surface, four
/// times the triangles, still watertight.
fn subdivide(m: &IndexedMesh) -> IndexedMesh {
    let mut p = m.positions.clone();
    let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
    let mut at = |a: u32, b: u32, p: &mut Vec<Point3>| {
        let k = (a.min(b), a.max(b));
        *mid.entry(k).or_insert_with(|| {
            let q = p[a as usize].lerp(p[b as usize], 0.5);
            p.push(q);
            u32::try_from(p.len() - 1).unwrap()
        })
    };
    let mut t = Vec::with_capacity(m.tris.len() * 4);
    for &[a, b, c] in &m.tris {
        let ab = at(a, b, &mut p);
        let bc = at(b, c, &mut p);
        let ca = at(c, a, &mut p);
        t.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
    }
    IndexedMesh::new(p, t).unwrap()
}

/// `m` scaled about its box centre so that its largest extent is `size` mm, centred on the
/// origin.
fn scaled_to(m: &IndexedMesh, size: f64) -> IndexedMesh {
    let b = m.aabb();
    let s = b.size();
    let k = size / s.x.max(s.y).max(s.z);
    let c = b.center();
    let p = m
        .positions
        .iter()
        .map(|q| Point3::from((*q - c) * k))
        .collect();
    IndexedMesh::new(p, m.tris.clone()).unwrap()
}

/// A corpus mesh by manifest id; `None` (with a note) when it is not available.
fn corpus_mesh(id: &str) -> Option<IndexedMesh> {
    let manifest = Manifest::load().expect("corpus.toml");
    let e = manifest
        .meshes
        .iter()
        .find(|e| e.id == id)
        .unwrap_or_else(|| panic!("{id} is not in the corpus manifest"));
    match e.locate(&corpus_root()) {
        FileStatus::Ready(p) => Some(read_mesh(&p).expect("read")),
        FileStatus::LfsPointer(p) => {
            assert!(
                !require_testdata(),
                "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                p.display()
            );
            eprintln!("SKIP: {} is an un-fetched git-LFS pointer", p.display());
            None
        }
        other => {
            assert!(!require_testdata(), "{id}: {other:?}");
            eprintln!("SKIP: {id} is not available ({other:?})");
            None
        }
    }
}

/// Area and area-weighted normal per face group.
fn group_stats(m: &IndexedMesh) -> HashMap<FaceGroupId, (f64, Vec3, Aabb3)> {
    let per = m.groups.per_face();
    let mut out: HashMap<FaceGroupId, (f64, Vec3, Aabb3)> = HashMap::new();
    for (t, &[a, b, c]) in m.tris.iter().enumerate() {
        let (pa, pb, pc) = (
            m.positions[a as usize],
            m.positions[b as usize],
            m.positions[c as usize],
        );
        let n = (pb - pa).cross(pc - pa);
        let e = out.entry(per[t]).or_insert((0.0, Vec3::ZERO, Aabb3::EMPTY));
        e.0 += 0.5 * n.length();
        e.1 += 0.5 * n;
        e.2 = e.2.union(&Aabb3::from_points([pa, pb, pc]));
    }
    out
}

fn spatial(m: &IndexedMesh) -> Arc<MeshSpatial> {
    let s = MeshSpatial::build(
        Arc::new(m.clone()),
        &BvhOpts::default(),
        &JobCtx::detached(),
    )
    .unwrap();
    s.prepare_winding(&JobCtx::detached()).unwrap();
    Arc::new(s)
}

/// Deterministic uniform points in `b` (splitmix64).
fn points(b: &Aabb3, n: usize, seed: u64) -> Vec<Point3> {
    let mut s = seed;
    let mut next = move || {
        s = s.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    };
    let size = b.size();
    (0..n)
        .map(|_| b.min + Vec3::new(next() * size.x, next() * size.y, next() * size.z))
        .collect()
}

/// What a lattice test asks of the skin and the solid regions.
struct Expect<'a> {
    label: &'a str,
    /// The body mesh as the lattice sees it (groups as picked).
    mesh: &'a IndexedMesh,
    open: &'a [FaceGroupId],
    region: &'a [FaceGroupId],
    skin: f64,
    distance: f64,
    cell: f64,
    /// The bare lattice (same cell, thickness and frame as the feature).
    lattice: &'a SdfGraph,
}

/// The sampled Done-when checks on the lattice result `g`:
///
/// - **open faces**: within one cell of an open face, where that face is nearer than every
///   closed face and no region applies, there is no skin: inside ⇔ inside the bare lattice
///   (∩ the body);
/// - **skin**: within 0.8 × the skin of a closed face (nearer than every open face), solid;
/// - **solid regions**: inside the body within `distance` of a region face, solid.
fn check_skin_and_regions(g: &SdfGraph, x: &Expect<'_>) {
    let all_groups: Vec<FaceGroupId> = {
        let mut v = x.mesh.groups.per_face().to_vec();
        v.sort_unstable();
        v.dedup();
        v
    };
    let closed: Vec<FaceGroupId> = all_groups
        .iter()
        .copied()
        .filter(|g| !x.open.contains(g))
        .collect();
    let far = 4.0 * x.cell;
    let body = MeshSdf::new(spatial(x.mesh), far);
    let open = (!x.open.is_empty())
        .then(|| MeshSdf::new(spatial(&sub_mesh(x.mesh, x.open).unwrap()), far));
    let closed = MeshSdf::new(spatial(&sub_mesh(x.mesh, &closed).unwrap()), far);
    let region = (!x.region.is_empty())
        .then(|| MeshSdf::new(spatial(&sub_mesh(x.mesh, x.region).unwrap()), far));
    let pts = points(&x.mesh.aabb(), 400_000, 15);
    let mut gv = vec![0.0; pts.len()];
    g.eval_batch(&pts, &mut gv);
    let mut lv = vec![0.0; pts.len()];
    x.lattice.eval_batch(&pts, &mut lv);
    let (mut n_open, mut open_empty, mut n_skin, mut n_region) = (0usize, 0usize, 0usize, 0usize);
    for (i, &p) in pts.iter().enumerate() {
        let s = body.signed(p);
        if s >= -0.02 {
            continue;
        }
        let depth = -s;
        let d_c = closed.unsigned(p);
        let d_o = open.as_ref().map_or(f64::INFINITY, |o| o.unsigned(p));
        let d_r = region.as_ref().map_or(f64::INFINITY, |r| r.unsigned(p));
        if d_r < x.distance - 0.05 {
            n_region += 1;
            assert!(
                gv[i] <= 1e-9,
                "{}: {p:?} is {d_r} mm from a solid-region face but not solid ({})",
                x.label,
                gv[i]
            );
            continue;
        }
        if d_r < x.distance + 0.1 {
            continue;
        }
        if depth < 0.8 * x.skin && d_c + 0.05 < d_o {
            n_skin += 1;
            assert!(
                gv[i] < 0.0,
                "{}: {p:?} is in the skin ({depth} mm deep) but not solid ({})",
                x.label,
                gv[i]
            );
        } else if d_o < x.cell && d_o + 0.05 < d_c {
            let expected = lv[i].max(s);
            if expected.abs() < 0.02 {
                continue;
            }
            n_open += 1;
            open_empty += usize::from(gv[i] > 0.0);
            assert_eq!(
                gv[i] < 0.0,
                expected < 0.0,
                "{}: {p:?} is {d_o} mm from an open face ({depth} mm deep): skin found \
                 (field {}, bare lattice {})",
                x.label,
                gv[i],
                lv[i]
            );
        }
    }
    eprintln!(
        "{}: {n_open} samples within one cell of the open faces ({open_empty} empty: no skin), \
         {n_skin} in the skin (all solid), {n_region} in solid regions (all solid)",
        x.label
    );
    if !x.open.is_empty() {
        assert!(
            n_open >= 50 && open_empty >= 10,
            "{}: too few open-face samples",
            x.label
        );
    }
    assert!(n_skin >= 50, "{}: too few skin samples", x.label);
    if !x.region.is_empty() {
        assert!(n_region >= 50, "{}: too few region samples", x.label);
    }
}

/// The bare lattice of a feature (cell, uniform thickness, frame at the body box centre).
fn bare_lattice(cell: &LatticeCellParam, size: f64, t: f64, rot: [f64; 3], b: &Aabb3) -> SdfGraph {
    let node = match cell {
        LatticeCellParam::Tpms { kind, mode } => {
            LatticeNode::tpms(*kind, *mode, 1.0, Scalar::Const(t))
        }
        LatticeCellParam::Strut(c) => {
            LatticeNode::strut(Arc::new(UnitCell::builtin(*c)), 1.0, Scalar::Const(t))
        }
        other => panic!("{other:?}"),
    }
    .with_cell(Vec3::splat(size))
    .with_frame(Transform::from_rotation_translation(
        lattice_rotation(rot),
        b.center(),
    ));
    let mut gb = GraphBuilder::new();
    let lat = gb.add(Node::Lattice(node)).unwrap();
    // A lattice alone is unbounded: clip it to a box far larger than the part.
    let clip = gb
        .add(Node::Prim(amg_implicit::Primitive::Box {
            half: Vec3::splat(10_000.0),
            corner_r: 0.0,
        }))
        .unwrap();
    let root = gb
        .add(Node::Bool {
            op: amg_mesh::BoolOp::Intersection,
            a: lat,
            b: clip,
            blend: 0.0,
        })
        .unwrap();
    gb.finish(root).unwrap()
}

/// Undo/redo, a parametric cell-size edit and a save/load round trip of the lattice `lat` on
/// body `b`; `dependent` is meshed from it, `independent` is not.
fn check_undo_parametric_serialise(
    fx: &mut Fx,
    lat: FeatureId,
    b: BodyId,
    dependent: FeatureId,
    independent: FeatureId,
    new_cell: &str,
    label: &str,
) {
    let h0 = fx.graph(b).hash();
    let mesh0 = fx.mesh(body(dependent));
    // The cell size is the lattice's first parameter: only the lattice and what depends on it
    // recompute (not the source, not the independent feature).
    let p = fx.first_param(lat);
    fx.set_param(p, new_cell);
    let t0 = Instant::now();
    fx.recompute();
    let dt = t0.elapsed();
    let mut computed = fx.computed();
    computed.sort_unstable();
    let mut expected = vec![lat, dependent];
    expected.sort_unstable();
    assert_eq!(computed, expected, "{label}: cell-size edit");
    assert!(!computed.contains(&independent));
    assert_eq!(fx.health(lat), Health::Ok, "{label}");
    let h1 = fx.graph(b).hash();
    assert_ne!(h0, h1, "{label}: the edit changed the lattice");
    eprintln!("{label}: cell-size edit recomputed {computed:?} in {dt:?}");
    // Undo / redo: exact graph hashes and the same mesh.
    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.graph(b).hash(), h0, "{label}: undo");
    assert_eq!(*fx.mesh(body(dependent)), *mesh0, "{label}: undo mesh");
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.graph(b).hash(), h1, "{label}: redo");
    // Save / load: the feature round-trips and recomputes to the same graph.
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("imp15");
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join(format!("{label}.amg"));
    save(&file, &fx.doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut reopened = Fx {
        doc: load(&file).unwrap().into_document(),
    };
    reopened.recompute();
    assert_eq!(reopened.health(lat), Health::Ok, "{label}: reopened");
    assert_eq!(reopened.graph(b).hash(), h1, "{label}: reopened graph");
    let a = fx
        .doc
        .design()
        .timeline()
        .node(lat)
        .unwrap()
        .1
        .feature
        .get();
    let r = reopened
        .doc
        .design()
        .timeline()
        .node(lat)
        .unwrap()
        .1
        .feature
        .get();
    assert_eq!(
        a.as_any().downcast_ref::<LatticeFeature>(),
        r.as_any().downcast_ref::<LatticeFeature>(),
        "{label}: the stored feature round-trips"
    );
}

// ----------------------------------------------------------------------------- registration

#[test]
fn lattice_feature_is_registered_and_round_trips_through_json() {
    amg_features::implicit::link();
    let reg = amg_doc::try_registry().unwrap();
    assert_eq!(reg.get("implicit.lattice").unwrap().version, 1);
    assert!(amg_features::dialog::registration("implicit.lattice").is_some());
    // Face refs from a real document.
    let mut fx = Fx::new();
    let (m, g) = grouped_box(Point3::splat(-10.0), Point3::splat(10.0));
    let src = fx.add(Src { mesh: m });
    fx.recompute();
    let top = fx.face_ref(body(src), TopoKind::FaceGroup, g[1].0);
    let side = fx.face_ref(body(src), TopoKind::FaceGroup, g[4].0);
    let b = body(src);
    let features = vec![
        LatticeFeature::new(
            b,
            LatticeCellParam::Tpms {
                kind: TpmsKind::Gyroid,
                mode: TpmsMode::Sheet,
            },
            "6 mm",
            "0.8 mm",
        ),
        LatticeFeature::new(b, LatticeCellParam::Strut(StrutCell::Octet), "5 mm", "1 mm")
            .with_cell_size(["5 mm", "6 mm", "7 mm"])
            .rotated(["10 deg", "20 deg", "30 deg"])
            .with_skin("1 mm", vec![top.clone()])
            .with_solid_region(vec![side.clone()], "2 mm")
            .with_thickness(ThicknessParam::graded(
                FieldParam::DistanceToFaces(vec![side]),
                RampParams::linear(["0 mm", "10 mm"], ["1.5 mm", "0.8 mm"]),
            )),
        LatticeFeature {
            body_field: BodyFieldParam::Sampled(Expr::Inline("0.3 mm".into())),
            output: OutputMode::NewBody,
            ..LatticeFeature::new(
                b,
                LatticeCellParam::Custom(UnitCell::builtin(StrutCell::Bcc)),
                "4 mm",
                "0.6 mm",
            )
        },
        LatticeFeature {
            body: None,
            ..LatticeFeature::new(
                b,
                LatticeCellParam::Tpms {
                    kind: TpmsKind::Lidinoid,
                    mode: TpmsMode::NetworkInverse,
                },
                "6 mm",
                "0 mm",
            )
        },
    ];
    for f in features {
        let f = FeatureBox::new(f);
        assert_eq!(f.kind(), "implicit.lattice");
        let s = serde_json::to_string(&f).unwrap();
        let back: FeatureBox = serde_json::from_str(&s).unwrap();
        assert!(!back.is_unknown(), "{s}");
        assert_eq!(back, f);
        assert_eq!(serde_json::to_string(&back).unwrap(), s, "byte-identical");
    }
}

// ----------------------------------------------------------------------------- corpus mesh

/// Done-when on a corpus mesh (Thingi10K "Companion Dodecahedron", 13 894 triangles, 60 mm):
/// gyroid sheet lattice with a skin, the largest face group open and the second-largest kept
/// solid; undoable, parametric (cell-size edit recomputes the lattice and the mesh only), save /
/// load round trip, sampled open-face / skin / region checks, watertight mesh.
#[test]
fn lattice_on_a_corpus_mesh() {
    let Some(raw) = corpus_mesh("thingi10k-125947") else {
        return;
    };
    let mut m = scaled_to(&raw, 60.0);
    let n = segment_face_groups(&mut m, &SegmentOpts::default(), &JobCtx::detached()).unwrap();
    let mut stats: Vec<(FaceGroupId, (f64, Vec3, Aabb3))> = group_stats(&m).into_iter().collect();
    stats.sort_by(|a, b| b.1.0.total_cmp(&a.1.0).then(a.0.cmp(&b.0)));
    assert!(stats.len() >= 3, "{n} groups");
    let (open_g, region_g) = (stats[0].0, stats[1].0);
    eprintln!(
        "corpus mesh: {} triangles, {} groups; open group {:?} ({:.0} mm²), region group {:?} \
         ({:.0} mm²)",
        m.face_count(),
        stats.len(),
        open_g,
        stats[0].1.0,
        region_g,
        stats[1].1.0
    );
    let mut fx = Fx::new();
    let src = fx.add(Src { mesh: m.clone() });
    fx.recompute();
    let b = body(src);
    let open = fx.face_ref(b, TopoKind::FaceGroup, open_g.0);
    let region = fx.face_ref(b, TopoKind::FaceGroup, region_g.0);
    let cell = LatticeCellParam::Tpms {
        kind: TpmsKind::Gyroid,
        mode: TpmsMode::Sheet,
    };
    let lat = fx.add(
        LatticeFeature::new(b, cell.clone(), "8 mm", "0.8 mm")
            .with_skin("1.2 mm", vec![open])
            .with_solid_region(vec![region], "2 mm"),
    );
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.6 mm")
    });
    let other = fx.add(Src {
        mesh: icosphere(Point3::new(100.0, 0.0, 0.0), 5.0, 2),
    });
    let t0 = Instant::now();
    fx.recompute();
    let dt = t0.elapsed();
    assert_mesh_ok(&fx.health(tm));
    for f in [src, lat, other] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    let g = fx.graph(b);
    let mesh = fx.mesh(body(tm));
    eprintln!(
        "corpus mesh lattice + mesh at 0.6 mm: {dt:?}, {} triangles",
        mesh.face_count()
    );
    assert!(watertight(&mesh), "the lattice mesh is watertight");
    let lattice = bare_lattice(&cell, 8.0, 0.8, [0.0; 3], &m.aabb());
    check_skin_and_regions(
        &g,
        &Expect {
            label: "corpus mesh",
            mesh: &m,
            open: &[open_g],
            region: &[region_g],
            skin: 1.2,
            distance: 2.0,
            cell: 8.0,
            lattice: &lattice,
        },
    );
    check_undo_parametric_serialise(&mut fx, lat, b, tm, other, "10 mm", "corpus_mesh");
}

// ----------------------------------------------------------------------------- corpus STEP

/// Names the faces of an imported solid by B-rep face index (`BodyNaming::for_import`, design
/// note §4.6): what `io.import_brep` would do. Its bodies carry no naming yet, so faces of
/// imported solids cannot be referenced (an S12 leftover, see the IMP-15 refinement log).
#[cfg(feature = "occt")]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct NameFaces {
    body: BodyId,
}

#[cfg(feature = "occt")]
impl Feature for NameFaces {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.body)]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let geom = ctx.body(self.body)?.clone();
        let shape = match &geom {
            BodyGeom::Solid(s) => s.brep().expect("a B-rep solid").clone(),
            other => panic!("{other:?}"),
        };
        let naming = BodyNaming::for_import(ctx.feature_id(), &shape)
            .map_err(|e| FeatureError::Kernel(e.to_string()))?;
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: self.body,
                change: BodyChangeKind::Modified {
                    geom,
                    naming: Some(naming),
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

#[cfg(feature = "occt")]
amg_doc::register_feature!(NameFaces, "test.imp15_name_faces", version = 1);

/// `filleted_box.step` imported through `io.import_brep` into a new document: (document, the
/// import feature, the solid body, its BREP-08 tessellation with one group per B-rep face).
#[cfg(feature = "occt")]
fn import_step_part() -> Option<(Fx, FeatureId, BodyId, IndexedMesh)> {
    use amg_features::io::{ImportChoices, ImportSource, import_brep_commands};
    use amg_io::Format;
    use amg_io::brep::import_step_with;
    amg_features::io::link();
    let Some(path) = amg_testkit::testdata("brep/step/filleted_box.step") else {
        assert!(!require_testdata(), "filleted_box.step is missing");
        eprintln!("SKIP: filleted_box.step is not available");
        return None;
    };
    let ctx = JobCtx::detached();
    let imported = import_step_with(&path, &Default::default(), &ctx).unwrap();
    let source =
        ImportSource::from_path(&path, Format::Step, imported.report.declared_unit, &ctx).unwrap();
    let mut fx = Fx::new();
    let root = fx.doc.design().root();
    let plan = import_brep_commands(imported, source, &ImportChoices::new(root)).unwrap();
    let out = plan.apply(&mut fx.doc, root).unwrap();
    fx.recompute();
    let (b, shape) = fx
        .doc
        .evaluated()
        .bodies()
        .find_map(|(id, e)| match &e.geom {
            BodyGeom::Solid(s) => s.brep().map(|s| (id, s.clone())),
            _ => None,
        })
        .expect("a solid body");
    // The tessellation the feature uses (one face group per B-rep face).
    let m = amg_features::implicit::tessellate_grouped(&shape, &ctx).unwrap();
    Some((fx, out.features[0], b, m))
}

/// A cell that fits about three times across the part's smallest side, 2..8 mm.
#[cfg(feature = "occt")]
fn cell_for(b: &Aabb3) -> f64 {
    let s = b.size();
    (s.x.min(s.y).min(s.z) / 3.0).clamp(2.0, 8.0)
}

/// Done-when on a corpus STEP part (`filleted_box.step`, imported by `io.import_brep`, filled
/// through the BREP-08 tessellation): octet struts with a skin; undoable, parametric (cell-size
/// edit recomputes the lattice and the mesh only), save / load round trip, skin solid
/// everywhere along the surface, watertight mesh.
#[cfg(feature = "occt")]
#[test]
fn lattice_on_a_corpus_step_part() {
    let Some((mut fx, src, b, m)) = import_step_part() else {
        return;
    };
    let bb = m.aabb();
    let cell = cell_for(&bb);
    let cell_src = format!("{cell:.3} mm");
    eprintln!(
        "STEP part: {} B-rep faces, {} triangles, box {:?}, cell {cell_src}",
        group_stats(&m).len(),
        m.face_count(),
        bb.size()
    );
    let strut = LatticeCellParam::Strut(StrutCell::Octet);
    let lat = fx.add(
        LatticeFeature::new(b, strut.clone(), &cell_src, "0.8 mm").with_skin("1 mm", Vec::new()),
    );
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.3 mm")
    });
    let other = fx.add(ImplicitPrimitiveFeature::placed(
        PrimitiveParams::sphere("3 mm"),
        PlacementParams::at(["500 mm", "0 mm", "0 mm"]),
    ));
    let t0 = Instant::now();
    fx.recompute();
    let dt = t0.elapsed();
    for f in [src, lat, other] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    assert_mesh_ok(&fx.health(tm));
    let mesh = fx.mesh(body(tm));
    eprintln!(
        "STEP part lattice + mesh at 0.3 mm: {dt:?}, {} triangles",
        mesh.face_count()
    );
    assert!(watertight(&mesh));
    let lattice = bare_lattice(&strut, cell, 0.8, [0.0; 3], &bb);
    check_skin_and_regions(
        &fx.graph(b),
        &Expect {
            label: "STEP part",
            mesh: &m,
            open: &[],
            region: &[],
            skin: 1.0,
            distance: 0.0,
            cell,
            lattice: &lattice,
        },
    );
    let new_cell = format!("{:.3} mm", cell * 1.25);
    check_undo_parametric_serialise(&mut fx, lat, b, tm, other, &new_cell, "step_part");
}

/// The same STEP part with its faces named: the top face open, the -X face kept solid; the
/// sampled open-face / skin / region checks on B-rep face picks.
#[cfg(feature = "occt")]
#[test]
fn lattice_open_faces_and_solid_regions_on_a_step_part() {
    let Some((mut fx, _, b, m)) = import_step_part() else {
        return;
    };
    let named = fx.add(NameFaces { body: b });
    fx.recompute();
    assert_eq!(fx.health(named), Health::Ok);
    let bb = m.aabb();
    let stats = group_stats(&m);
    let largest = |pick: &dyn Fn(Vec3, f64) -> bool| {
        stats
            .iter()
            .filter(|(_, (a, n, _))| pick(*n, *a))
            .max_by(|x, y| x.1.0.total_cmp(&y.1.0).then(y.0.cmp(x.0)))
            .map(|(g, _)| *g)
            .expect("a face")
    };
    let top = largest(&|n, a| n.z > 0.9 * a);
    let side = largest(&|n, a| n.x < -0.9 * a);
    let cell = cell_for(&bb);
    let cell_src = format!("{cell:.3} mm");
    let open = vec![fx.face_ref(b, TopoKind::Face, top.0)];
    let region = vec![fx.face_ref(b, TopoKind::Face, side.0)];
    let gyroid = LatticeCellParam::Tpms {
        kind: TpmsKind::Gyroid,
        mode: TpmsMode::Sheet,
    };
    let lat = fx.add(
        LatticeFeature::new(b, gyroid.clone(), &cell_src, "0.7 mm")
            .with_skin("1 mm", open)
            .with_solid_region(region, "2 mm"),
    );
    let t0 = Instant::now();
    fx.recompute();
    eprintln!(
        "STEP part with picks: top face {top:?}, solid face {side:?}, lattice {:?}",
        t0.elapsed()
    );
    assert_eq!(fx.health(lat), Health::Ok);
    let lattice = bare_lattice(&gyroid, cell, 0.7, [0.0; 3], &bb);
    check_skin_and_regions(
        &fx.graph(b),
        &Expect {
            label: "STEP part with picks",
            mesh: &m,
            open: &[top],
            region: &[side],
            skin: 1.0,
            distance: 2.0,
            cell,
            lattice: &lattice,
        },
    );
}

// ----------------------------------------------------------------------------- warnings, errors

fn warnings(h: &Health) -> Vec<String> {
    match h {
        Health::Warning(w) => w.iter().map(|d| d.message.clone()).collect(),
        Health::Ok => Vec::new(),
        other => panic!("{other:?}"),
    }
}

fn error(h: &Health) -> String {
    match h {
        Health::Error(d) => d.message.clone(),
        other => panic!("expected an error, got {other:?}"),
    }
}

/// A thickness or skin below `min_feature` gives a warning; a network offset is not a size.
#[test]
fn thin_walls_struts_and_skins_give_a_min_feature_warning() {
    let mut fx = Fx::new();
    let src = fx.add(Src {
        mesh: icosphere(Point3::ZERO, 10.0, 3),
    });
    let b = body(src);
    let gyroid = |mode| LatticeCellParam::Tpms {
        kind: TpmsKind::Gyroid,
        mode,
    };
    let new = |cell, t: &str| LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(b, cell, "5 mm", t)
    };
    let ok = fx.add(new(gyroid(TpmsMode::Sheet), "0.8 mm"));
    let thin = fx.add(new(gyroid(TpmsMode::Sheet), "0.3 mm"));
    let thin_strut = fx.add(new(LatticeCellParam::Strut(StrutCell::Bcc), "0.25 mm"));
    let lower = fx.add(LatticeFeature {
        min_feature: Expr::Inline("0.2 mm".into()),
        ..new(gyroid(TpmsMode::Sheet), "0.3 mm")
    });
    let skin = fx.add(new(gyroid(TpmsMode::Sheet), "0.8 mm").with_skin("0.2 mm", Vec::new()));
    let graded = fx.add(new(gyroid(TpmsMode::Sheet), "1 mm").with_thickness(
        ThicknessParam::graded(
            FieldParam::Expression("z".into()),
            RampParams::linear(["-10 mm", "10 mm"], ["0.3 mm", "1.2 mm"]),
        ),
    ));
    let network = fx.add(new(gyroid(TpmsMode::Network), "0 mm"));
    fx.recompute();
    for f in [ok, lower, network] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    let w = warnings(&fx.health(thin));
    assert!(
        w.len() == 1 && w[0].contains("wall thickness of 0.3 mm") && w[0].contains("0.4 mm"),
        "{w:?}"
    );
    let w = warnings(&fx.health(thin_strut));
    assert!(w.len() == 1 && w[0].contains("strut thickness"), "{w:?}");
    let w = warnings(&fx.health(skin));
    assert!(
        w.len() == 1 && w[0].contains("skin thickness of 0.2 mm"),
        "{w:?}"
    );
    let w = warnings(&fx.health(graded));
    assert!(
        w.len() == 1 && w[0].contains("goes down to 0.3 mm"),
        "{w:?}"
    );
    // Every lattice above is a usable body despite the warning.
    for f in [thin, thin_strut, skin, graded] {
        let b = fx
            .doc
            .evaluated()
            .bodies()
            .find(|(id, _)| id.origin == f)
            .map(|(id, _)| id)
            .unwrap();
        assert!(!fx.graph(b).bounds().is_empty());
    }
}

#[test]
fn invalid_lattices_report_their_field() {
    let mut fx = Fx::new();
    let src = fx.add(Src {
        mesh: icosphere(Point3::ZERO, 10.0, 3),
    });
    let imp = fx.add(ImplicitPrimitiveFeature::placed(
        PrimitiveParams::sphere("8 mm"),
        PlacementParams::at(["40 mm", "0 mm", "0 mm"]),
    ));
    fx.recompute();
    let b = body(src);
    let (cube, g) = grouped_box(Point3::new(60.0, 0.0, 0.0), Point3::new(70.0, 10.0, 10.0));
    let boxed = fx.add(Src { mesh: cube });
    fx.recompute();
    let top = fx.face_ref(body(boxed), TopoKind::FaceGroup, g[1].0);
    let octet = || LatticeCellParam::Strut(StrutCell::Octet);
    let new = |b, size: &str, t: &str| LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(b, octet(), size, t)
    };
    let zero = fx.add(new(b, "5 mm", "0 mm"));
    let neg_cell = fx.add(new(b, "-5 mm", "1 mm"));
    let ratio = fx.add(new(b, "5 mm", "1 mm").with_cell_size(["1 mm", "5 mm", "20 mm"]));
    let unpicked = fx.add(LatticeFeature {
        body: None,
        ..new(b, "5 mm", "1 mm")
    });
    // Open faces of another body; faces on an implicit body.
    let wrong_body = fx.add(new(b, "5 mm", "1 mm").with_skin("1 mm", vec![top.clone()]));
    let implicit = fx.add(new(body(imp), "5 mm", "1 mm").with_skin("1 mm", vec![top]));
    let implicit_ok = fx.add(new(body(imp), "4 mm", "1 mm").with_skin("1 mm", Vec::new()));
    fx.recompute();
    assert!(error(&fx.health(zero)).contains("thickness"));
    assert!(error(&fx.health(neg_cell)).contains("cell size"));
    assert!(error(&fx.health(ratio)).contains("16 : 1"));
    assert!(error(&fx.health(unpicked)).contains("select the body"));
    assert!(error(&fx.health(wrong_body)).contains("lattice body"));
    assert!(error(&fx.health(implicit)).contains("lattice body"));
    assert_eq!(fx.health(implicit_ok), Health::Ok);
}

// ----------------------------------------------------------------------------- goldens

/// Golden: gyroid sheet in an icosphere with a skin, meshed at 0.4 mm.
#[test]
fn golden_lattice_feature_gyroid_in_sphere() {
    let mut fx = Fx::new();
    let src = fx.add(Src {
        mesh: icosphere(Point3::new(1.0, 2.0, 3.0), 10.0, 4),
    });
    let b = body(src);
    let lat = fx.add(
        LatticeFeature::new(
            b,
            LatticeCellParam::Tpms {
                kind: TpmsKind::Gyroid,
                mode: TpmsMode::Sheet,
            },
            "6 mm",
            "0.8 mm",
        )
        .with_skin("1 mm", Vec::new()),
    );
    let tm = fx.add(ImplicitToMeshFeature::new(b, "0.4 mm"));
    fx.recompute();
    assert_eq!(fx.health(lat), Health::Ok);
    assert_mesh_ok(&fx.health(tm));
    let m = fx.mesh(b);
    assert!(watertight(&m));
    assert_golden!("implicit", "lattice_feature_gyroid_sphere", soup(&m));
}

/// Golden: rotated octet struts in a box, top face open, one side solid, thickness graded by
/// the distance to that side.
#[test]
fn golden_lattice_feature_octet_in_box() {
    let mut fx = Fx::new();
    let (cube, g) = grouped_box(Point3::new(0.0, 0.0, 0.0), Point3::new(20.0, 16.0, 12.0));
    let src = fx.add(Src { mesh: cube.clone() });
    fx.recompute();
    let b = body(src);
    let top = fx.face_ref(b, TopoKind::FaceGroup, g[1].0);
    let side = fx.face_ref(b, TopoKind::FaceGroup, g[4].0);
    let cell = LatticeCellParam::Strut(StrutCell::Octet);
    let lat = fx.add(
        LatticeFeature::new(b, cell.clone(), "5 mm", "0.8 mm")
            .rotated(["0 deg", "0 deg", "30 deg"])
            .with_skin("0.8 mm", vec![top])
            .with_solid_region(vec![side.clone()], "1.5 mm")
            .with_thickness(ThicknessParam::graded(
                FieldParam::DistanceToFaces(vec![side]),
                RampParams::linear(["0 mm", "20 mm"], ["1.2 mm", "0.6 mm"]),
            )),
    );
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.3 mm")
    });
    fx.recompute();
    assert_eq!(fx.health(lat), Health::Ok);
    assert_mesh_ok(&fx.health(tm));
    let m = fx.mesh(body(tm));
    assert!(watertight(&m));
    assert_golden!("implicit", "lattice_feature_octet_box", soup(&m));
    // The graded struts: thicker next to the solid side (x = 0) than at x = 20.
    let g = fx.graph(b);
    let solid_near = points(
        &Aabb3::new(Point3::new(2.0, 1.0, 1.0), Point3::new(5.0, 15.0, 11.0)),
        40_000,
        3,
    );
    let solid_far = points(
        &Aabb3::new(Point3::new(15.0, 1.0, 1.0), Point3::new(18.0, 15.0, 11.0)),
        40_000,
        3,
    );
    let frac = |pts: &[Point3]| {
        let mut v = vec![0.0; pts.len()];
        g.eval_batch(pts, &mut v);
        v.iter().filter(|&&d| d < 0.0).count() as f64 / pts.len() as f64
    };
    let (near, far) = (frac(&solid_near), frac(&solid_far));
    eprintln!("graded octet: solid fraction {near:.3} near the solid side, {far:.3} far");
    assert!(near > far * 1.5, "{near} vs {far}");
}

/// Golden: open faces through the sampled checks on a simple box (fast, always runs).
#[test]
fn golden_lattice_feature_open_box_checks() {
    let mut fx = Fx::new();
    let (cube, g) = grouped_box(
        Point3::new(-12.0, -10.0, -8.0),
        Point3::new(12.0, 10.0, 8.0),
    );
    let src = fx.add(Src { mesh: cube.clone() });
    fx.recompute();
    let b = body(src);
    let open: Vec<TopoRef> = [g[1], g[5]]
        .iter()
        .map(|x| fx.face_ref(b, TopoKind::FaceGroup, x.0))
        .collect();
    let region = vec![fx.face_ref(b, TopoKind::FaceGroup, g[0].0)];
    let cell = LatticeCellParam::Tpms {
        kind: TpmsKind::Diamond,
        mode: TpmsMode::Sheet,
    };
    let rot = [0.2, -0.1, 0.4];
    let lat = fx.add(
        LatticeFeature::new(b, cell.clone(), "6 mm", "0.7 mm")
            .rotated(["0.2 rad", "-0.1 rad", "0.4 rad"])
            .with_skin("1 mm", open)
            .with_solid_region(region, "2 mm"),
    );
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.35 mm")
    });
    fx.recompute();
    assert_eq!(fx.health(lat), Health::Ok);
    let m = fx.mesh(body(tm));
    assert!(watertight(&m));
    assert_golden!("implicit", "lattice_feature_diamond_open_box", soup(&m));
    let lattice = bare_lattice(&cell, 6.0, 0.7, rot, &cube.aabb());
    check_skin_and_regions(
        &fx.graph(b),
        &Expect {
            label: "open box",
            mesh: &cube,
            open: &[g[1], g[5]],
            region: &[g[0]],
            skin: 1.0,
            distance: 2.0,
            cell: 6.0,
            lattice: &lattice,
        },
    );
}

// ----------------------------------------------------------------------------- R3

/// The R3 model: Thingi10K "Almost Impossible Heart" (watertight, 7 044 triangles) subdivided
/// four times (1 803 264 triangles, same surface) and scaled to 100 mm.
fn r3_model() -> Option<IndexedMesh> {
    let mut m = corpus_mesh("thingi10k-78736")?;
    for _ in 0..4 {
        m = subdivide(&m);
    }
    Some(scaled_to(&m, 100.0))
}

/// R3 (vision budget): a ~1 M-triangle watertight corpus model at 100 mm, octet struts, 6 mm
/// cell, 1.0 mm diameter, 1.0 mm skin, body baked at 0.25 mm, meshed at 0.2 mm: bake, lattice
/// and mesh in under 45 s, watertight. The budget is asserted with `AMG_STRICT_TIMING=1`
/// (release build); otherwise the timings are printed for the smaller check below.
#[test]
fn budget_r3_lattice_of_a_million_triangle_model() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the R3 budget");
        return;
    }
    let Some(m) = r3_model() else {
        return;
    };
    assert!(watertight(&m));
    let tris = m.face_count();
    let mut fx = Fx::new();
    let src = fx.add(Src { mesh: m });
    fx.recompute();
    let b = body(src);
    amg_features::implicit::clear_prepared_bodies();
    let t0 = Instant::now();
    let lat = fx.add(LatticeFeature {
        body_field: BodyFieldParam::Sampled(Expr::Inline("0.25 mm".into())),
        ..LatticeFeature::new(b, LatticeCellParam::Strut(StrutCell::Octet), "6 mm", "1 mm")
            .with_skin("1 mm", Vec::new())
    });
    fx.recompute();
    let t_lattice = t0.elapsed();
    assert_eq!(fx.health(lat), Health::Ok);
    let t1 = Instant::now();
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.2 mm")
    });
    fx.recompute();
    let t_mesh = t1.elapsed();
    assert_mesh_ok(&fx.health(tm));
    let mesh = fx.mesh(body(tm));
    let total = t_lattice + t_mesh;
    eprintln!(
        "R3: {tris}-triangle model; prepare + bake + lattice {t_lattice:?}, mesh at 0.2 mm \
         {t_mesh:?} ({} triangles); total {total:?} (budget 45 s)",
        mesh.face_count()
    );
    assert!(watertight(&mesh), "R3 mesh is watertight");
    assert!(
        total.as_secs_f64() < 45.0,
        "R3 took {total:?} (budget 45 s)"
    );
}

/// The R3 pipeline at a small scale (always runs): the same model at 30 mm, coarser cell.
#[test]
fn r3_pipeline_small_is_watertight() {
    let Some(raw) = corpus_mesh("thingi10k-78736") else {
        return;
    };
    let m = scaled_to(&raw, 30.0);
    let mut fx = Fx::new();
    let src = fx.add(Src { mesh: m });
    let b = body(src);
    let lat = fx.add(LatticeFeature {
        body_field: BodyFieldParam::Sampled(Expr::Inline("0.25 mm".into())),
        ..LatticeFeature::new(b, LatticeCellParam::Strut(StrutCell::Octet), "6 mm", "1 mm")
            .with_skin("1 mm", Vec::new())
    });
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(b, "0.3 mm")
    });
    let t0 = Instant::now();
    fx.recompute();
    let dt = t0.elapsed();
    assert_eq!(fx.health(lat), Health::Ok);
    assert_mesh_ok(&fx.health(tm));
    let mesh = fx.mesh(body(tm));
    eprintln!(
        "R3 small (30 mm, sampled body): {dt:?}, {} triangles",
        mesh.face_count()
    );
    assert!(watertight(&mesh));
    // The sampled body field is a grid node, the lattice clipped to it.
    let g = fx.graph(b);
    assert!(g.nodes().iter().any(|n| matches!(n, Node::Grid(_))));
}
