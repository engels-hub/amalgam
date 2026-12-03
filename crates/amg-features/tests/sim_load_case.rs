//! FEM-13: the shared load-case model on documents. Done-when items:
//! 2. `resolve_load_case` on box, cylinder-with-hole and L-bracket fixtures returns the expected
//!    `Target`s and one diagnostic per unresolved reference;
//! 3. `target_triangles` of a face target has the face's area within the tessellation bound;
//! 4. a GEN-05-style mapping of a load case onto voxel boundary cells using only this API.
//! (1, the serde proptest, is `amg-fem/tests/model_serde.rs`.)
//!
//! FEM-03's fixtures do not exist yet, so this file builds equivalent ones: the three parts as
//! mesh bodies with named face groups (run everywhere) and as B-rep solids with named faces,
//! edges and vertices (need the `occt` feature, AMG_OCCT_DIR).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_core::{Point3, Vec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Design, Document, EntityRef,
    Evaluated, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx, SketchId,
    register_feature,
};
use amg_features::mesh::MeshEntityRef;
use amg_features::sim::{
    BcDef, GeometryOptions, LoadCaseDef, PatchKey, SimError, SimRef, Study, StudyGeometry,
    StudyType, codes, resolve_load_case, study_geometry, target_triangles,
};
use amg_fem::model::{Axes, Constraint, Direction, Frame, Load, LoadCase, Target};
use amg_fem::{BodyIx, FemDiagnostic, PatchId, Severity};
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::{FaceGroupId, FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh, Primitive};
use serde::{Deserialize, Serialize};

// ---- mesh fixtures ---------------------------------------------------------------------------

/// Triangles with named face groups; each triangle is oriented to face along `want`.
#[derive(Default)]
struct MeshBuilder {
    positions: Vec<Point3>,
    tris: Vec<[u32; 3]>,
    tri_group: Vec<usize>,
    groups: Vec<(String, Option<Primitive>)>,
}

impl MeshBuilder {
    fn vertex(&mut self, p: Point3) -> u32 {
        self.positions.push(p);
        u32::try_from(self.positions.len() - 1).unwrap()
    }

    fn group(&mut self, name: &str, primitive: Option<Primitive>) -> usize {
        self.groups.push((name.to_owned(), primitive));
        self.groups.len() - 1
    }

    fn tri(&mut self, mut t: [u32; 3], group: usize, want: Vec3) {
        let [a, b, c] = t.map(|v| self.positions[v as usize]);
        if (b - a).cross(c - a).dot(want) < 0.0 {
            t.swap(1, 2);
        }
        self.tris.push(t);
        self.tri_group.push(group);
    }

    fn quad(&mut self, q: [u32; 4], group: usize, want: Vec3) {
        self.tri([q[0], q[1], q[2]], group, want);
        self.tri([q[0], q[2], q[3]], group, want);
    }

    fn finish(self) -> IndexedMesh {
        let mut m = IndexedMesh::new(self.positions, self.tris).unwrap();
        let ids: Vec<FaceGroupId> = self
            .groups
            .into_iter()
            .map(|(name, primitive)| {
                let mut info = FaceGroupInfo::new(GroupOrigin::User);
                info.name = Some(name);
                info.primitive = primitive;
                m.groups.alloc(info)
            })
            .collect();
        for (t, g) in self.tri_group.iter().enumerate() {
            m.groups.set(FaceId(u32::try_from(t).unwrap()), ids[*g]);
        }
        m
    }
}

/// Ear clipping of a counter-clockwise simple polygon.
fn ear_clip(poly: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut idx: Vec<usize> = (0..poly.len()).collect();
    let mut out = Vec::new();
    while idx.len() > 3 {
        let n = idx.len();
        let ear = (0..n)
            .find(|&i| {
                let (p, c, q) = (idx[(i + n - 1) % n], idx[i], idx[(i + 1) % n]);
                cross(poly[p], poly[c], poly[q]) > 0.0
                    && idx.iter().all(|&o| {
                        o == p
                            || o == c
                            || o == q
                            || !(cross(poly[p], poly[c], poly[o]) >= 0.0
                                && cross(poly[c], poly[q], poly[o]) >= 0.0
                                && cross(poly[q], poly[p], poly[o]) >= 0.0)
                    })
            })
            .expect("a simple CCW polygon has an ear");
        out.push([idx[(ear + n - 1) % n], idx[ear], idx[(ear + 1) % n]]);
        idx.remove(ear);
    }
    out.push([idx[0], idx[1], idx[2]]);
    out
}

/// A prism over a CCW polygon, `z = 0 .. h`, moved by `at`: one group per side (`names`) and
/// the caps `ZMin` / `ZMax`, all planar.
fn prism_mesh(poly: &[[f64; 2]], names: &[&str], h: f64, at: Vec3) -> IndexedMesh {
    let n = poly.len();
    let mut m = MeshBuilder::default();
    let bottom: Vec<u32> = poly
        .iter()
        .map(|p| m.vertex(at + Vec3::new(p[0], p[1], 0.0)))
        .collect();
    let top: Vec<u32> = poly
        .iter()
        .map(|p| m.vertex(at + Vec3::new(p[0], p[1], h)))
        .collect();
    for i in 0..n {
        let j = (i + 1) % n;
        let d = Vec3::new(poly[j][0] - poly[i][0], poly[j][1] - poly[i][1], 0.0);
        let out = Vec3::new(d.y, -d.x, 0.0).normalize();
        let g = m.group(
            names[i],
            Some(Primitive::Plane {
                origin: at + Vec3::new(poly[i][0], poly[i][1], 0.0),
                normal: out,
            }),
        );
        m.quad([bottom[i], bottom[j], top[j], top[i]], g, out);
    }
    let zmin = m.group(
        "ZMin",
        Some(Primitive::Plane {
            origin: at,
            normal: Vec3::NEG_Z,
        }),
    );
    let zmax = m.group(
        "ZMax",
        Some(Primitive::Plane {
            origin: at + Vec3::new(0.0, 0.0, h),
            normal: Vec3::Z,
        }),
    );
    for [a, b, c] in ear_clip(poly) {
        m.tri([bottom[a], bottom[b], bottom[c]], zmin, Vec3::NEG_Z);
        m.tri([top[a], top[b], top[c]], zmax, Vec3::Z);
    }
    m.finish()
}

const BOX: [f64; 3] = [40.0, 20.0, 10.0];
const TUBE: (f64, f64, f64) = (10.0, 4.0, 20.0); // outer radius, hole radius, height
const TUBE_SEGMENTS: usize = 48;

fn box_mesh(at: Vec3) -> IndexedMesh {
    let [x, y, z] = BOX;
    prism_mesh(
        &[[0.0, 0.0], [x, 0.0], [x, y], [0.0, y]],
        &["YMin", "XMax", "YMax", "XMin"],
        z,
        at,
    )
}

/// An L-shaped bracket: 30 × 25 legs, 5 thick, 10 high.
const L_POLY: [[f64; 2]; 6] = [
    [0.0, 0.0],
    [30.0, 0.0],
    [30.0, 5.0],
    [5.0, 5.0],
    [5.0, 25.0],
    [0.0, 25.0],
];

fn l_mesh(at: Vec3) -> IndexedMesh {
    prism_mesh(
        &L_POLY,
        &["Base", "FootEnd", "FootTop", "Inner", "LegEnd", "Back"],
        10.0,
        at,
    )
}

/// A cylinder with a coaxial through hole (axis +Z through `at`), groups `Outer`, `Inner`
/// (cylinders) and the annular caps `ZMin`, `ZMax`.
fn tube_mesh(at: Vec3) -> IndexedMesh {
    let (r_out, r_in, h) = TUBE;
    let n = TUBE_SEGMENTS;
    let mut m = MeshBuilder::default();
    let ring = |m: &mut MeshBuilder, r: f64, z: f64| -> Vec<u32> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                m.vertex(at + Vec3::new(r * a.cos(), r * a.sin(), z))
            })
            .collect()
    };
    let (ob, ot) = (ring(&mut m, r_out, 0.0), ring(&mut m, r_out, h));
    let (ib, it) = (ring(&mut m, r_in, 0.0), ring(&mut m, r_in, h));
    let cyl = |radius| {
        Some(Primitive::Cylinder {
            origin: at,
            axis: Vec3::Z,
            radius,
        })
    };
    let outer = m.group("Outer", cyl(r_out));
    let inner = m.group("Inner", cyl(r_in));
    let zmin = m.group(
        "ZMin",
        Some(Primitive::Plane {
            origin: at,
            normal: Vec3::NEG_Z,
        }),
    );
    let zmax = m.group(
        "ZMax",
        Some(Primitive::Plane {
            origin: at + Vec3::new(0.0, 0.0, h),
            normal: Vec3::Z,
        }),
    );
    for i in 0..n {
        let j = (i + 1) % n;
        let a = std::f64::consts::TAU * (i as f64 + 0.5) / n as f64;
        let radial = Vec3::new(a.cos(), a.sin(), 0.0);
        m.quad([ob[i], ob[j], ot[j], ot[i]], outer, radial);
        m.quad([ib[i], ib[j], it[j], it[i]], inner, -radial);
        m.quad([ob[i], ob[j], ib[j], ib[i]], zmin, Vec3::NEG_Z);
        m.quad([ot[i], ot[j], it[j], it[i]], zmax, Vec3::Z);
    }
    m.finish()
}

/// `fem13.mesh_part`: one of the mesh fixtures as body slot 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct MeshPart {
    kind: String,
    at: [f64; 3],
}

impl Feature for MeshPart {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let at = Vec3::from_array(self.at);
        let mesh = match self.kind.as_str() {
            "box" => box_mesh(at),
            "tube" => tube_mesh(at),
            "l" => l_mesh(at),
            other => {
                return Err(FeatureError::InvalidValue {
                    field: "kind",
                    msg: format!("unknown part {other}"),
                });
            }
        };
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(mesh)),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

register_feature!(MeshPart, "fem13.mesh_part", version = 1);

// ---- document helpers ------------------------------------------------------------------------

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn add(d: &mut Design, f: FeatureBox) -> BodyId {
    let root = d.root();
    let id = d.add_feature(None, f, root, None).unwrap();
    BodyId {
        origin: id,
        slot: 0,
    }
}

fn mesh_part(d: &mut Design, kind: &str, at: [f64; 3]) -> BodyId {
    add(
        d,
        FeatureBox::new(MeshPart {
            kind: kind.to_owned(),
            at,
        }),
    )
}

/// The mesh fixtures: a box at the origin, a tube at x = 60, an L-bracket at y = 40, and a box
/// far away that is not in the study.
struct MeshFixture {
    doc: Document,
    boxb: BodyId,
    tube: BodyId,
    lb: BodyId,
    outside: BodyId,
}

impl MeshFixture {
    fn new() -> MeshFixture {
        amg_features::sim::link();
        let mut d = Design::new("fem13 mesh");
        let boxb = mesh_part(&mut d, "box", [0.0; 3]);
        let tube = mesh_part(&mut d, "tube", [60.0, 0.0, 0.0]);
        let lb = mesh_part(&mut d, "l", [0.0, 40.0, 0.0]);
        let outside = mesh_part(&mut d, "box", [100.0, 100.0, 0.0]);
        let mut doc = Document::from_design(d);
        doc.recompute_blocking(jobs()).unwrap();
        MeshFixture {
            doc,
            boxb,
            tube,
            lb,
            outside,
        }
    }

    fn eval(&self) -> &Evaluated {
        self.doc.evaluated()
    }

    fn study(&self) -> Study {
        let mut s = Study::new("Static", StudyType::Static);
        s.bodies = vec![self.boxb, self.tube, self.lb];
        s
    }

    fn geometry(&self) -> StudyGeometry {
        study_geometry(&self.study(), self.doc.design(), self.eval(), &ctx()).unwrap()
    }

    fn mesh(&self, b: BodyId) -> &IndexedMesh {
        match &self.eval().body(b).unwrap().geom {
            BodyGeom::Mesh(m) => m,
            _ => panic!("not a mesh"),
        }
    }

    fn group(&self, b: BodyId, name: &str) -> FaceGroupId {
        let m = self.mesh(b);
        m.groups
            .ids()
            .find(|g| m.groups.info(*g).unwrap().name.as_deref() == Some(name))
            .unwrap_or_else(|| panic!("no group {name}"))
    }

    fn gref(&self, b: BodyId, name: &str) -> SimRef {
        SimRef::MeshGroup {
            body: b,
            group: MeshEntityRef::new(self.mesh(b), self.group(b, name)).unwrap(),
        }
    }

    /// The expected target of one named group.
    fn face(&self, g: &StudyGeometry, b: BodyId, name: &str) -> (BodyIx, PatchId) {
        let gid = self.group(b, name);
        (
            g.ix_of(b).unwrap(),
            g.patch(b, PatchKey::MeshGroup(gid.0)).unwrap(),
        )
    }
}

fn fixed(name: &str, targets: Vec<SimRef>) -> BcDef<Constraint> {
    BcDef::new(
        name,
        targets,
        Constraint::Fixed {
            target: Target::unresolved(),
            axes: Axes::ALL,
            frame: Frame::Global,
        },
    )
}

fn force(name: &str, targets: Vec<SimRef>, total: f64, dir: Vec3) -> BcDef<Load> {
    BcDef::new(
        name,
        targets,
        Load::Force {
            target: Target::unresolved(),
            total,
            dir: Direction::Vector(dir),
        },
    )
}

fn pressure(name: &str, targets: Vec<SimRef>, p: f64) -> BcDef<Load> {
    BcDef::new(
        name,
        targets,
        Load::Pressure {
            target: Target::unresolved(),
            p,
        },
    )
}

fn pin(name: &str, targets: Vec<SimRef>) -> BcDef<Constraint> {
    BcDef::new(
        name,
        targets,
        Constraint::Pin {
            target: Target::unresolved(),
            radial: true,
            tangential: true,
            axial: false,
        },
    )
}

fn gravity() -> BcDef<Load> {
    BcDef::new(
        "Gravity",
        Vec::new(),
        Load::Gravity {
            accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
        },
    )
}

fn codes_of(diags: &[FemDiagnostic]) -> Vec<(&str, &str)> {
    diags
        .iter()
        .map(|d| (d.code.as_str(), d.target.as_deref().unwrap_or("")))
        .collect()
}

fn area(tris: &[[Point3; 3]]) -> f64 {
    tris.iter()
        .map(|t| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length())
        .sum()
}

// ---- geometry --------------------------------------------------------------------------------

#[test]
fn study_geometry_numbers_patches_per_body_in_key_order() {
    let f = MeshFixture::new();
    let g = f.geometry();
    assert_eq!(
        g.body_ix,
        vec![(f.boxb, BodyIx(0)), (f.tube, BodyIx(1)), (f.lb, BodyIx(2))]
    );
    // 6 box groups, 4 tube groups, 8 L groups; ids run on across bodies.
    assert_eq!(g.patch_of.len(), 6 + 4 + 8);
    let ids: Vec<u32> = g.patch_of.values().map(|p| p.0).collect();
    assert_eq!(ids, (0..18).collect::<Vec<_>>());
    for (b, ix) in &g.body_ix {
        assert_eq!(g.ix_of(*b), Some(*ix));
        assert_eq!(g.body_of(*ix), Some(*b));
        let s = g.input.body(*ix).unwrap();
        assert_eq!(s.tris.len(), f.mesh(*b).tris.len());
        assert_eq!(s.patch.len(), s.tris.len());
    }
    assert!(g.ix_of(f.outside).is_none());
    let (ix, p) = f.face(&g, f.tube, "Inner");
    assert_eq!(
        g.key_of(p),
        Some((f.tube, PatchKey::MeshGroup(f.group(f.tube, "Inner").0)))
    );
    match g.patch_info(ix, p).unwrap() {
        amg_fem::mesh::PatchInfo::Cylinder {
            origin,
            axis,
            radius,
        } => {
            assert_eq!(*radius, TUBE.1);
            assert!((axis.dot(Vec3::Z) - 1.0).abs() < 1e-12);
            assert!((*origin - Point3::new(60.0, 0.0, 0.0)).length() < 1e-12);
        }
        other => panic!("{other:?}"),
    }
    // Fitted plane normals are oriented outwards.
    let (ix, p) = f.face(&g, f.boxb, "XMin");
    assert_eq!(
        g.patch_info(ix, p),
        Some(&amg_fem::mesh::PatchInfo::Plane {
            origin: Point3::new(0.0, BOX[1], 0.0),
            normal: Vec3::NEG_X
        })
    );
    // Equal inputs, equal geometry: keys and ids are deterministic.
    let again = f.geometry();
    assert_eq!(again.patch_of, g.patch_of);
    assert_eq!(again.geometry_keys, g.geometry_keys);
    assert_eq!(*again.input, *g.input);
    assert!(g.diagnostics.is_empty());
    assert!(g.deflection.is_empty(), "mesh bodies are not tessellated");
    // The projector snaps onto the patch: a point off the hole wall lands on it.
    let q = g
        .projector
        .project(ix, p, Point3::new(-3.0, 5.0, 5.0))
        .unwrap();
    assert!((q - Point3::new(0.0, 5.0, 5.0)).length() < 1e-12);
}

#[test]
fn study_geometry_errors_and_cancel() {
    let f = MeshFixture::new();
    let e = f.eval();
    let opts = GeometryOptions::default();
    assert!(matches!(
        StudyGeometry::build(&[], e, &opts, &ctx()),
        Err(SimError::NoBodies)
    ));
    let missing = BodyId {
        origin: FeatureId(999),
        slot: 0,
    };
    assert!(matches!(
        StudyGeometry::build(&[f.boxb, missing], e, &opts, &ctx()),
        Err(SimError::Geometry(b, _)) if b == missing
    ));
    let token = CancelToken::new();
    token.cancel();
    assert!(matches!(
        StudyGeometry::build(&[f.boxb], e, &opts, &JobCtx::with_token(token)),
        Err(SimError::Cancelled)
    ));
    // Duplicates are dropped, order is kept.
    let g = StudyGeometry::build(&[f.lb, f.boxb, f.lb], e, &opts, &ctx()).unwrap();
    assert_eq!(g.body_ix, vec![(f.lb, BodyIx(0)), (f.boxb, BodyIx(1))]);
}

// ---- Done-when 2: resolve_load_case (mesh fixtures) ------------------------------------------

#[test]
fn mesh_fixtures_resolve_to_expected_targets() {
    let f = MeshFixture::new();
    let g = f.geometry();
    let mut c = LoadCaseDef::new("Load Case 1");
    c.constraints
        .push(fixed("Fixed 1", vec![f.gref(f.boxb, "XMin")]));
    c.constraints
        .push(pin("Pin 1", vec![f.gref(f.tube, "Inner")]));
    let mut off = fixed("Suppressed", vec![f.gref(f.lb, "Back")]);
    off.suppressed = true;
    c.constraints.push(off);
    c.constraints.push(fixed(
        "Fixed 2",
        // Two faces of the L in reverse order plus a duplicate: one sorted face list.
        vec![
            f.gref(f.lb, "LegEnd"),
            f.gref(f.lb, "Base"),
            f.gref(f.lb, "LegEnd"),
        ],
    ));
    c.loads.push(force(
        "Force 1",
        vec![f.gref(f.boxb, "XMax")],
        100.0,
        Vec3::NEG_Z,
    ));
    c.loads
        .push(pressure("Pressure 1", vec![f.gref(f.tube, "ZMax")], 2.0));
    c.loads.push(gravity());
    c.loads.push(BcDef::new(
        "Remote 1",
        // A whole body and a point on the L-bracket's corner.
        vec![
            SimRef::Body(f.boxb),
            SimRef::Point(Point3::new(0.0, 40.0, 0.0)),
        ],
        Load::RemoteForce {
            target: Target::unresolved(),
            point: Point3::new(20.0, 10.0, 30.0),
            force: Vec3::new(0.0, 0.0, -10.0),
            moment: Vec3::ZERO,
        },
    ));
    c.loads.push(BcDef::new(
        "Heat",
        vec![SimRef::Solid(EntityRef::Body(f.tube))],
        Load::Temperature {
            bodies: Vec::new(),
            delta: 20.0,
        },
    ));
    let (case, diags) = resolve_load_case(&c, &g, f.doc.design(), f.eval());
    assert!(diags.is_empty(), "{diags:?}");

    let faces = |v: Vec<(BodyIx, PatchId)>| Target::Faces(v);
    let mut l_faces = vec![f.face(&g, f.lb, "LegEnd"), f.face(&g, f.lb, "Base")];
    l_faces.sort();
    let want = LoadCase {
        name: "Load Case 1".into(),
        constraints: vec![
            Constraint::Fixed {
                target: faces(vec![f.face(&g, f.boxb, "XMin")]),
                axes: Axes::ALL,
                frame: Frame::Global,
            },
            Constraint::Pin {
                target: faces(vec![f.face(&g, f.tube, "Inner")]),
                radial: true,
                tangential: true,
                axial: false,
            },
            Constraint::Fixed {
                target: faces(l_faces),
                axes: Axes::ALL,
                frame: Frame::Global,
            },
        ],
        loads: vec![
            Load::Force {
                target: faces(vec![f.face(&g, f.boxb, "XMax")]),
                total: 100.0,
                dir: Direction::Vector(Vec3::NEG_Z),
            },
            Load::Pressure {
                target: faces(vec![f.face(&g, f.tube, "ZMax")]),
                p: 2.0,
            },
            Load::Gravity {
                accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
            },
            Load::RemoteForce {
                target: Target::Union(vec![
                    Target::Bodies(vec![BodyIx(0)]),
                    Target::Vertex {
                        body: BodyIx(2),
                        at: Point3::new(0.0, 40.0, 0.0),
                    },
                ]),
                point: Point3::new(20.0, 10.0, 30.0),
                force: Vec3::new(0.0, 0.0, -10.0),
                moment: Vec3::ZERO,
            },
            Load::Temperature {
                bodies: vec![BodyIx(1)],
                delta: 20.0,
            },
        ],
    };
    assert_eq!(case, want);
    // The pin's surface is the hole's cylinder (what FEM-15 and S14 GEN-15 read).
    assert!(matches!(
        g.target_patch_info(case.constraints[1].target()),
        Some(amg_fem::mesh::PatchInfo::Cylinder { radius, .. }) if radius == TUBE.1
    ));
    // Two different planes have no common surface.
    assert_eq!(g.target_patch_info(case.constraints[2].target()), None);
    // Equal constraint sets share a key across cases with different loads.
    let mut c2 = c.clone();
    c2.name = "Load Case 2".into();
    c2.loads.clear();
    let (case2, _) = resolve_load_case(&c2, &g, f.doc.design(), f.eval());
    assert_eq!(case.constraint_key(), case2.constraint_key());
}

#[test]
fn unresolved_refs_give_one_diagnostic_each() {
    let f = MeshFixture::new();
    let g = f.geometry();
    let missing = BodyId {
        origin: FeatureId(999),
        slot: 0,
    };
    // A group id that does not exist, with the fingerprint of nothing on the body.
    let mut ghost = MeshEntityRef::new(f.mesh(f.boxb), f.group(f.boxb, "XMin")).unwrap();
    ghost.group = FaceGroupId(999);
    ghost.fingerprint.centroid = Point3::new(500.0, 500.0, 500.0);
    // A renumbered group: id gone, fingerprint still matches XMax (resolved, with a warning).
    let mut renumbered = MeshEntityRef::new(f.mesh(f.boxb), f.group(f.boxb, "XMax")).unwrap();
    renumbered.group = FaceGroupId(998);

    let mut c = LoadCaseDef::new("LC");
    c.constraints.push(fixed(
        "Mixed",
        vec![
            f.gref(f.boxb, "XMin"),
            SimRef::MeshGroup {
                body: f.boxb,
                group: ghost,
            },
        ],
    ));
    c.constraints
        .push(fixed("Gone body", vec![SimRef::Body(missing)]));
    c.constraints
        .push(fixed("Outside", vec![f.gref(f.outside, "XMin")]));
    c.constraints.push(fixed("Nothing", Vec::new()));
    c.loads.push(force(
        "Sketchy",
        vec![SimRef::Solid(EntityRef::SketchPoint {
            sketch: SketchId(FeatureId(5)),
            point: amg_doc::stub::SketchEntityKey(1),
        })],
        1.0,
        Vec3::X,
    ));
    c.loads.push(BcDef::new(
        "Far point",
        vec![SimRef::Point(Point3::new(0.0, 0.0, 500.0))],
        Load::Moment {
            target: Target::unresolved(),
            moment: Vec3::Z,
        },
    ));
    c.loads.push(force(
        "Renumbered",
        vec![SimRef::MeshGroup {
            body: f.boxb,
            group: renumbered,
        }],
        5.0,
        Vec3::X,
    ));
    let (case, diags) = resolve_load_case(&c, &g, f.doc.design(), f.eval());
    assert_eq!(
        codes_of(&diags),
        vec![
            (codes::UNRESOLVED_TARGET, "LC / Mixed"),
            (codes::UNRESOLVED_TARGET, "LC / Gone body"),
            (codes::TARGET_OUTSIDE_STUDY, "LC / Outside"),
            (codes::EMPTY_TARGET, "LC / Nothing"),
            (codes::UNSUPPORTED_TARGET, "LC / Sketchy"),
            (codes::UNRESOLVED_TARGET, "LC / Far point"),
            (codes::WEAK_TARGET, "LC / Renumbered"),
        ],
        "{diags:#?}"
    );
    let severities: Vec<Severity> = diags.iter().map(|d| d.severity).collect();
    assert_eq!(
        severities,
        [
            [Severity::Error; 6].as_slice(),
            [Severity::Warning].as_slice()
        ]
        .concat()
    );
    assert!(
        diags[0].message.contains("face group 999"),
        "{}",
        diags[0].message
    );
    // Every active item is kept, in order; what resolved is used.
    assert_eq!(case.constraints.len(), 4);
    assert_eq!(case.loads.len(), 3);
    assert_eq!(
        case.constraints[0].target(),
        &Target::Faces(vec![f.face(&g, f.boxb, "XMin")])
    );
    assert!(case.constraints[1..].iter().all(|c| c.target().is_empty()));
    assert!(case.loads[0].target().unwrap().is_empty());
    assert!(case.loads[1].target().unwrap().is_empty());
    assert_eq!(
        case.loads[2].target().unwrap(),
        &Target::Faces(vec![f.face(&g, f.boxb, "XMax")])
    );
}

#[test]
fn resolve_cost_is_small() {
    // Busy-feedback check: resolution of a large case is far below 100 ms, so the UI may run it
    // for glyphs; geometry building is the slow part and takes a JobCtx (runs in a job).
    let f = MeshFixture::new();
    let t0 = Instant::now();
    let g = f.geometry();
    let t_geometry = t0.elapsed();
    let mut c = LoadCaseDef::new("Big");
    let names = ["XMin", "XMax", "YMin", "YMax", "ZMin", "ZMax"];
    for i in 0..500 {
        c.constraints.push(fixed(
            &format!("F{i}"),
            vec![f.gref(f.boxb, names[i % 6]), f.gref(f.lb, "Base")],
        ));
        c.loads.push(pressure(
            &format!("P{i}"),
            vec![f.gref(f.tube, "ZMax")],
            1.0,
        ));
    }
    let t0 = Instant::now();
    let (case, diags) = resolve_load_case(&c, &g, f.doc.design(), f.eval());
    let t_resolve = t0.elapsed();
    let t0 = Instant::now();
    let tris: usize = case
        .constraints
        .iter()
        .map(|c| target_triangles(&g, c.target()).len())
        .sum();
    let t_tris = t0.elapsed();
    eprintln!(
        "FEM-13 cost: study_geometry {:.2} ms ({} tris), resolve 1000 BCs {:.2} ms, \
         target_triangles x500 {:.2} ms ({tris} tris)",
        t_geometry.as_secs_f64() * 1e3,
        g.input.triangle_count(),
        t_resolve.as_secs_f64() * 1e3,
        t_tris.as_secs_f64() * 1e3,
    );
    assert!(diags.is_empty());
    assert!(t_resolve.as_millis() < 100, "{t_resolve:?}");
}

// ---- Done-when 3: target_triangles (mesh fixtures) -------------------------------------------

#[test]
fn mesh_face_targets_have_the_face_area() {
    let f = MeshFixture::new();
    let g = f.geometry();
    let [x, y, z] = BOX;
    let face = |b, n| Target::Faces(vec![f.face(&g, b, n)]);
    for (name, want) in [
        ("XMin", y * z),
        ("XMax", y * z),
        ("YMin", x * z),
        ("ZMax", x * y),
    ] {
        let a = area(&target_triangles(&g, &face(f.boxb, name)));
        assert!((a - want).abs() <= 1e-12 * want, "{name}: {a} vs {want}");
    }
    // Mesh faces are exact: the target area is the group's own area.
    for name in ["Outer", "Inner", "ZMin", "ZMax"] {
        let m = f.mesh(f.tube);
        let gid = f.group(f.tube, name);
        let want: f64 = m
            .groups
            .faces_of(gid)
            .map(|fc| {
                let [a, b, c] = m.tris[fc.0 as usize].map(|v| m.positions[v as usize]);
                0.5 * (b - a).cross(c - a).length() // tube sits at x = 60; translation-free
            })
            .sum();
        let a = area(&target_triangles(&g, &face(f.tube, name)));
        assert!((a - want).abs() <= 1e-12 * want, "{name}: {a} vs {want}");
    }
    // L-bracket top: 30 × 5 + 5 × 20.
    let a = area(&target_triangles(&g, &face(f.lb, "ZMax")));
    assert!((a - 250.0).abs() < 1e-12);
    // Whole bodies: the closed surface.
    let a = area(&target_triangles(&g, &Target::Bodies(vec![BodyIx(0)])));
    assert!((a - 2.0 * (x * y + y * z + x * z)).abs() < 1e-9);
    // An edge between two patches: degenerate triangles along the shared segments.
    let (ix, xmin) = f.face(&g, f.boxb, "XMin");
    let (_, zmax) = f.face(&g, f.boxb, "ZMax");
    let edge = target_triangles(
        &g,
        &Target::Edge {
            body: ix,
            a: xmin,
            b: zmax,
        },
    );
    assert!(!edge.is_empty());
    let len: f64 = edge
        .iter()
        .map(|t| {
            assert_eq!(t[1], t[2]);
            assert!(t[0].x.abs() < 1e-12 && (t[0].z - z).abs() < 1e-12);
            (t[1] - t[0]).length()
        })
        .sum();
    assert!((len - y).abs() < 1e-12, "{len}");
    // Edges without a shared segment, a vertex and a union.
    let none = Target::Edge {
        body: ix,
        a: xmin,
        b: f.face(&g, f.boxb, "XMax").1,
    };
    assert!(target_triangles(&g, &none).is_empty());
    let p = Point3::new(1.0, 2.0, 3.0);
    let v = Target::Vertex { body: ix, at: p };
    assert_eq!(target_triangles(&g, &v), vec![[p, p, p]]);
    let u = Target::union([face(f.boxb, "XMin"), v]);
    assert_eq!(target_triangles(&g, &u).len(), 2 + 1);
    // A hand-built nested union is covered too.
    let nested = Target::Union(vec![u.clone(), face(f.boxb, "XMax")]);
    assert_eq!(target_triangles(&g, &nested).len(), 2 + 1 + 2);
}

// ---- Done-when 4: GEN-05-style voxel boundary cells, using only the load-case API ------------

/// A voxel grid: cell (i, j, k) covers `origin + h·[i, i+1) × …`.
struct Grid {
    origin: Point3,
    h: f64,
    dims: [usize; 3],
}

impl Grid {
    fn cell(&self, p: Point3) -> [usize; 3] {
        let q = (p - self.origin) / self.h;
        let c = |v: f64, n: usize| (v.floor().max(0.0) as usize).min(n - 1);
        [
            c(q.x, self.dims[0]),
            c(q.y, self.dims[1]),
            c(q.z, self.dims[2]),
        ]
    }

    fn centre(&self, c: [usize; 3]) -> Point3 {
        self.origin + (Vec3::new(c[0] as f64, c[1] as f64, c[2] as f64) + 0.5) * self.h
    }
}

/// Boundary cells of a target with the share of the target's measure (area; length for edges;
/// 1 for vertices) in each: samples spaced at most h/4 on every triangle.
fn boundary_cells(grid: &Grid, tris: &[[Point3; 3]]) -> BTreeMap<[usize; 3], f64> {
    let mut out = BTreeMap::new();
    for t in tris {
        let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
        let a = 0.5 * e1.cross(e2).length();
        let len = e1.length().max(e2.length()).max((t[2] - t[1]).length());
        let k = ((len / (grid.h / 4.0)).ceil() as usize).max(1);
        if a > 0.0 {
            // k² equal sub-triangles, sampled at their centroids.
            let w = a / (k * k) as f64;
            for i in 0..k {
                for j in 0..k - i {
                    let mut pts = vec![((i as f64 + 1.0 / 3.0), (j as f64 + 1.0 / 3.0))];
                    if i + j + 1 < k {
                        pts.push((i as f64 + 2.0 / 3.0, j as f64 + 2.0 / 3.0));
                    }
                    for (u, v) in pts {
                        let p = t[0] + e1 * (u / k as f64) + e2 * (v / k as f64);
                        *out.entry(grid.cell(p)).or_insert(0.0) += w;
                    }
                }
            }
        } else if len > 0.0 {
            // A segment [p, q, q].
            let w = len / k as f64;
            for i in 0..k {
                let p = t[0] + e1 * ((i as f64 + 0.5) / k as f64);
                *out.entry(grid.cell(p)).or_insert(0.0) += w;
            }
        } else {
            *out.entry(grid.cell(t[0])).or_insert(0.0) += 1.0;
        }
    }
    out
}

#[test]
fn gen05_style_voxel_mapping_uses_only_the_load_case_api() {
    // What S14 GEN-15 does with an S13 load case: document case → `resolve_load_case` →
    // `target_triangles` per item → voxel boundary cells and nodal loads. Only `amg_fem::model`
    // types are touched (no tet mesh, no surface input).
    let f = MeshFixture::new();
    let g = f.geometry();
    let mut c = LoadCaseDef::new("Voxel");
    c.constraints
        .push(fixed("Fixed", vec![f.gref(f.boxb, "XMin")]));
    c.constraints
        .push(pin("Pin", vec![f.gref(f.tube, "Inner")]));
    c.loads.push(force(
        "Force",
        vec![f.gref(f.boxb, "XMax")],
        100.0,
        Vec3::NEG_Z,
    ));
    c.loads
        .push(pressure("Pressure", vec![f.gref(f.boxb, "ZMax")], 2.0));
    c.loads.push(gravity());
    let (case, diags) = resolve_load_case(&c, &g, f.doc.design(), f.eval());
    assert!(diags.is_empty(), "{diags:?}");

    // Box grid: 1 mm cells over 40 × 20 × 10.
    let grid = Grid {
        origin: Point3::ZERO,
        h: 1.0,
        dims: [40, 20, 10],
    };
    let in_box = |t: &Target| t.bodies() == vec![BodyIx(0)];
    let mut fixed_cells = BTreeSet::new();
    let mut loads: BTreeMap<[usize; 3], Vec3> = BTreeMap::new();
    for con in &case.constraints {
        if !in_box(con.target()) {
            continue;
        }
        fixed_cells.extend(boundary_cells(&grid, &target_triangles(&g, con.target())).into_keys());
    }
    let mut gravity_seen = false;
    for load in &case.loads {
        match load {
            Load::Force {
                target,
                total,
                dir: Direction::Vector(d),
            } => {
                let cells = boundary_cells(&grid, &target_triangles(&g, target));
                let a: f64 = cells.values().sum();
                for (cell, w) in cells {
                    *loads.entry(cell).or_default() += d.normalize() * (total * w / a);
                }
            }
            Load::Pressure { target, p } => {
                // Inward pressure on the top face: −Z per unit area.
                for (cell, w) in boundary_cells(&grid, &target_triangles(&g, target)) {
                    *loads.entry(cell).or_default() += Vec3::NEG_Z * (p * w);
                }
            }
            Load::Gravity { .. } => gravity_seen = true,
            other => panic!("unexpected {other:?}"),
        }
    }
    assert!(gravity_seen);
    // Fixed: exactly the x = 0 layer of cells.
    let want: BTreeSet<[usize; 3]> = (0..20)
        .flat_map(|j| (0..10).map(move |k| [0, j, k]))
        .collect();
    assert_eq!(fixed_cells, want);
    // Loads: the force on the x = 39 layer, the pressure on the z = 9 layer; resultants exact.
    let resultant: Vec3 = loads.values().copied().sum();
    let want_total = 100.0 + 2.0 * BOX[0] * BOX[1];
    assert!(
        (resultant - Vec3::new(0.0, 0.0, -want_total)).length() <= 1e-9 * want_total,
        "{resultant}"
    );
    assert!(loads.keys().all(|c| c[0] == 39 || c[2] == 9));
    assert_eq!(loads.len(), 20 * 10 + 40 * 20 - 20); // the x = 39, z = 9 column counted once
    let force_only: f64 = loads
        .iter()
        .filter(|(c, _)| c[2] != 9)
        .map(|(_, f)| -f.z)
        .sum();
    assert!(force_only > 0.0 && force_only < 100.0);

    // Pin on the tube's hole: the boundary cells hug the cylinder r = 4 around x = 60.
    let tube_grid = Grid {
        origin: Point3::new(50.0, -10.0, 0.0),
        h: 1.0,
        dims: [20, 20, 20],
    };
    let pin_target = case
        .constraints
        .iter()
        .find(|c| matches!(c, Constraint::Pin { .. }))
        .unwrap()
        .target();
    let cells = boundary_cells(&tube_grid, &target_triangles(&g, pin_target));
    let half_diag = 3f64.sqrt() / 2.0;
    for cell in cells.keys() {
        let p = tube_grid.centre(*cell);
        let r = Vec3::new(p.x - 60.0, p.y, 0.0).length();
        assert!(
            (r - TUBE.1).abs() <= half_diag + 1e-9,
            "{cell:?} at r = {r}"
        );
    }
    // Every cell layer along the axis and every quadrant around it is hit.
    let layers: BTreeSet<usize> = cells.keys().map(|c| c[2]).collect();
    assert_eq!(layers.len(), 20);
    let quadrants: BTreeSet<(bool, bool)> = cells
        .keys()
        .map(|c| {
            let p = tube_grid.centre(*c);
            (p.x > 60.0, p.y > 0.0)
        })
        .collect();
    assert_eq!(quadrants.len(), 4);
    let a: f64 = cells.values().sum();
    let hole_area = area(&target_triangles(&g, pin_target));
    assert!((a - hole_area).abs() <= 1e-9 * hole_area);
}

// ---- B-rep fixtures (OCCT) -------------------------------------------------------------------

#[cfg(feature = "occt")]
mod brep {
    use super::*;
    use amg_brep::geom::{Curve3, Surface};
    use amg_brep::{BoolOp, BoolOpts, EdgeId, FaceId as BFace, Shape};
    use amg_core::Plane;
    use amg_doc::testing::brep::{PrismOp, TestBrepBox, TestBrepPrism};
    use amg_doc::{Role, TopoKind, naming};

    /// `fem13.brep_tube`: a cylinder (radius `outer`, `height`) with a coaxial through hole
    /// (radius `inner`), axis +Z at the origin. Faces named `Outer`, `Inner`, `Bottom`, `Top`.
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    struct BrepTube {
        outer: f64,
        inner: f64,
        height: f64,
    }

    impl Feature for BrepTube {
        fn inputs(&self) -> Vec<Dependency> {
            Vec::new()
        }

        fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
            let kerr = |e: amg_brep::KernelError| FeatureError::Kernel(e.to_string());
            let k = ctx.kernel();
            let tau = std::f64::consts::TAU;
            let outer = k
                .make_cylinder(&Plane::XY, self.outer, self.height, tau)
                .map_err(kerr)?;
            let below = Plane {
                origin: Point3::new(0.0, 0.0, -1.0),
                ..Plane::XY
            };
            let tool = k
                .make_cylinder(&below, self.inner, self.height + 2.0, tau)
                .map_err(kerr)?;
            let r = k
                .boolean(
                    BoolOp::Cut,
                    &[outer.shape],
                    &[tool.shape],
                    &BoolOpts::default(),
                    &JobCtx::detached(),
                )
                .map_err(kerr)?;
            let mut b = ctx.naming_builder();
            for f in r.shape.faces() {
                let role = match r.shape.surface(f) {
                    Surface::Cylinder { radius, .. }
                        if radius > 0.5 * (self.outer + self.inner) =>
                    {
                        "Outer"
                    }
                    Surface::Cylinder { .. } => "Inner",
                    Surface::Plane(_) if r.shape.bbox().max.z - face_z(&r.shape, f) < 1e-6 => "Top",
                    _ => "Bottom",
                };
                b.generated(TopoKind::Face, f.0, Role::new(role, 0), None);
            }
            let naming = b
                .finish(k, &r.shape)
                .map_err(|e| FeatureError::Kernel(format!("naming: {e}")))?;
            Ok(FeatureOutput {
                bodies: vec![BodyChange {
                    id: ctx.new_body_id(0),
                    change: BodyChangeKind::Created {
                        geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(r.shape)),
                        naming: Some(naming),
                    },
                }],
                ..FeatureOutput::default()
            })
        }
    }

    register_feature!(BrepTube, "fem13.brep_tube", version = 1);

    fn face_z(s: &Shape, f: BFace) -> f64 {
        match s.surface(f) {
            Surface::Plane(p) => p.origin.z,
            _ => f64::NAN,
        }
    }

    struct BrepFixture {
        doc: Document,
        boxb: BodyId,
        tube: BodyId,
        lb: BodyId,
    }

    fn brep_fixture() -> BrepFixture {
        amg_features::sim::link();
        amg_doc::testing::link();
        let mut d = Design::new("fem13 brep");
        let boxb = add(&mut d, FeatureBox::new(TestBrepBox { size: BOX }));
        let tube = add(
            &mut d,
            FeatureBox::new(BrepTube {
                outer: TUBE.0,
                inner: TUBE.1,
                height: TUBE.2,
            }),
        );
        let lb = add(
            &mut d,
            FeatureBox::new(TestBrepPrism {
                points: L_POLY
                    .iter()
                    .enumerate()
                    .map(|(i, p)| [i as f64 + 1.0, p[0], p[1]])
                    .collect(),
                z0: 0.0,
                height: 10.0,
                op: PrismOp::New,
                target: None,
            }),
        );
        let mut doc = Document::from_design(d);
        doc.recompute_blocking(jobs()).unwrap();
        for b in [boxb, tube, lb] {
            assert!(doc.evaluated().body(b).is_some(), "{b:?} failed to build");
        }
        BrepFixture {
            doc,
            boxb,
            tube,
            lb,
        }
    }

    impl BrepFixture {
        fn shape(&self, b: BodyId) -> &Shape {
            match &self.doc.evaluated().body(b).unwrap().geom {
                BodyGeom::Solid(s) => s.brep().unwrap(),
                _ => panic!("not a solid"),
            }
        }

        fn study(&self) -> Study {
            let mut s = Study::new("Static", StudyType::Static);
            s.bodies = vec![self.boxb, self.tube, self.lb];
            s
        }

        fn topo(&self, b: BodyId, kind: TopoKind, index: u32) -> SimRef {
            SimRef::Solid(EntityRef::Topo(
                naming::topo_ref_at(
                    &**self.doc.evaluated(),
                    naming::default_kernel(),
                    b,
                    kind,
                    index,
                )
                .expect("named"),
            ))
        }

        /// The one face for which `pick` holds.
        fn face(&self, b: BodyId, pick: impl Fn(&Shape, BFace) -> bool) -> u32 {
            let s = self.shape(b);
            let v: Vec<u32> = s.faces().filter(|&f| pick(s, f)).map(|f| f.0).collect();
            assert_eq!(v.len(), 1, "{v:?}");
            v[0]
        }

        /// The one edge between faces `a` and `c` (or of the single face `a` if `a == c`).
        fn edge(&self, b: BodyId, a: u32, c: u32) -> u32 {
            let s = self.shape(b);
            let v: Vec<u32> = s
                .edges()
                .filter(|&e| {
                    let mut f: Vec<u32> = s.edge_faces(e).iter().map(|f| f.0).collect();
                    f.sort_unstable();
                    f.dedup();
                    f == if a == c {
                        vec![a]
                    } else {
                        vec![a.min(c), a.max(c)]
                    }
                })
                .map(|e| e.0)
                .collect();
            assert_eq!(v.len(), 1, "{v:?}");
            v[0]
        }
    }

    /// Outward normal of a planar face.
    fn plane_normal(s: &Shape, f: BFace) -> Option<Vec3> {
        match s.surface(f) {
            Surface::Plane(p) => Some(if s.face_reversed(f) {
                -p.normal.get()
            } else {
                p.normal.get()
            }),
            _ => None,
        }
    }

    fn facing(n: Vec3) -> impl Fn(&Shape, BFace) -> bool {
        move |s, f| plane_normal(s, f).is_some_and(|m| m.dot(n) > 1.0 - 1e-9)
    }

    fn cylinder_of(r: f64) -> impl Fn(&Shape, BFace) -> bool {
        move |s, f| matches!(s.surface(f), Surface::Cylinder { radius, .. } if (radius - r).abs() < 1e-9)
    }

    #[test]
    fn brep_fixtures_resolve_to_expected_targets() {
        let f = brep_fixture();
        let t0 = Instant::now();
        let g = study_geometry(&f.study(), f.doc.design(), f.doc.evaluated(), &ctx()).unwrap();
        eprintln!(
            "FEM-13 cost: B-rep study_geometry {:.1} ms, {} tris",
            t0.elapsed().as_secs_f64() * 1e3,
            g.input.triangle_count()
        );
        let patch = |b, face| {
            (
                g.ix_of(b).unwrap(),
                g.patch(b, PatchKey::BrepFace(face)).unwrap(),
            )
        };

        let xmin = f.face(f.boxb, facing(Vec3::NEG_X));
        let zmax = f.face(f.boxb, facing(Vec3::Z));
        let xmax = f.face(f.boxb, facing(Vec3::X));
        let box_edge = f.edge(f.boxb, xmin, zmax);
        let corner = f
            .shape(f.boxb)
            .vertices()
            .find(|v| f.shape(f.boxb).vertex_point(*v).length() < 1e-9)
            .unwrap()
            .0;
        let inner = f.face(f.tube, cylinder_of(TUBE.1));
        let outer = f.face(f.tube, cylinder_of(TUBE.0));
        let top = f.face(f.tube, facing(Vec3::Z));
        let rim = f.edge(f.tube, outer, top);
        let seam = f.edge(f.tube, inner, inner);
        let l_inner_x = f.face(f.lb, |s, fc| {
            facing(Vec3::X)(s, fc)
                && matches!(s.surface(fc), Surface::Plane(p) if (p.origin.x - 5.0).abs() < 1e-9)
        });
        let l_inner_y = f.face(f.lb, |s, fc| {
            facing(Vec3::Y)(s, fc)
                && matches!(s.surface(fc), Surface::Plane(p) if (p.origin.y - 5.0).abs() < 1e-9)
        });

        let mut c = LoadCaseDef::new("LC");
        c.constraints.push(fixed(
            "Fixed face",
            vec![f.topo(f.boxb, TopoKind::Face, xmin)],
        ));
        c.constraints.push(fixed(
            "Fixed edge",
            vec![f.topo(f.boxb, TopoKind::Edge, box_edge)],
        ));
        c.constraints
            .push(pin("Pin", vec![f.topo(f.tube, TopoKind::Face, inner)]));
        c.constraints.push(fixed(
            "Corner",
            vec![
                f.topo(f.lb, TopoKind::Face, l_inner_y),
                f.topo(f.lb, TopoKind::Face, l_inner_x),
                f.topo(f.boxb, TopoKind::Vertex, corner),
                f.topo(f.tube, TopoKind::Edge, rim),
            ],
        ));
        c.loads.push(force(
            "Force",
            vec![f.topo(f.boxb, TopoKind::Face, xmax)],
            100.0,
            Vec3::NEG_Z,
        ));
        c.loads.push(force(
            "Seam",
            vec![f.topo(f.tube, TopoKind::Edge, seam)],
            1.0,
            Vec3::X,
        ));
        // A name that does not exist on the box (taken from the tube): not found.
        let SimRef::Solid(EntityRef::Topo(mut foreign)) = f.topo(f.tube, TopoKind::Face, inner)
        else {
            unreachable!()
        };
        foreign.body = f.boxb;
        foreign.fingerprint = None;
        c.loads.push(pressure(
            "Foreign",
            vec![SimRef::Solid(EntityRef::Topo(foreign))],
            1.0,
        ));

        let (case, diags) = resolve_load_case(&c, &g, f.doc.design(), f.doc.evaluated());
        assert_eq!(
            codes_of(&diags),
            vec![
                (codes::UNSUPPORTED_TARGET, "LC / Seam"),
                (codes::UNRESOLVED_TARGET, "LC / Foreign"),
            ],
            "{diags:#?}"
        );
        let edge = |b, a: u32, c: u32| {
            let (ix, pa) = patch(b, a);
            let (_, pc) = patch(b, c);
            Target::Edge {
                body: ix,
                a: pa.min(pc),
                b: pa.max(pc),
            }
        };
        assert_eq!(
            case.constraints[0].target(),
            &Target::Faces(vec![patch(f.boxb, xmin)])
        );
        assert_eq!(case.constraints[1].target(), &edge(f.boxb, xmin, zmax));
        assert_eq!(
            case.constraints[2].target(),
            &Target::Faces(vec![patch(f.tube, inner)])
        );
        let mut l_faces = vec![patch(f.lb, l_inner_x), patch(f.lb, l_inner_y)];
        l_faces.sort();
        assert_eq!(
            case.constraints[3].target(),
            &Target::Union(vec![
                Target::Faces(l_faces),
                edge(f.tube, outer, top),
                Target::Vertex {
                    body: g.ix_of(f.boxb).unwrap(),
                    at: Point3::ZERO,
                },
            ])
        );
        assert_eq!(
            case.loads[0].target().unwrap(),
            &Target::Faces(vec![patch(f.boxb, xmax)])
        );
        assert!(case.loads[1].target().unwrap().is_empty());
        assert!(case.loads[2].target().unwrap().is_empty());

        // PatchInfo of the hole (FEM-03 Done-when 4 checks the angle to 1e-6 rad).
        match g.target_patch_info(case.constraints[2].target()) {
            Some(amg_fem::mesh::PatchInfo::Cylinder { axis, radius, .. }) => {
                assert!((radius - TUBE.1).abs() < 1e-12);
                assert!(axis.cross(Vec3::Z).length() < 1e-6);
            }
            other => panic!("{other:?}"),
        }
        assert!(matches!(
            g.target_patch_info(case.constraints[0].target()),
            Some(amg_fem::mesh::PatchInfo::Plane { normal, .. }) if normal.dot(Vec3::NEG_X) > 1.0 - 1e-12
        ));

        // The box edge as segments: x = 0, z = 10, total length 20.
        let segs = target_triangles(&g, case.constraints[1].target());
        let len: f64 = segs.iter().map(|t| (t[1] - t[0]).length()).sum();
        assert!((len - BOX[1]).abs() < 1e-9, "{len}");
        assert!(
            segs.iter()
                .all(|t| t[0].x.abs() < 1e-9 && (t[0].z - BOX[2]).abs() < 1e-9)
        );
    }

    #[test]
    fn deleted_face_gives_a_diagnostic() {
        amg_features::sim::link();
        amg_doc::testing::link();
        let mut d = Design::new("fem13 delete");
        let boxb = add(&mut d, FeatureBox::new(TestBrepBox { size: BOX }));
        let mut doc = Document::from_design(d);
        doc.recompute_blocking(jobs()).unwrap();
        let s = match &doc.evaluated().body(boxb).unwrap().geom {
            BodyGeom::Solid(s) => s.brep().unwrap().clone(),
            _ => unreachable!(),
        };
        let xmax = s.faces().find(|&fc| facing(Vec3::X)(&s, fc)).unwrap();
        let r = naming::topo_ref_at(
            &**doc.evaluated(),
            naming::default_kernel(),
            boxb,
            TopoKind::Face,
            xmax.0,
        )
        .unwrap();
        // Cut away the whole x > 30 end: the XMax face is gone.
        let cut = TestBrepPrism {
            points: vec![
                [1.0, 30.0, -5.0],
                [2.0, 50.0, -5.0],
                [3.0, 50.0, 25.0],
                [4.0, 30.0, 25.0],
            ],
            z0: -5.0,
            height: 20.0,
            op: PrismOp::Cut,
            target: Some(boxb),
        };
        let root = doc.design().root();
        let mut d = doc.design().clone();
        d.add_feature(None, FeatureBox::new(cut), root, None)
            .unwrap();
        let mut doc = Document::from_design(d);
        doc.recompute_blocking(jobs()).unwrap();
        let mut study = Study::new("S", StudyType::Static);
        study.bodies = vec![boxb];
        let g = study_geometry(&study, doc.design(), doc.evaluated(), &ctx()).unwrap();
        let mut c = LoadCaseDef::new("LC");
        c.constraints
            .push(fixed("Fixed end", vec![SimRef::Solid(EntityRef::Topo(r))]));
        let (case, diags) = resolve_load_case(&c, &g, doc.design(), doc.evaluated());
        eprintln!("deleted face: {diags:#?}");
        assert_eq!(diags.len(), 1, "{diags:#?}");
        assert_eq!(diags[0].target.as_deref(), Some("LC / Fixed end"));
        assert!(
            diags[0].code == codes::UNRESOLVED_TARGET || diags[0].code == codes::WEAK_TARGET,
            "{diags:#?}"
        );
        if diags[0].code == codes::UNRESOLVED_TARGET {
            assert!(case.constraints[0].target().is_empty());
        }
    }

    /// Exact area lost by inscribing a full circle of radius `rho` with chords of sagitta at
    /// most `delta` (the planar-face part of the tessellation bound).
    fn circle_loss(rho: f64, delta: f64) -> f64 {
        if delta >= rho {
            return std::f64::consts::PI * rho * rho;
        }
        let alpha = (1.0 - delta / rho).acos();
        std::f64::consts::PI * rho * rho * (1.0 - (2.0 * alpha).sin() / (2.0 * alpha))
    }

    #[test]
    fn brep_face_targets_have_the_face_area_within_the_tessellation_bound() {
        let f = brep_fixture();
        let g = study_geometry(&f.study(), f.doc.design(), f.doc.evaluated(), &ctx()).unwrap();
        let mut worst: f64 = 0.0;
        for b in [f.boxb, f.tube, f.lb] {
            let s = f.shape(b);
            let delta = g.deflection.iter().find(|(id, _)| *id == b).unwrap().1;
            for face in s.faces() {
                let p = g.patch(b, PatchKey::BrepFace(face.0)).unwrap();
                let t = Target::Faces(vec![(g.ix_of(b).unwrap(), p)]);
                let a = area(&target_triangles(&g, &t));
                let exact = s.face_area(face);
                let bound = match s.surface(face) {
                    Surface::Plane(_) => s
                        .face_edges(face)
                        .iter()
                        .map(|e: &EdgeId| match s.curve(*e) {
                            Some((Curve3::Circle { radius, .. }, ..)) => circle_loss(radius, delta),
                            _ => 0.0,
                        })
                        .sum::<f64>(),
                    Surface::Cylinder { radius, .. } => {
                        let alpha = (1.0 - delta / radius).acos();
                        exact * (1.0 - alpha.sin() / alpha)
                    }
                    other => panic!("unexpected surface {:?}", other.class()),
                } + 1e-9 * exact;
                let err = (a - exact).abs();
                worst = worst.max(err / exact);
                assert!(
                    err <= bound,
                    "{b:?} face {}: tess {a} exact {exact} err {err:e} bound {bound:e}",
                    face.0
                );
                assert!(err <= 5e-3 * exact, "FEM-03's 0.5 %");
            }
        }
        eprintln!("FEM-13: worst relative face-area error {worst:e}");
    }
}
