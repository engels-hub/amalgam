//! Study geometry (FEM-13): document bodies as an analysis surface with patch ids, and the
//! world-space triangles of a resolved [`Target`].
//!
//! [`StudyGeometry::build`] turns study bodies into an [`amg_fem::mesh::SurfaceInput`]:
//! - a **solid** body is tessellated (BREP-08) and welded; B-rep face `i` becomes one patch
//!   ([`PatchKey::BrepFace`]`(i)`), its [`PatchInfo`] read from the face's surface (plane,
//!   cylinder; spheres and tori as `Curved`);
//! - a **mesh** body keeps its triangles; each face group with faces becomes one patch
//!   ([`PatchKey::MeshGroup`]`(id)`), its [`PatchInfo`] from the group's fitted primitive.
//!
//! Patch ids are numbered across the whole model in body order, then face index or group id,
//! so equal inputs give equal ids. Everything is in the world frame of the body's first
//! placement (a body with several placements gets an `Info` diagnostic; analysing every
//! instance is FEM-03's).
//!
//! FEM-03 adds the exact-surface projector (BREP-09) and the mapping of targets onto tet
//! meshes; until then [`StudyGeometry::projector`] projects onto the patch's own triangles.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use amg_core::intersect::point_triangle_closest;
use amg_core::{Point3, Transform, Triangle3, Vec3};
use amg_doc::{BodyGeom, BodyId, Design, Evaluated};
use amg_fem::mesh::{PatchInfo, SurfaceBody, SurfaceInput, SurfaceProjector};
use amg_fem::model::Target;
use amg_fem::{BodyIx, FemDiagnostic, PatchId, Severity};
use amg_jobs::JobCtx;
use amg_mesh::{FaceId as MeshFaceId, IndexedMesh, Primitive};

use super::{SimError, Study, codes};

/// Which document entity a patch stands for, within its body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PatchKey {
    /// B-rep face index of a solid body (`amg_brep::FaceId`).
    BrepFace(u32),
    /// Face group id of a mesh body (`amg_mesh::FaceGroupId`).
    MeshGroup(u32),
}

/// How solids are tessellated for the analysis surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeometryOptions {
    /// Chordal deflection as a fraction of the body's bounding-box diagonal.
    pub deflection: f64,
    /// Upper clamp of the chordal deflection, mm.
    pub max_deflection: f64,
    /// Angular deflection, rad.
    pub angular: f64,
}

impl Default for GeometryOptions {
    /// 0.05 % of the diagonal, at most 0.1 mm, 0.3 rad: curved faces within about 0.3 % of
    /// their area (a 4 mm hole in a 35 mm part: 0.03 %), well inside FEM-03's 0.5 %.
    fn default() -> Self {
        GeometryOptions {
            deflection: 5.0e-4,
            max_deflection: 0.1,
            angular: 0.3,
        }
    }
}

/// Study bodies as an analysis surface with patch ids (shared with S14 for voxel BCs).
pub struct StudyGeometry {
    /// One closed surface per body, world frame, a patch per triangle.
    pub input: Arc<SurfaceInput>,
    /// Study body → analysis body, in `BodyIx` order.
    pub body_ix: Vec<(BodyId, BodyIx)>,
    /// Document entity → patch.
    pub patch_of: BTreeMap<(BodyId, PatchKey), PatchId>,
    /// Exact-surface projection for mid-node snapping (FEM-14). FEM-13: onto the patch's
    /// triangles; FEM-03 swaps in BREP-09 for solids.
    pub projector: Arc<dyn SurfaceProjector>,
    /// Per body the geometry key (`Evaluated::body_key`, else a hash of the surface), for the
    /// mesh cache (FEM-14).
    pub geometry_keys: Vec<(BodyId, [u8; 32])>,
    /// Per body the placement used (body space → world).
    pub placement: Vec<(BodyId, Transform)>,
    /// Per solid body the absolute chordal deflection of its tessellation, mm (the area
    /// bound of a curved face follows from it, see `target_triangles`).
    pub deflection: Vec<(BodyId, f64)>,
    /// Findings while building (bodies with several placements).
    pub diagnostics: Vec<FemDiagnostic>,
}

impl std::fmt::Debug for StudyGeometry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StudyGeometry")
            .field("bodies", &self.body_ix)
            .field("patches", &self.patch_of.len())
            .field("triangles", &self.input.triangle_count())
            .field("deflection", &self.deflection)
            .field("diagnostics", &self.diagnostics)
            .finish_non_exhaustive()
    }
}

impl StudyGeometry {
    /// The analysis surface of `bodies` (in this order, duplicates dropped).
    ///
    /// # Errors
    /// [`SimError::NoBodies`] for an empty list; [`SimError::Geometry`] for a body that does
    /// not exist, is not a solid or mesh body, has no B-rep geometry or fails to tessellate;
    /// [`SimError::Cancelled`].
    pub fn build(
        bodies: &[BodyId],
        e: &Evaluated,
        opts: &GeometryOptions,
        ctx: &JobCtx,
    ) -> Result<StudyGeometry, SimError> {
        let mut seen = BTreeSet::new();
        let bodies: Vec<BodyId> = bodies.iter().copied().filter(|b| seen.insert(*b)).collect();
        if bodies.is_empty() {
            return Err(SimError::NoBodies);
        }
        let mut g = StudyGeometry {
            input: Arc::new(SurfaceInput::default()),
            body_ix: Vec::with_capacity(bodies.len()),
            patch_of: BTreeMap::new(),
            projector: Arc::new(NoProjection),
            geometry_keys: Vec::with_capacity(bodies.len()),
            placement: Vec::with_capacity(bodies.len()),
            deflection: Vec::new(),
            diagnostics: Vec::new(),
        };
        let mut input = SurfaceInput::default();
        let mut next_patch = 0u32;
        let n = bodies.len() as f32;
        for (i, &b) in bodies.iter().enumerate() {
            ctx.checkpoint().map_err(|_| SimError::Cancelled)?;
            let sub = ctx.sub(i as f32 / n, (i + 1) as f32 / n);
            let ix = BodyIx(u16::try_from(i).map_err(|_| {
                SimError::Geometry(b, "a study holds at most 65 536 bodies".to_owned())
            })?);
            let eb = e
                .body(b)
                .ok_or_else(|| SimError::Geometry(b, "the body does not exist".to_owned()))?;
            let instances = e.instances(b);
            let world = instances.first().map_or(Transform::IDENTITY, |i| i.world);
            if instances.len() > 1 {
                g.diagnostics.push(FemDiagnostic::new(
                    Severity::Info,
                    codes::MULTIPLE_PLACEMENTS,
                    format!(
                        "body {}.{} has {} placements; the study uses the first",
                        b.origin.0,
                        b.slot,
                        instances.len()
                    ),
                ));
            }
            let mut surface = match &eb.geom {
                BodyGeom::Solid(shape) => {
                    let brep = shape.brep().ok_or_else(|| {
                        SimError::Geometry(b, "the solid has no B-rep geometry".to_owned())
                    })?;
                    let (s, deflection) = solid_surface(b, brep, opts, &sub)?;
                    g.deflection.push((b, deflection));
                    s
                }
                BodyGeom::Mesh(m) => mesh_surface(m),
                BodyGeom::Implicit(_) | BodyGeom::Form(_) => {
                    return Err(SimError::Geometry(
                        b,
                        "only solid and mesh bodies can be analysed".to_owned(),
                    ));
                }
            };
            // Body-local keys → model-wide patch ids, in key order.
            let mut ids = BTreeMap::new();
            for key in surface.keys.iter().copied() {
                ids.insert(key, PatchId(next_patch));
                g.patch_of.insert((b, key), PatchId(next_patch));
                next_patch = next_patch.checked_add(1).ok_or_else(|| {
                    SimError::Geometry(b, "too many patches in the study".to_owned())
                })?;
            }
            let patch: Vec<PatchId> = surface.tri_key.iter().map(|k| ids[k]).collect();
            let patch_info = std::mem::take(&mut surface.info)
                .into_iter()
                .map(|(k, info)| (ids[&k], transform_info(&info, &world)))
                .collect();
            let positions: Vec<Point3> = surface
                .positions
                .iter()
                .map(|p| world.transform_point3(*p))
                .collect();
            let key = e
                .body_key(b)
                .map_or_else(|| surface_hash(&positions, &surface.tris), |k| k.0);
            input.bodies.push(SurfaceBody {
                body: ix,
                positions,
                tris: surface.tris,
                patch,
                patch_info,
            });
            g.body_ix.push((b, ix));
            g.geometry_keys.push((b, key));
            g.placement.push((b, world));
            sub.progress(1.0);
        }
        let input = Arc::new(input);
        g.projector = Arc::new(TriangleProjector {
            input: Arc::clone(&input),
        });
        g.input = input;
        Ok(g)
    }

    /// The analysis body of a study body.
    pub fn ix_of(&self, b: BodyId) -> Option<BodyIx> {
        self.body_ix
            .iter()
            .find(|(id, _)| *id == b)
            .map(|(_, ix)| *ix)
    }

    /// The study body of an analysis body.
    pub fn body_of(&self, ix: BodyIx) -> Option<BodyId> {
        self.body_ix
            .iter()
            .find(|(_, i)| *i == ix)
            .map(|(id, _)| *id)
    }

    /// The patch of a document entity.
    pub fn patch(&self, b: BodyId, key: PatchKey) -> Option<PatchId> {
        self.patch_of.get(&(b, key)).copied()
    }

    /// The document entity of a patch.
    pub fn key_of(&self, patch: PatchId) -> Option<(BodyId, PatchKey)> {
        self.patch_of
            .iter()
            .find(|(_, p)| **p == patch)
            .map(|(k, _)| *k)
    }

    /// The surface kind of a patch.
    pub fn patch_info(&self, ix: BodyIx, patch: PatchId) -> Option<&PatchInfo> {
        self.input.body(ix)?.patch_info.get(&patch)
    }

    /// The common surface kind of the faces of `t` (pins and bearings need a cylinder,
    /// symmetry a plane; S14 GEN-15 reads cylinder axes here): `Some` if `t` names faces and
    /// all of them lie on one plane or one cylinder (within 1e-9 relative), else `None`.
    pub fn target_patch_info(&self, t: &Target) -> Option<PatchInfo> {
        let mut faces = Vec::new();
        for m in t.members() {
            match m {
                Target::Faces(f) => faces.extend(f.iter().copied()),
                _ => return None,
            }
        }
        let mut infos = faces.iter().map(|(ix, p)| self.patch_info(*ix, *p));
        let first = infos.next()??.clone();
        for info in infos {
            if !same_surface(&first, info?) {
                return None;
            }
        }
        Some(first)
    }
}

/// The analysis surface of `s`'s bodies ([`Study::study_bodies`]) with the default options.
///
/// # Errors
/// As [`StudyGeometry::build`].
pub fn study_geometry(
    s: &Study,
    d: &Design,
    e: &Evaluated,
    ctx: &JobCtx,
) -> Result<StudyGeometry, SimError> {
    StudyGeometry::build(&s.study_bodies(d, e), e, &GeometryOptions::default(), ctx)
}

/// World-space triangles of a resolved target (S14 voxel mapping, UI glyphs, area checks).
///
/// - faces: the triangles of each patch, in target order;
/// - bodies: every triangle of each body;
/// - an edge between patches `a` and `b`: one degenerate triangle `[p, q, q]` per segment the
///   two patches share (nothing for `a == b`, which the resolver never produces);
/// - a vertex: one degenerate triangle `[p, p, p]`;
/// - a union: its members' triangles in order.
///
/// Unknown bodies and patches contribute nothing. The face area of a solid is within the
/// tessellation bound of the B-rep face (`StudyGeometry::deflection`): exact for planes, and
/// for a cylinder of radius `r` within `1 − sin α / α` (relative, `cos α = 1 − δ/r`).
pub fn target_triangles(g: &StudyGeometry, t: &Target) -> Vec<[Point3; 3]> {
    let mut out = Vec::new();
    for m in t.members() {
        match m {
            Target::Faces(faces) => {
                for (ix, p) in faces {
                    if let Some(s) = g.input.body(*ix) {
                        out.extend(s.patch_triangles(*p).map(|t| s.triangle(t)));
                    }
                }
            }
            Target::Bodies(bodies) => {
                for ix in bodies {
                    if let Some(s) = g.input.body(*ix) {
                        out.extend((0..s.tris.len()).map(|t| s.triangle(t)));
                    }
                }
            }
            Target::Edge { body, a, b } => {
                if let Some(s) = g.input.body(*body) {
                    out.extend(
                        shared_segments(s, *a, *b)
                            .into_iter()
                            .map(|(p, q)| [p, q, q]),
                    );
                }
            }
            Target::Vertex { at, .. } => out.push([*at, *at, *at]),
            // Only a hand-built, non-canonical union nests; cover it all the same.
            Target::Union(_) => out.extend(target_triangles(g, m)),
        }
    }
    out
}

/// Segments shared by a triangle of patch `a` and a triangle of patch `b` (welded vertices),
/// in the order of `a`'s triangles.
pub(crate) fn shared_segments(s: &SurfaceBody, a: PatchId, b: PatchId) -> Vec<(Point3, Point3)> {
    if a == b {
        return Vec::new();
    }
    let edge = |u: u32, v: u32| (u.min(v), u.max(v));
    let in_b: BTreeSet<(u32, u32)> = s
        .patch_triangles(b)
        .flat_map(|t| {
            let [x, y, z] = s.tris[t];
            [edge(x, y), edge(y, z), edge(z, x)]
        })
        .collect();
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for t in s.patch_triangles(a) {
        let [x, y, z] = s.tris[t];
        for (u, v) in [(x, y), (y, z), (z, x)] {
            let e = edge(u, v);
            if in_b.contains(&e) && seen.insert(e) {
                out.push((s.positions[u as usize], s.positions[v as usize]));
            }
        }
    }
    out
}

// ---- building ------------------------------------------------------------------------------

/// A body's surface in body space with body-local patch keys.
struct LocalSurface {
    positions: Vec<Point3>,
    tris: Vec<[u32; 3]>,
    tri_key: Vec<PatchKey>,
    /// Every patch of the body (also those without triangles), ascending.
    keys: Vec<PatchKey>,
    info: BTreeMap<PatchKey, PatchInfo>,
}

fn kernel() -> &'static amg_brep::OcctKernel {
    amg_doc::naming::default_kernel()
}

fn solid_surface(
    b: BodyId,
    brep: &amg_brep::Shape,
    opts: &GeometryOptions,
    ctx: &JobCtx,
) -> Result<(LocalSurface, f64), SimError> {
    use amg_brep::BrepKernel as _;
    let diagonal = brep.bbox().size().length();
    let deflection = (opts.deflection * diagonal).min(opts.max_deflection);
    let quality = amg_brep::TessQuality {
        linear: deflection,
        angular: opts.angular,
        relative: false,
        min_size: 0.0,
        max_linear_abs: None,
    };
    let tess = kernel()
        .tessellate(brep, &quality, ctx)
        .map_err(|err| match err {
            amg_brep::KernelError::Cancelled => SimError::Cancelled,
            other => SimError::Geometry(b, format!("tessellation failed: {other}")),
        })?;
    let (positions, tris, faces) = tess.to_indexed_parts();
    let keys: Vec<PatchKey> = brep.faces().map(|f| PatchKey::BrepFace(f.0)).collect();
    let info = brep
        .faces()
        .map(|f| (PatchKey::BrepFace(f.0), brep_face_info(brep, f)))
        .collect();
    Ok((
        LocalSurface {
            positions,
            tris,
            tri_key: faces.into_iter().map(PatchKey::BrepFace).collect(),
            keys,
            info,
        },
        deflection,
    ))
}

fn brep_face_info(brep: &amg_brep::Shape, f: amg_brep::FaceId) -> PatchInfo {
    use amg_brep::geom::Surface;
    match brep.surface(f) {
        Surface::Plane(p) => {
            let n = p.normal.get();
            PatchInfo::Plane {
                origin: p.origin,
                normal: if brep.face_reversed(f) { -n } else { n },
            }
        }
        Surface::Cylinder { frame, radius } => PatchInfo::Cylinder {
            origin: frame.origin,
            axis: frame.normal.get(),
            radius,
        },
        Surface::Sphere { radius, .. } => PatchInfo::Curved { min_radius: radius },
        Surface::Torus { major, minor, .. } => PatchInfo::Curved {
            min_radius: minor.min((major - minor).abs()),
        },
        Surface::Cone { .. } | Surface::BSpline(_) | Surface::Other { .. } => PatchInfo::Other,
    }
}

fn mesh_surface(m: &IndexedMesh) -> LocalSurface {
    let tri_key: Vec<PatchKey> = m
        .groups
        .per_face()
        .iter()
        .map(|g| PatchKey::MeshGroup(g.0))
        .collect();
    let mut keys = tri_key.clone();
    keys.sort_unstable();
    keys.dedup();
    let mut info = BTreeMap::new();
    for key in &keys {
        let PatchKey::MeshGroup(g) = *key else {
            continue;
        };
        let group = amg_mesh::FaceGroupId(g);
        let primitive = m.groups.info(group).and_then(|i| i.primitive.as_ref());
        // The fitted normal's sign is not guaranteed: orient it like the group's faces.
        let mean = m
            .groups
            .faces_of(group)
            .map(|f| face_normal_area(m, f))
            .fold(Vec3::ZERO, |a, n| a + n);
        info.insert(*key, mesh_primitive_info(primitive, mean));
    }
    LocalSurface {
        positions: m.positions.clone(),
        tris: m.tris.clone(),
        tri_key,
        keys,
        info,
    }
}

/// Area-weighted normal (|n| = 2 × area) of mesh face `f`.
fn face_normal_area(m: &IndexedMesh, f: MeshFaceId) -> Vec3 {
    let [a, b, c] = m.tris[f.0 as usize].map(|v| m.positions[v as usize]);
    (b - a).cross(c - a)
}

fn mesh_primitive_info(p: Option<&Primitive>, mean_normal: Vec3) -> PatchInfo {
    match p {
        Some(Primitive::Plane { origin, normal }) => {
            let n = normal.normalize_or_zero();
            PatchInfo::Plane {
                origin: *origin,
                normal: if n.dot(mean_normal) < 0.0 { -n } else { n },
            }
        }
        Some(Primitive::Cylinder {
            origin,
            axis,
            radius,
        }) => PatchInfo::Cylinder {
            origin: *origin,
            axis: axis.normalize_or_zero(),
            radius: *radius,
        },
        Some(Primitive::Sphere { radius, .. }) => PatchInfo::Curved {
            min_radius: *radius,
        },
        Some(Primitive::Torus { major, minor, .. }) => PatchInfo::Curved {
            min_radius: minor.min((major - minor).abs()),
        },
        Some(Primitive::Cone { .. }) | None => PatchInfo::Other,
    }
}

fn transform_info(info: &PatchInfo, world: &Transform) -> PatchInfo {
    match info {
        PatchInfo::Plane { origin, normal } => PatchInfo::Plane {
            origin: world.transform_point3(*origin),
            normal: world.transform_vector3(*normal).normalize_or_zero(),
        },
        PatchInfo::Cylinder {
            origin,
            axis,
            radius,
        } => PatchInfo::Cylinder {
            origin: world.transform_point3(*origin),
            axis: world.transform_vector3(*axis).normalize_or_zero(),
            radius: *radius,
        },
        other => other.clone(),
    }
}

/// Two surface descriptions of the same plane or cylinder (split B-rep faces, mesh groups).
fn same_surface(a: &PatchInfo, b: &PatchInfo) -> bool {
    const TOL: f64 = 1e-9;
    match (a, b) {
        (
            PatchInfo::Plane {
                origin: o1,
                normal: n1,
            },
            PatchInfo::Plane {
                origin: o2,
                normal: n2,
            },
        ) => {
            let scale = 1.0 + o1.length().max(o2.length());
            n1.dot(*n2) >= 1.0 - TOL && n1.dot(*o2 - *o1).abs() <= TOL * scale
        }
        (
            PatchInfo::Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
            },
            PatchInfo::Cylinder {
                origin: o2,
                axis: a2,
                radius: r2,
            },
        ) => {
            let scale = 1.0 + o1.length().max(o2.length()) + r1.abs();
            a1.dot(*a2).abs() >= 1.0 - TOL
                && (r1 - r2).abs() <= TOL * scale
                && (*o2 - *o1).reject_from_normalized(*a1).length() <= TOL * scale
        }
        _ => false,
    }
}

fn surface_hash(positions: &[Point3], tris: &[[u32; 3]]) -> [u8; 32] {
    let mut h = blake3::Hasher::new();
    h.update(b"amg.fem.surface/1");
    h.update(&(positions.len() as u64).to_le_bytes());
    for p in positions {
        for v in p.to_array() {
            h.update(&(v + 0.0).to_bits().to_le_bytes());
        }
    }
    h.update(&(tris.len() as u64).to_le_bytes());
    for t in tris {
        for v in t {
            h.update(&v.to_le_bytes());
        }
    }
    *h.finalize().as_bytes()
}

// ---- projection ----------------------------------------------------------------------------

/// Placeholder before the first build.
struct NoProjection;

impl SurfaceProjector for NoProjection {
    fn project(&self, _: BodyIx, _: PatchId, _: Point3) -> Option<Point3> {
        None
    }
}

/// Closest point on the patch's own triangles (FEM-13; FEM-03 projects solids onto the exact
/// B-rep face with BREP-09 and mesh bodies through `MeshSpatial`).
struct TriangleProjector {
    input: Arc<SurfaceInput>,
}

impl SurfaceProjector for TriangleProjector {
    fn project(&self, body: BodyIx, patch: PatchId, p: Point3) -> Option<Point3> {
        let s = self.input.body(body)?;
        s.patch_triangles(patch)
            .map(|t| {
                let [a, b, c] = s.triangle(t);
                point_triangle_closest(p, &Triangle3 { a, b, c })
            })
            .min_by(|x, y| x.distance_squared(p).total_cmp(&y.distance_squared(p)))
    }
}
