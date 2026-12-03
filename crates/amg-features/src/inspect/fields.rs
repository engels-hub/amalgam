//! Analysis fields on meshes (S05 §6, INS-05; formulas in `docs/notes/inspection-geometry.md`
//! §5): per-vertex values for the RND-08 overlays.
//!
//! - [`draft_angle`] / [`draft_field`]: the draft angle `π/2 − atan2(|n×d|, n·d)` of the
//!   angle-weighted vertex normals for a world pull direction `d` (radians, positive where the
//!   surface faces the pull, 0 on walls, negative on undercuts). [`draft_from_normals`] takes
//!   given normals (solid tessellations carry exact surface normals). [`DraftClass`] /
//!   [`draft_class`] are the ±θ classes, [`DraftStats`] their counts.
//! - [`accessibility`] / [`accessibility_with_normals`]: 1 where a vertex is reachable along a
//!   straight line from direction `d` (`n·d > 0` and the ray `p + εn + t·d` hits nothing,
//!   `ε = 1e-4 · bbox diagonal`), else 0.
//! - [`curvatures`] / [`mesh_curvature`]: discrete mean and Gaussian curvature (Meyer, Desbrun,
//!   Schröder & Barr 2003: cotangent Laplace–Beltrami and angle deficit over mixed Voronoi
//!   areas), principal curvatures `κ₁,₂ = H ∓ √max(H² − K, 0)`; NaN on boundary and
//!   non-manifold vertices. The sign makes convex regions (outward normals) positive: a sphere
//!   of radius r has `H = 1/r`, `K = 1/r²`.
//! - [`curvatures_from_normals`]: the same quantities estimated from vertex normals (per-face
//!   second fundamental form fitted to the normal differences along the edges, rotated into
//!   each vertex's tangent plane and averaged; Rusinkiewicz 2004). Used for solid tessellations,
//!   whose vertices carry exact surface normals and whose faces are separate patches (no
//!   interior vertices on most faces), where the cotangent formula has nothing to work with.
//!
//! All loops run per vertex over a vertex → incident-face table with faces in id order, so
//! every value is bit-identical for any thread count.

use std::f64::consts::{FRAC_PI_2, TAU};

use amg_core::{Dir3, Mat3, Point3, Ray3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, MeshSpatial};
use rayon::prelude::*;

use super::InspectError;

/// Vertices per parallel chunk (progress and cancellation granularity).
const CHUNK: usize = 16_384;

/// Ray-origin offset of [`accessibility`], relative to the bounding-box diagonal.
pub const ACCESS_EPS: f64 = 1e-4;

/// Angle deficits up to this (radians) count as 0: rounding noise of the angle sum.
const DEFICIT_FLOOR: f64 = 1e-12;

/// Default draft threshold θ (1°).
pub const DEFAULT_DRAFT: f64 = std::f64::consts::PI / 180.0;

// ---- vertex → face table ----------------------------------------------------------------------

/// Incident faces of every vertex (CSR), faces in increasing id order.
#[derive(Clone, Debug)]
pub struct VertexFaces {
    offsets: Vec<u32>,
    faces: Vec<u32>,
}

impl VertexFaces {
    /// Builds the table of `m` (counting sort, O(V + F)). Corners with out-of-range indices
    /// are skipped.
    pub fn new(m: &IndexedMesh) -> VertexFaces {
        let nv = m.positions.len();
        let mut counts = vec![0u32; nv + 1];
        for t in &m.tris {
            for &v in t {
                if (v as usize) < nv {
                    counts[v as usize + 1] += 1;
                }
            }
        }
        for i in 0..nv {
            counts[i + 1] += counts[i];
        }
        let mut fill = counts.clone();
        let mut faces = vec![0u32; counts[nv] as usize];
        for (f, t) in m.tris.iter().enumerate() {
            for &v in t {
                if (v as usize) < nv {
                    let slot = &mut fill[v as usize];
                    faces[*slot as usize] = f as u32;
                    *slot += 1;
                }
            }
        }
        VertexFaces {
            offsets: counts,
            faces,
        }
    }

    /// Faces around vertex `v`.
    pub fn of(&self, v: usize) -> &[u32] {
        match (self.offsets.get(v), self.offsets.get(v + 1)) {
            (Some(&a), Some(&b)) => &self.faces[a as usize..b as usize],
            _ => &[],
        }
    }

    /// Number of vertices.
    pub fn len(&self) -> usize {
        self.offsets.len().saturating_sub(1)
    }

    /// Whether the table has no vertex.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Runs `f(v)` for every vertex in parallel chunks, with progress and cancellation.
fn per_vertex<T: Send + Clone>(
    n: usize,
    fill: T,
    ctx: &JobCtx,
    f: impl Fn(usize) -> T + Sync,
) -> Result<Vec<T>, InspectError> {
    let mut out = vec![fill; n];
    let chunks = n.div_ceil(CHUNK).max(1);
    let done = std::sync::atomic::AtomicUsize::new(0);
    out.par_chunks_mut(CHUNK)
        .enumerate()
        .try_for_each(|(c, slice)| {
            ctx.checkpoint()?;
            let base = c * CHUNK;
            for (k, o) in slice.iter_mut().enumerate() {
                *o = f(base + k);
            }
            let d = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
            ctx.progress(d as f32 / chunks as f32);
            Ok::<(), amg_core::Cancelled>(())
        })?;
    Ok(out)
}

/// Corners `(i, j, k)` of face `t` rotated so that `v` comes first, or `None` if `v` is not a
/// corner.
fn rotate(t: [u32; 3], v: u32) -> Option<[usize; 3]> {
    let [a, b, c] = t.map(|x| x as usize);
    if t[0] == v {
        Some([a, b, c])
    } else if t[1] == v {
        Some([b, c, a])
    } else if t[2] == v {
        Some([c, a, b])
    } else {
        None
    }
}

/// Angle between `a` and `b` (robust near 0 and π).
fn angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

/// Angle-weighted normal of vertex `v` (not normalised; zero when undefined).
fn vertex_normal(m: &IndexedMesh, vf: &VertexFaces, v: usize) -> Vec3 {
    let mut n = Vec3::ZERO;
    for &f in vf.of(v) {
        let Some([i, j, k]) = m.tris.get(f as usize).and_then(|t| rotate(*t, v as u32)) else {
            continue;
        };
        let (pi, pj, pk) = (m.positions[i], m.positions[j], m.positions[k]);
        let (a, b) = (pj - pi, pk - pi);
        let c = a.cross(b);
        let len = c.length();
        if len > 0.0 && len.is_finite() {
            n += angle(a, b) * (c / len);
        }
    }
    n
}

/// Angle-weighted vertex normals (Thürmer–Wüthrich), unit length; zero where undefined
/// (isolated or fully degenerate vertices). Parallel and deterministic.
///
/// # Errors
/// [`InspectError::Cancelled`].
pub fn vertex_normals(m: &IndexedMesh, ctx: &JobCtx) -> Result<Vec<Vec3>, InspectError> {
    let vf = VertexFaces::new(m);
    per_vertex(m.positions.len(), Vec3::ZERO, ctx, |v| {
        vertex_normal(m, &vf, v).normalize_or_zero()
    })
}

// ---- draft -------------------------------------------------------------------------------------

/// World normal of a body-local normal: `M⁻ᵀ n`, normalised (zero if undefined).
fn normal_matrix(to_world: &Transform) -> Option<Mat3> {
    let m = Mat3::from(to_world.matrix3);
    let det = m.determinant();
    (det.is_finite() && det.abs() > 1e-300).then(|| m.inverse().transpose())
}

/// Draft of a world unit normal `n` against the unit pull `d`: `π/2 − atan2(|n×d|, n·d)`.
fn draft_of(n: Vec3, d: Vec3) -> f64 {
    FRAC_PI_2 - n.cross(d).length().atan2(n.dot(d))
}

/// Draft angle per vertex (radians, `[−π/2, π/2]`) of `m` placed by `to_world`, for the world
/// pull direction `pull`: positive where the surface faces the pull, 0 on walls parallel to
/// it, negative on undercuts. Angle-weighted vertex normals; NaN where a vertex has no normal.
pub fn draft_angle(m: &IndexedMesh, to_world: &Transform, pull: Dir3) -> Vec<f64> {
    draft_field(m, to_world, pull, &JobCtx::detached()).unwrap_or_default()
}

/// [`draft_angle`] as a cancellable job with progress.
///
/// # Errors
/// [`InspectError::Cancelled`].
pub fn draft_field(
    m: &IndexedMesh,
    to_world: &Transform,
    pull: Dir3,
    ctx: &JobCtx,
) -> Result<Vec<f64>, InspectError> {
    let vf = VertexFaces::new(m);
    let nm = normal_matrix(to_world);
    let d = pull.get();
    per_vertex(m.positions.len(), f64::NAN, ctx, |v| {
        let n = vertex_normal(m, &vf, v);
        world_draft(nm.as_ref(), n, d)
    })
}

fn world_draft(nm: Option<&Mat3>, n_local: Vec3, d: Vec3) -> f64 {
    let Some(nm) = nm else {
        return f64::NAN;
    };
    let n = (*nm * n_local).normalize_or_zero();
    if n == Vec3::ZERO {
        f64::NAN
    } else {
        draft_of(n, d)
    }
}

/// Draft angle per vertex from given body-local normals (any non-zero length; zero → NaN),
/// e.g. the exact surface normals of a solid's tessellation.
pub fn draft_from_normals(normals: &[Vec3], to_world: &Transform, pull: Dir3) -> Vec<f64> {
    let nm = normal_matrix(to_world);
    let d = pull.get();
    normals
        .par_iter()
        .map(|&n| world_draft(nm.as_ref(), n, d))
        .collect()
}

/// The ±θ class of a draft angle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DraftClass {
    /// `β ≥ θ`: draws freely.
    Positive,
    /// `|β| < θ`: too little draft (walls).
    Insufficient,
    /// `β ≤ −θ`: undercut.
    Negative,
}

/// Class of draft `beta` for the threshold `theta` (radians, ≥ 0), the rule of the RND-08
/// draft shader (`|β| < θ` is insufficient). `None` for NaN.
pub fn draft_class(beta: f64, theta: f64) -> Option<DraftClass> {
    if beta.is_nan() {
        None
    } else if beta.abs() < theta {
        Some(DraftClass::Insufficient)
    } else if beta > 0.0 {
        Some(DraftClass::Positive)
    } else {
        Some(DraftClass::Negative)
    }
}

/// Vertex counts per draft class.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DraftStats {
    /// `β ≥ θ`.
    pub positive: usize,
    /// `|β| < θ`.
    pub insufficient: usize,
    /// `β ≤ −θ`.
    pub negative: usize,
    /// Vertices without a normal.
    pub undefined: usize,
}

impl DraftStats {
    /// Counts the classes of `values` for `theta`.
    pub fn of(values: &[f64], theta: f64) -> DraftStats {
        let mut s = DraftStats::default();
        for &b in values {
            match draft_class(b, theta) {
                Some(DraftClass::Positive) => s.positive += 1,
                Some(DraftClass::Insufficient) => s.insufficient += 1,
                Some(DraftClass::Negative) => s.negative += 1,
                None => s.undefined += 1,
            }
        }
        s
    }

    /// All vertices.
    pub fn total(&self) -> usize {
        self.positive + self.insufficient + self.negative + self.undefined
    }
}

// ---- accessibility -----------------------------------------------------------------------------

/// Accessibility from the world direction `from` (the direction a tool or line of sight comes
/// from, pointing from the part towards the viewer): 1 per vertex when `n·d > 0` and the ray
/// `p + εn + t·d` (`t > 0`, `ε = 1e-4 · bbox diagonal`) hits no face of the mesh, else 0.
/// Angle-weighted vertex normals; works in body space (`d = M⁻¹·from`).
///
/// # Errors
/// [`InspectError::Cancelled`].
pub fn accessibility(
    s: &MeshSpatial,
    to_world: &Transform,
    from: Dir3,
    ctx: &JobCtx,
) -> Result<Vec<f64>, InspectError> {
    accessibility_with_normals(s, None, to_world, from, ctx)
}

/// [`accessibility`] with given body-local vertex normals (`None`: angle-weighted normals of
/// the mesh). `normals` must have one entry per vertex.
///
/// # Errors
/// [`InspectError::BadElement`] for a normal count that is not the vertex count;
/// [`InspectError::Cancelled`].
pub fn accessibility_with_normals(
    s: &MeshSpatial,
    normals: Option<&[Vec3]>,
    to_world: &Transform,
    from: Dir3,
    ctx: &JobCtx,
) -> Result<Vec<f64>, InspectError> {
    let m = s.mesh();
    let n = m.positions.len();
    if let Some(ns) = normals
        && ns.len() != n
    {
        return Err(InspectError::BadElement(format!(
            "{} normals for {n} vertices",
            ns.len()
        )));
    }
    let lin = Mat3::from(to_world.matrix3);
    let det = lin.determinant();
    if !det.is_finite() || det.abs() <= 1e-300 {
        return Ok(vec![0.0; n]);
    }
    let Some(d) = Dir3::new(lin.inverse() * from.get(), &amg_core::Tolerance::DEFAULT) else {
        return Ok(vec![0.0; n]);
    };
    let bounds = m.aabb();
    let diag = if bounds.is_empty() {
        0.0
    } else {
        bounds.size().length()
    };
    let eps = ACCESS_EPS * diag;
    let t_max = 4.0 * diag + 1.0;
    let vf = normals.is_none().then(|| VertexFaces::new(m));
    per_vertex(n, 0.0, ctx, |v| {
        let nv = match (normals, &vf) {
            (Some(ns), _) => ns[v].normalize_or_zero(),
            (None, Some(vf)) => vertex_normal(m, vf, v).normalize_or_zero(),
            (None, None) => Vec3::ZERO,
        };
        if nv.dot(d.get()) <= 0.0 {
            return 0.0;
        }
        let ray = Ray3 {
            origin: m.positions[v] + eps * nv,
            dir: d,
        };
        if s.ray_cast(&ray, t_max).is_some() {
            0.0
        } else {
            1.0
        }
    })
}

/// The ray origin and direction [`accessibility`] tests for vertex `v` (body space), or `None`
/// when `n·d ≤ 0` (the vertex faces away and is inaccessible without a ray): the ground truth
/// for tests and tools.
pub fn accessibility_ray(
    m: &IndexedMesh,
    normal: Vec3,
    v: usize,
    to_world: &Transform,
    from: Dir3,
) -> Option<Ray3> {
    let lin = Mat3::from(to_world.matrix3);
    let d = Dir3::new(lin.inverse() * from.get(), &amg_core::Tolerance::DEFAULT)?;
    let nv = normal.normalize_or_zero();
    if nv.dot(d.get()) <= 0.0 {
        return None;
    }
    let bounds = m.aabb();
    let diag = if bounds.is_empty() {
        0.0
    } else {
        bounds.size().length()
    };
    Some(Ray3 {
        origin: *m.positions.get(v)? + ACCESS_EPS * diag * nv,
        dir: d,
    })
}

// ---- curvature ---------------------------------------------------------------------------------

/// Which curvature a field shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub enum CurvatureKind {
    /// Mean curvature `H = (κ₁ + κ₂)/2`, 1/mm.
    #[default]
    Mean,
    /// Gaussian curvature `K = κ₁κ₂`, 1/mm².
    Gaussian,
    /// Minimum principal curvature `κ₁ = H − √max(H² − K, 0)`, 1/mm.
    Min,
    /// Maximum principal curvature `κ₂ = H + √max(H² − K, 0)`, 1/mm.
    Max,
}

impl CurvatureKind {
    /// Every kind, in menu order.
    pub const ALL: [CurvatureKind; 4] = [
        CurvatureKind::Mean,
        CurvatureKind::Gaussian,
        CurvatureKind::Min,
        CurvatureKind::Max,
    ];

    /// Display name.
    pub fn label(self) -> &'static str {
        match self {
            CurvatureKind::Mean => "Mean",
            CurvatureKind::Gaussian => "Gaussian",
            CurvatureKind::Min => "Minimum principal",
            CurvatureKind::Max => "Maximum principal",
        }
    }

    /// Unit text of the values (`1/mm` or `1/mm²`).
    pub fn unit(self) -> &'static str {
        match self {
            CurvatureKind::Gaussian => "1/mm²",
            _ => "1/mm",
        }
    }
}

/// Mean and Gaussian curvature per vertex (NaN where undefined).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Curvatures {
    /// Mean curvature, 1/mm (positive on convex regions).
    pub mean: Vec<f64>,
    /// Gaussian curvature, 1/mm².
    pub gaussian: Vec<f64>,
}

impl Curvatures {
    /// The value of `kind` at vertex `v`.
    pub fn value(&self, kind: CurvatureKind, v: usize) -> f64 {
        let (h, k) = (
            self.mean.get(v).copied().unwrap_or(f64::NAN),
            self.gaussian.get(v).copied().unwrap_or(f64::NAN),
        );
        let disc = || (h * h - k).max(0.0).sqrt();
        match kind {
            CurvatureKind::Mean => h,
            CurvatureKind::Gaussian => k,
            CurvatureKind::Min => h - disc(),
            CurvatureKind::Max => h + disc(),
        }
    }

    /// All values of `kind`.
    pub fn values(&self, kind: CurvatureKind) -> Vec<f64> {
        match kind {
            CurvatureKind::Mean => self.mean.clone(),
            CurvatureKind::Gaussian => self.gaussian.clone(),
            _ => (0..self.mean.len())
                .into_par_iter()
                .map(|v| self.value(kind, v))
                .collect(),
        }
    }

    /// Number of vertices.
    pub fn len(&self) -> usize {
        self.mean.len()
    }

    /// Whether there is no vertex.
    pub fn is_empty(&self) -> bool {
        self.mean.is_empty()
    }
}

/// Whether the faces around `v` form one closed manifold fan: every neighbour is shared by
/// exactly two of them.
fn closed_fan(m: &IndexedMesh, faces: &[u32], v: u32) -> bool {
    if faces.len() < 3 {
        return false;
    }
    let mut seen: smallvec_lite::Small<(u32, u8)> = smallvec_lite::Small::new();
    for &f in faces {
        let Some(t) = m.tris.get(f as usize) else {
            return false;
        };
        for &w in t {
            if w == v {
                continue;
            }
            match seen.iter_mut().find(|(x, _)| *x == w) {
                Some((_, c)) => *c = c.saturating_add(1),
                None => seen.push((w, 1)),
            }
        }
    }
    seen.iter().all(|&(_, c)| c == 2)
}

/// Mean (H) and Gaussian (K) curvature of vertex `v`, or NaN for a boundary, non-manifold or
/// degenerate vertex.
fn meyer_vertex(m: &IndexedMesh, vf: &VertexFaces, v: usize) -> (f64, f64) {
    let faces = vf.of(v);
    if !closed_fan(m, faces, v as u32) {
        return (f64::NAN, f64::NAN);
    }
    let mut lap = Vec3::ZERO;
    let mut area = 0.0;
    let mut theta = 0.0;
    let mut normal = Vec3::ZERO;
    for &f in faces {
        let Some([i, j, k]) = rotate(m.tris[f as usize], v as u32) else {
            continue;
        };
        let (pi, pj, pk) = (m.positions[i], m.positions[j], m.positions[k]);
        let (eij, eik) = (pj - pi, pk - pi);
        let cr = eij.cross(eik);
        let twice = cr.length();
        if twice.is_nan() || twice <= 0.0 || !twice.is_finite() {
            continue;
        }
        // Cotangents at j and k: cot = (a·b)/|a×b|, and |a×b| is twice the area at every corner.
        let cot_j = (pi - pj).dot(pk - pj) / twice;
        let cot_k = (pi - pk).dot(pj - pk) / twice;
        lap += cot_k * (pi - pj) + cot_j * (pi - pk);
        let ti = angle(eij, eik);
        theta += ti;
        normal += ti * (cr / twice);
        let tri_area = 0.5 * twice;
        let obtuse_i = eij.dot(eik) < 0.0;
        let obtuse_other = cot_j < 0.0 || cot_k < 0.0;
        area += if obtuse_i {
            0.5 * tri_area
        } else if obtuse_other {
            0.25 * tri_area
        } else {
            (eij.length_squared() * cot_k + eik.length_squared() * cot_j) / 8.0
        };
    }
    let n = normal.normalize_or_zero();
    if area.is_nan() || area <= 0.0 || n == Vec3::ZERO {
        return (f64::NAN, f64::NAN);
    }
    // K(x) = (1/2A) Σ (cot α + cot β)(xᵢ − xⱼ) = 2H n.
    let h = 0.5 * (lap / (2.0 * area)).dot(n);
    // An angle deficit at rounding level is a flat vertex: without the floor, `√(H² − K)` of a
    // −1e-16 deficit would put 1e-8 into the principal curvatures of a plane.
    let deficit = TAU - theta;
    let deficit = if deficit.abs() <= DEFICIT_FLOOR {
        0.0
    } else {
        deficit
    };
    let k = deficit / area;
    (h, k)
}

/// Discrete mean and Gaussian curvature of every vertex (Meyer et al. 2003): the cotangent
/// Laplace–Beltrami operator and the angle deficit over mixed Voronoi areas, with angle-weighted
/// normals giving the sign (a sphere with outward normals has `H = 1/r`). Boundary and
/// non-manifold vertices are NaN.
///
/// # Errors
/// [`InspectError::Cancelled`].
pub fn curvatures(m: &IndexedMesh, ctx: &JobCtx) -> Result<Curvatures, InspectError> {
    let vf = VertexFaces::new(m);
    let hk = per_vertex(m.positions.len(), (f64::NAN, f64::NAN), ctx, |v| {
        meyer_vertex(m, &vf, v)
    })?;
    let (mean, gaussian) = hk.into_iter().unzip();
    Ok(Curvatures { mean, gaussian })
}

/// One curvature field of `m` ([`curvatures`]); NaN on boundary vertices.
///
/// # Errors
/// [`InspectError::Cancelled`].
pub fn mesh_curvature(
    m: &IndexedMesh,
    kind: CurvatureKind,
    ctx: &JobCtx,
) -> Result<Vec<f64>, InspectError> {
    Ok(curvatures(m, ctx)?.values(kind))
}

/// Second fundamental form `[A, B, C]` (`II = [[A, B], [B, C]]` in the face frame `(u, v)`)
/// fitted by least squares to the normal differences along the three edges of a face.
fn face_form(p: [Point3; 3], n: [Vec3; 3]) -> Option<(Vec3, Vec3, [f64; 3])> {
    let nf = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
    let u = (p[1] - p[0]).normalize_or_zero();
    if nf == Vec3::ZERO || u == Vec3::ZERO {
        return None;
    }
    let v = nf.cross(u);
    // Normal equations of  [eu ev 0; 0 eu ev] [A B C]ᵀ = [dnu dnv]ᵀ  over the three edges.
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    for (a, b) in [(0usize, 1usize), (1, 2), (2, 0)] {
        let e = p[b] - p[a];
        let dn = n[b] - n[a];
        let (eu, ev) = (e.dot(u), e.dot(v));
        let (du, dv) = (dn.dot(u), dn.dot(v));
        for (row, rhs) in [([eu, ev, 0.0], du), ([0.0, eu, ev], dv)] {
            for r in 0..3 {
                for c in 0..3 {
                    ata[r][c] += row[r] * row[c];
                }
                atb[r] += row[r] * rhs;
            }
        }
    }
    let m = Mat3::from_cols(Vec3::from(ata[0]), Vec3::from(ata[1]), Vec3::from(ata[2]));
    let det = m.determinant();
    if !det.is_finite() || det.abs() <= 1e-300 {
        return None;
    }
    let x = m.inverse() * Vec3::from(atb);
    Some((u, v, [x.x, x.y, x.z]))
}

/// Rotation taking unit `a` onto unit `b` (Rodrigues); `None` when they are opposite.
fn rotation_between(a: Vec3, b: Vec3) -> Option<Mat3> {
    let c = a.dot(b);
    if c <= -1.0 + 1e-9 {
        return None;
    }
    let w = a.cross(b);
    let k = Mat3::from_cols(
        Vec3::new(0.0, w.z, -w.y),
        Vec3::new(-w.z, 0.0, w.x),
        Vec3::new(w.y, -w.x, 0.0),
    );
    Some(Mat3::IDENTITY + k + k * k * (1.0 / (1.0 + c)))
}

fn outer(a: Vec3, b: Vec3) -> Mat3 {
    Mat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// H and K of vertex `v` from the face forms around it, rotated into its tangent plane and
/// weighted by a third of the face area.
fn normal_vertex(m: &IndexedMesh, normals: &[Vec3], vf: &VertexFaces, v: usize) -> (f64, f64) {
    let nv = normals[v].normalize_or_zero();
    if nv == Vec3::ZERO {
        return (f64::NAN, f64::NAN);
    }
    let mut t = Mat3::ZERO;
    let mut wsum = 0.0;
    for &f in vf.of(v) {
        let tri = m.tris[f as usize].map(|x| x as usize);
        let p = tri.map(|i| m.positions[i]);
        let n = tri.map(|i| normals[i].normalize_or_zero());
        if n.contains(&Vec3::ZERO) {
            continue;
        }
        let Some((u, w, [a, b, c])) = face_form(p, n) else {
            continue;
        };
        let nf = u.cross(w);
        let Some(r) = rotation_between(nf, nv) else {
            continue;
        };
        let area = 0.5 * (p[1] - p[0]).cross(p[2] - p[0]).length();
        let (ru, rw) = (r * u, r * w);
        let form = outer(ru, ru) * a + (outer(ru, rw) + outer(rw, ru)) * b + outer(rw, rw) * c;
        t += form * (area / 3.0);
        wsum += area / 3.0;
    }
    if wsum.is_nan() || wsum <= 0.0 {
        return (f64::NAN, f64::NAN);
    }
    let t = t * (1.0 / wsum);
    let e1 = Dir3::new_unchecked(nv).any_orthogonal().get();
    let e2 = nv.cross(e1);
    let (a, b, c) = (
        e1.dot(t * e1),
        0.5 * (e1.dot(t * e2) + e2.dot(t * e1)),
        e2.dot(t * e2),
    );
    (0.5 * (a + c), a * c - b * b)
}

/// Mean and Gaussian curvature estimated from vertex normals (Rusinkiewicz 2004): per face, the
/// second fundamental form that best maps the edges onto the normal differences; per vertex,
/// the area-weighted average of its faces' forms rotated into the vertex tangent plane. Exact
/// for exact normals on spheres and cylinders up to the tessellation; boundary vertices get
/// values from their own faces, so separate face patches (solid tessellations) work.
/// `normals` are body-local, one per vertex (any non-zero length; zero → NaN).
///
/// # Errors
/// [`InspectError::BadElement`] for a normal count that is not the vertex count;
/// [`InspectError::Cancelled`].
pub fn curvatures_from_normals(
    m: &IndexedMesh,
    normals: &[Vec3],
    ctx: &JobCtx,
) -> Result<Curvatures, InspectError> {
    if normals.len() != m.positions.len() {
        return Err(InspectError::BadElement(format!(
            "{} normals for {} vertices",
            normals.len(),
            m.positions.len()
        )));
    }
    let vf = VertexFaces::new(m);
    let hk = per_vertex(m.positions.len(), (f64::NAN, f64::NAN), ctx, |v| {
        normal_vertex(m, normals, &vf, v)
    })?;
    let (mean, gaussian) = hk.into_iter().unzip();
    Ok(Curvatures { mean, gaussian })
}

// ---- ranges ------------------------------------------------------------------------------------

/// Smallest and largest finite value, `None` when there is none.
pub fn finite_range(values: &[f64]) -> Option<(f64, f64)> {
    values
        .iter()
        .filter(|v| v.is_finite())
        .fold(None, |acc, &v| match acc {
            None => Some((v, v)),
            Some((a, b)) => Some((a.min(v), b.max(v))),
        })
}

/// The `lo`-th and `hi`-th quantiles (`0 ≤ lo ≤ hi ≤ 1`) of the finite values, so a colour
/// range is not stretched by a few creases or spikes. `None` when no value is finite.
pub fn quantile_range(values: &[f64], lo: f64, hi: f64) -> Option<(f64, f64)> {
    let mut v: Vec<f64> = values.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    let n = v.len();
    let at = |q: f64| ((q.clamp(0.0, 1.0) * (n - 1) as f64).round() as usize).min(n - 1);
    let (i, j) = (at(lo.min(hi)), at(hi.max(lo)));
    let (_, a, _) = v.select_nth_unstable_by(i, f64::total_cmp);
    let a = *a;
    let (_, b, _) = v.select_nth_unstable_by(j, f64::total_cmp);
    Some((a, *b))
}

/// A tiny inline vector for the per-vertex neighbour counts (vertex degrees are small).
mod smallvec_lite {
    /// Up to 16 items inline, then a heap vector.
    #[derive(Debug)]
    pub(super) struct Small<T: Copy + Default> {
        inline: [T; 16],
        len: usize,
        heap: Vec<T>,
    }

    impl<T: Copy + Default> Small<T> {
        pub(super) fn new() -> Self {
            Small {
                inline: [T::default(); 16],
                len: 0,
                heap: Vec::new(),
            }
        }

        pub(super) fn push(&mut self, x: T) {
            if self.len < 16 {
                self.inline[self.len] = x;
            } else {
                if self.heap.is_empty() {
                    self.heap.extend_from_slice(&self.inline);
                }
                self.heap.push(x);
            }
            self.len += 1;
        }

        fn as_mut_slice(&mut self) -> &mut [T] {
            if self.len <= 16 {
                &mut self.inline[..self.len]
            } else {
                &mut self.heap
            }
        }

        pub(super) fn iter_mut(&mut self) -> std::slice::IterMut<'_, T> {
            self.as_mut_slice().iter_mut()
        }

        pub(super) fn iter(&self) -> std::slice::Iter<'_, T> {
            if self.len <= 16 {
                self.inline[..self.len].iter()
            } else {
                self.heap.iter()
            }
        }
    }
}
