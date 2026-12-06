//! [`SubdMesh`]: the evaluated Form body payload (`BodyGeom::Form(Arc<SubdMesh>)`, S09 FRM-16).
//!
//! A cage plus caches that are pure functions of it (stencil tables per level, the exact
//! patch table, the content hash), each built on first use and then shared by every clone.
//! Triangle meshes come from uniform refinement: [`SubdMesh::to_mesh`] at a fixed level,
//! [`SubdMesh::to_mesh_tol`] at the smallest level whose chordal error is within a tolerance.
//!
//! **Chordal error estimate.** For a refinement level the limit surface `S` is evaluated
//! exactly ([`PatchTable::eval`]) at seven parameters of every refined quad: its centre (on the
//! diagonal the quad is split along), its four edge midpoints and the centroids of its two
//! triangles. Each is compared with the matching point `T` of the triangles (the same linear
//! combination of the quad's corners) by the normal component `|n · (S − T)|`, the distance
//! from the mesh point to the surface's tangent plane. The full distance `|S − T|` would also
//! count the tangential drift between a parameter and its linear image, which is not a gap
//! between the surfaces (near semi-sharp creases and extraordinary vertices it is 20 times the
//! real deviation). The largest value is the level's chordal error; the FRM-16 tests check it
//! against [`PatchTable::closest_point`] on random points of the triangles.

use std::sync::{Arc, OnceLock};

use amg_core::{Cancelled, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{FaceGroupId, FaceGroupInfo, FaceGroups, GroupOrigin, IndexedMesh};
use rayon::prelude::*;

use crate::SubdCage;
use crate::eval::{self, LimitMesh, MAX_LEVEL, PatchTable, QuadFrame, StencilTable};

/// Evaluated Form body: a shared cage with lazily built caches. Immutable, `Send + Sync`;
/// `Clone` shares the cage and copies the cache handles (built tables are shared, not
/// rebuilt).
#[derive(Clone)]
pub struct SubdMesh {
    cage: Arc<SubdCage>,
    stencils: [OnceLock<Arc<StencilTable>>; MAX_LEVEL as usize + 1],
    patches: OnceLock<Arc<PatchTable>>,
    hash: OnceLock<[u8; 32]>,
}

impl std::fmt::Debug for SubdMesh {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SubdMesh")
            .field("vertices", &self.cage.vertex_count())
            .field("faces", &self.cage.face_count())
            .field(
                "stencil_levels",
                &(0..=MAX_LEVEL)
                    .filter(|&l| self.stencils[l as usize].get().is_some())
                    .collect::<Vec<_>>(),
            )
            .field("patches", &self.patches.get().is_some())
            .finish()
    }
}

impl SubdMesh {
    /// Wraps a cage; no cache is built yet.
    pub fn new(cage: Arc<SubdCage>) -> SubdMesh {
        SubdMesh {
            cage,
            stencils: Default::default(),
            patches: OnceLock::new(),
            hash: OnceLock::new(),
        }
    }

    /// The empty Form body: a cage without elements. It stands for the data-less `stub:form`
    /// bodies of documents written before FRM-16; every mesh of it is empty. Real cages always
    /// have faces ([`SubdCage::from_polygons`] refuses an empty one).
    pub fn empty() -> SubdMesh {
        SubdMesh::new(Arc::new(SubdCage::empty(Default::default())))
    }

    /// True for [`SubdMesh::empty`] (no faces).
    pub fn is_empty(&self) -> bool {
        self.cage.face_count() == 0
    }

    /// The cage.
    pub fn cage(&self) -> &Arc<SubdCage> {
        &self.cage
    }

    /// Stencil table of `level` (clamped to [`MAX_LEVEL`]), built on first use.
    pub fn stencils(&self, level: u8) -> &Arc<StencilTable> {
        let level = level.min(MAX_LEVEL);
        self.stencils[level as usize]
            .get_or_init(|| Arc::new(StencilTable::build(&self.cage, level)))
    }

    /// Exact-evaluation patch table at [`eval::DEFAULT_ISOLATION_LEVEL`], built on first use.
    pub fn patches(&self) -> &Arc<PatchTable> {
        self.patches
            .get_or_init(|| Arc::new(PatchTable::build(&self.cage, eval::DEFAULT_ISOLATION_LEVEL)))
    }

    /// blake3 of the cage's `AMGS` encoding ([`SubdCage::content_hash`]), computed once.
    pub fn content_hash(&self) -> [u8; 32] {
        *self.hash.get_or_init(|| self.cage.content_hash())
    }

    /// Triangle mesh of the limit surface at `level` (clamped to [`MAX_LEVEL`]; level 0 of a
    /// cage with n-gons is level 1, as [`eval::refine`]): two triangles per refined quad, split
    /// along the shorter diagonal, one face group per root cage face with the group id equal
    /// to the `FaceId` (ids of deleted faces are allocated but unused), limit normals as vertex
    /// normals. Closed and manifold when the cage is closed. Empty for [`SubdMesh::empty`].
    pub fn to_mesh(&self, level: u8) -> IndexedMesh {
        if self.is_empty() {
            return IndexedMesh::default();
        }
        indexed(&self.cage, eval::refine(&self.cage, level))
    }

    /// [`SubdMesh::to_mesh`] at the smallest level whose chordal error (module docs) is at
    /// most `chord_tol` mm, capped at [`MAX_LEVEL`]. A `chord_tol` that is not finite and
    /// positive gives level 6. Reports progress per level tried and checks cancellation inside
    /// every level.
    ///
    /// A root face whose quads are within the tolerance at one level is not measured again at
    /// the finer levels (refinement only shrinks the deviation), so each level only re-checks
    /// the faces that failed the previous one; [`SubdMesh::chord_error`] measures every face.
    ///
    /// # Errors
    /// [`Cancelled`] when `ctx` is cancelled.
    pub fn to_mesh_tol(&self, chord_tol: f64, ctx: &JobCtx) -> Result<IndexedMesh, Cancelled> {
        Ok(self.mesh_tol(chord_tol, ctx)?.0)
    }

    /// [`SubdMesh::to_mesh_tol`] with the level it chose.
    ///
    /// # Errors
    /// [`Cancelled`] when `ctx` is cancelled.
    pub fn to_mesh_tol_level(
        &self,
        chord_tol: f64,
        ctx: &JobCtx,
    ) -> Result<(IndexedMesh, u8), Cancelled> {
        self.mesh_tol(chord_tol, ctx)
    }

    /// Estimated chordal error (module docs) of [`SubdMesh::to_mesh`] at `level`, mm. `0` for
    /// [`SubdMesh::empty`].
    pub fn chord_error(&self, level: u8) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        let (lm, frames) = eval::refine_framed(&self.cage, level);
        estimate(
            &lm,
            &frames,
            self.patches(),
            self.cage.id_counters()[2] as usize,
        )
    }

    fn mesh_tol(&self, chord_tol: f64, ctx: &JobCtx) -> Result<(IndexedMesh, u8), Cancelled> {
        ctx.checkpoint()?;
        if self.is_empty() {
            return Ok((IndexedMesh::default(), 0));
        }
        let tol = if chord_tol.is_finite() && chord_tol > 0.0 {
            chord_tol
        } else {
            0.0
        };
        let start = eval::effective_level(&self.cage, 0);
        let span = f32::from(MAX_LEVEL + 1 - start);
        ctx.progress_msg(0.0, "Building the limit surface patches");
        let patches = Arc::clone(self.patches());
        // Root faces (by `FaceId.0`) not yet known to be within the tolerance.
        let mut active = vec![true; self.cage.id_counters()[2] as usize];
        let mut refiner = eval::Refiner::new(&self.cage);
        while refiner.level() < start {
            refiner.step();
        }
        loop {
            let level = refiner.level();
            ctx.checkpoint()?;
            ctx.progress_msg(
                f32::from(level - start) / span,
                &format!("Refining the form to level {level}"),
            );
            let (lm, frames) = refiner.limit_mesh();
            ctx.checkpoint()?;
            let fits = level == MAX_LEVEL
                || tol > 0.0 && {
                    let per_face = face_errors(&lm, &frames, &patches, &active, ctx);
                    ctx.checkpoint()?;
                    for (a, e) in active.iter_mut().zip(&per_face) {
                        *a = *a && *e > tol;
                    }
                    !active.contains(&true)
                };
            if fits {
                drop(frames);
                let mesh = indexed(&self.cage, lm);
                ctx.progress(1.0);
                return Ok((mesh, level));
            }
            drop((lm, frames));
            refiner.step();
        }
    }
}

/// Quads per parallel work item of the estimate (also the cancellation granularity).
const CHUNK: usize = 2048;

/// Error samples of a quad split into `tris`: unit-square parameters with the matching point
/// of the triangles as weights of the quad's corners (centre on the split diagonal, the four
/// edge midpoints, the two triangle centroids).
fn samples(tris: &[[u32; 3]; 2], q: &[u32; 4]) -> [([f64; 2], [f64; 4]); 7] {
    const CORNER: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let local = |v: u32| q.iter().position(|&c| c == v).unwrap_or(0);
    let centroid = |t: &[u32; 3]| {
        let mut st = [0.0; 2];
        let mut w = [0.0; 4];
        for &v in t {
            let k = local(v);
            st[0] += CORNER[k][0] / 3.0;
            st[1] += CORNER[k][1] / 3.0;
            w[k] += 1.0 / 3.0;
        }
        (st, w)
    };
    // The split diagonal joins corners 0–2 or 1–3.
    let centre_w = if tris[0][2] == q[2] {
        [0.5, 0.0, 0.5, 0.0]
    } else {
        [0.0, 0.5, 0.0, 0.5]
    };
    [
        ([0.5, 0.5], centre_w),
        ([0.5, 0.0], [0.5, 0.5, 0.0, 0.0]),
        ([1.0, 0.5], [0.0, 0.5, 0.5, 0.0]),
        ([0.5, 1.0], [0.0, 0.0, 0.5, 0.5]),
        ([0.0, 0.5], [0.5, 0.0, 0.0, 0.5]),
        centroid(&tris[0]),
        centroid(&tris[1]),
    ]
}

/// Chordal deviation of quad `q` of `lm`: at each sample, the distance from the mesh point to
/// the limit surface's tangent plane at the sample's parameter (`|n · (S − T)|`; the full
/// distance where the normal is undefined). The normal component ignores the tangential drift
/// between a parameter and its linear image, which is not a gap between the surfaces.
fn quad_error(lm: &LimitMesh, frames: &[QuadFrame], pt: &PatchTable, q: usize) -> f64 {
    let quad = &lm.quads[q];
    let corners = quad.map(|i| lm.positions[i as usize]);
    let (face, sub, fr) = frames[q];
    let mut worst = 0.0f64;
    for (st, w) in samples(&split(quad, &lm.positions), quad) {
        let t = corners[0] * w[0] + corners[1] * w[1] + corners[2] * w[2] + corners[3] * w[3];
        let e = pt.eval(face, sub, fr.uv(st));
        let d = match e.normal() {
            Some(nrm) => (e.point - t).dot(nrm).abs(),
            None => e.point.distance(t),
        };
        worst = worst.max(d);
    }
    worst
}

/// Largest [`quad_error`] per root face (indexed by `FaceId.0`), over the quads of the root
/// faces flagged in `active` (others report 0). Parallel over chunks of quads; a cancelled
/// `ctx` stops early with partial values (the caller checks `ctx`).
fn face_errors(
    lm: &LimitMesh,
    frames: &[QuadFrame],
    pt: &PatchTable,
    active: &[bool],
    ctx: &JobCtx,
) -> Vec<f64> {
    let n = lm.quads.len();
    let per_quad: Vec<Vec<f64>> = (0..n.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let range = c * CHUNK..((c + 1) * CHUNK).min(n);
            if ctx.is_cancelled() {
                return Vec::new();
            }
            range
                .map(|q| {
                    if active[lm.quad_face[q].0 as usize] {
                        quad_error(lm, frames, pt, q)
                    } else {
                        0.0
                    }
                })
                .collect()
        })
        .collect();
    let mut out = vec![0.0f64; active.len()];
    for (q, e) in per_quad.iter().flatten().enumerate() {
        let f = lm.quad_face[q].0 as usize;
        out[f] = out[f].max(*e);
    }
    out
}

/// Largest [`quad_error`] of `lm` (every quad).
fn estimate(lm: &LimitMesh, frames: &[QuadFrame], pt: &PatchTable, faces: usize) -> f64 {
    face_errors(lm, frames, pt, &vec![true; faces], &JobCtx::detached())
        .into_iter()
        .fold(0.0, f64::max)
}

/// The two triangles of a quad, split along the shorter diagonal (0–2 on a tie).
fn split(q: &[u32; 4], pos: &[Point3]) -> [[u32; 3]; 2] {
    let p = |i: usize| pos[q[i] as usize];
    if p(0).distance_squared(p(2)) <= p(1).distance_squared(p(3)) {
        [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
    } else {
        [[q[0], q[1], q[3]], [q[1], q[2], q[3]]]
    }
}

/// The limit mesh as an [`IndexedMesh`] (module docs of [`SubdMesh::to_mesh`]).
fn indexed(cage: &SubdCage, lm: LimitMesh) -> IndexedMesh {
    let tris: Vec<[u32; 3]> = lm
        .quads
        .par_iter()
        .flat_map_iter(|q| split(q, &lm.positions))
        .collect();
    let mut groups = FaceGroups::new(tris.len());
    let face_slots = cage.id_counters()[2].max(1);
    while groups.next_id() < face_slots {
        groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    }
    for (q, f) in lm.quad_face.iter().enumerate() {
        let g = FaceGroupId(f.0);
        groups.set(amg_mesh::FaceId(2 * q as u32), g);
        groups.set(amg_mesh::FaceId(2 * q as u32 + 1), g);
    }
    let normals: Vec<Vec3> = lm.normals.par_iter().map(|n| Vec3::from(*n)).collect();
    let mut mesh = IndexedMesh::new(lm.positions, tris)
        .unwrap_or_else(|e| unreachable!("refined quads index their own vertices: {e}"));
    mesh.groups = groups;
    mesh.attrs.vertex_normals = Some(normals);
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_lie_on_the_split_triangles() {
        let q = [10, 11, 12, 13];
        for tris in [[[10, 11, 12], [10, 12, 13]], [[10, 11, 13], [11, 12, 13]]] {
            let s = samples(&tris, &q);
            for (st, w) in s {
                assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-15);
                // The parameter is the same weights of the unit-square corners.
                let corner = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
                let p = (0..4).fold([0.0; 2], |a, k| {
                    [a[0] + w[k] * corner[k][0], a[1] + w[k] * corner[k][1]]
                });
                assert!((p[0] - st[0]).abs() < 1e-15 && (p[1] - st[1]).abs() < 1e-15);
            }
        }
    }

    #[test]
    fn empty_mesh_has_empty_outputs() {
        let m = SubdMesh::empty();
        assert!(m.is_empty());
        assert_eq!(m.to_mesh(3).face_count(), 0);
        let (mesh, level) = m.to_mesh_tol_level(0.01, &JobCtx::detached()).unwrap();
        assert_eq!((mesh.face_count(), level), (0, 0));
        assert!(m.chord_error(2) <= 0.0);
        assert_eq!(m.content_hash(), m.cage().content_hash());
    }
}
