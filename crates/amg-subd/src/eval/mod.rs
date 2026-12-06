//! Refinement and evaluation (S09 FRM-01 uniform refinement and limit masks; FRM-15 exact
//! evaluation with the feature-adaptive [`PatchTable`] and display stencils
//! [`StencilTable`]).
//!
//! The rules are OpenSubdiv's (`Sdc` Catmark scheme, v3.6.0): smooth, dart, crease and corner
//! vertex rules, semi-sharp creases with Uniform or Chaikin decay, both boundary modes, both
//! triangle rules, and OpenSubdiv's limit masks (`PrimvarRefiner::Limit`). The committed
//! OpenSubdiv fixtures (`testdata/subd/osd/`) check refined and limit points to
//! 1e-12 × the cage's bounding-box diagonal.

mod level;
mod local;
mod patch;
mod query;
mod stencil;

use amg_core::{Dir3, Point3, Vec3};
use rayon::prelude::*;

use crate::cage::{FaceId, SubdCage};
pub(crate) use level::Level;
pub(crate) use patch::Frame;
pub use patch::{
    ClosestPoint, DEFAULT_ISOLATION_LEVEL, MAX_ISOLATION_LEVEL, PatchTable, SurfaceEval,
};
pub use stencil::StencilTable;

/// Highest uniform refinement level.
pub const MAX_LEVEL: u8 = 6;

/// A point of the refined limit mesh, with the root cage face it lies in.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LimitSample {
    /// Limit position.
    pub point: Point3,
    /// First limit tangent (OpenSubdiv convention: along the vertex's first fan edge; along
    /// the crease for crease vertices). Not normalised.
    pub du: Vec3,
    /// Second limit tangent (`du × dv` points out of the surface). Not normalised.
    pub dv: Vec3,
    /// Root cage face: the first face of the vertex's fan.
    pub face: FaceId,
    /// Parameter of the point in `face`'s domain: the corner `(0,0)`, `(1,0)`, `(1,1)` or
    /// `(0,1)` of a quad; `(0,0)` of the vertex's own sub-domain for other faces.
    pub uv: [f64; 2],
}

/// Uniform refinement to `level` (0..=6), vertices moved to the limit surface.
#[derive(Clone, Debug)]
pub struct LimitMesh {
    /// Limit positions.
    pub positions: Vec<Point3>,
    /// Limit normals (`du × dv`, normalised).
    pub normals: Vec<Dir3>,
    /// Faces, CCW seen from outside.
    pub quads: Vec<[u32; 4]>,
    /// Root cage face of each quad (picking, highlights, B-rep tags).
    pub quad_face: Vec<FaceId>,
    /// The refinement level.
    pub level: u8,
}

/// Refines `level` times; returns the level and its (not limit-projected) points.
fn refine_to(cage: &SubdCage, level: u8) -> (Level, Vec<Point3>) {
    let (mut lv, mut pts) = Level::from_cage(cage);
    for _ in 0..level.min(MAX_LEVEL) {
        let child = lv.subdivide(&cage.opts);
        pts = lv.interpolate(&child, &cage.opts, &pts);
        lv = child;
    }
    (lv, pts)
}

/// The level [`refine`] actually produces for a requested `level`: clamped to
/// [`MAX_LEVEL`], and at least 1 for a cage with non-quad faces.
pub(crate) fn effective_level(cage: &SubdCage, level: u8) -> u8 {
    let all_quads = cage.faces.iter().flatten().all(|f| f.verts.len() == 4);
    if level == 0 && !all_quads {
        1
    } else {
        level.min(MAX_LEVEL)
    }
}

/// Uniform refinement to `level` (clamped to [`MAX_LEVEL`]) with every vertex on the limit
/// surface and exact limit normals. Level 0 of a cage with non-quad faces is returned at
/// level 1 (a quad mesh cannot hold n-gons).
pub fn refine(cage: &SubdCage, level: u8) -> LimitMesh {
    let level = effective_level(cage, level);
    let (lv, pts) = refine_to(cage, level);
    limit_mesh(&lv, &pts, level)
}

/// Parameter location of a refined quad: root face, sub-domain (n-gons) and the quad's frame
/// in that domain (corner `c` of the quad is at `frame.uv` of the unit square's corner `c`).
pub(crate) type QuadFrame = (FaceId, u8, Frame);

/// Uniform refinement one level at a time, keeping the [`QuadFrame`] of every face
/// (FRM-16: `SubdMesh::to_mesh_tol` measures each level and refines further only if needed).
pub(crate) struct Refiner<'a> {
    cage: &'a SubdCage,
    lv: Level,
    pts: Vec<Point3>,
    frames: Vec<Option<QuadFrame>>,
    level: u8,
}

impl<'a> Refiner<'a> {
    /// Level 0: the cage itself.
    pub fn new(cage: &'a SubdCage) -> Refiner<'a> {
        let (lv, pts) = Level::from_cage(cage);
        let frames = (0..lv.num_faces())
            .map(|f| (lv.face(f).len() == 4).then(|| (FaceId(lv.face_root[f]), 0, Frame::ROOT)))
            .collect();
        Refiner {
            cage,
            lv,
            pts,
            frames,
            level: 0,
        }
    }

    /// The current level.
    pub fn level(&self) -> u8 {
        self.level
    }

    /// Refines once more.
    pub fn step(&mut self) {
        let child = self.lv.subdivide(&self.cage.opts);
        self.pts = self.lv.interpolate(&child, &self.cage.opts, &self.pts);
        let mut next = vec![None; child.num_faces()];
        for (f, &at) in self.frames.iter().enumerate() {
            for j in 0..self.lv.face(f).len() {
                let c = self.lv.face_off[f] as usize + j;
                next[c] = Some(match at {
                    Some((face, sub, fr)) => (face, sub, fr.child(j)),
                    None => (FaceId(self.lv.face_root[f]), j as u8, Frame::ROOT),
                });
            }
        }
        self.frames = next;
        self.lv = child;
        self.level += 1;
    }

    /// The limit mesh of the current level (all faces must be quads: level ≥ 1, or a quad
    /// cage) and the frame of each quad.
    pub fn limit_mesh(&self) -> (LimitMesh, Vec<QuadFrame>) {
        let frames = self
            .frames
            .iter()
            .map(|x| x.unwrap_or((FaceId(0), 0, Frame::ROOT)))
            .collect();
        (limit_mesh(&self.lv, &self.pts, self.level), frames)
    }
}

/// [`refine`] plus the [`QuadFrame`] of every quad (FRM-16 chordal error estimate).
pub(crate) fn refine_framed(cage: &SubdCage, level: u8) -> (LimitMesh, Vec<QuadFrame>) {
    let level = effective_level(cage, level);
    let mut r = Refiner::new(cage);
    while r.level() < level {
        r.step();
    }
    r.limit_mesh()
}

fn limit_mesh(lv: &Level, pts: &[Point3], level: u8) -> LimitMesh {
    let lim = lv.limit(pts);
    let quads: Vec<[u32; 4]> = lv
        .face_verts
        .chunks_exact(4)
        .map(|q| [q[0], q[1], q[2], q[3]])
        .collect();
    let positions: Vec<Point3> = lim.iter().map(|l| l[0]).collect();
    let normals = normals(lv, &positions, &lim);
    LimitMesh {
        positions,
        normals,
        quads,
        quad_face: lv.face_root.iter().map(|&f| FaceId(f)).collect(),
        level,
    }
}

fn normals(lv: &Level, pos: &[Point3], lim: &[[Vec3; 3]]) -> Vec<Dir3> {
    (0..lv.nv)
        .into_par_iter()
        .with_min_len(4096)
        .map(|v| {
            let n = lim[v][1].cross(lim[v][2]);
            let len = n.length();
            if len > 1e-300 && len.is_finite() {
                return Dir3::new_unchecked(n / len);
            }
            // Degenerate tangents: area-weighted normal of the fan.
            let r = lv.ring_off[v] as usize..lv.ring_off[v + 1] as usize;
            let mut acc = Vec3::ZERO;
            for &f in &lv.ring_faces[r] {
                if f == crate::cage::NONE {
                    continue;
                }
                let fr = lv.face_off[f as usize] as usize..lv.face_off[f as usize + 1] as usize;
                let vs = &lv.face_verts[fr];
                for i in 0..vs.len() {
                    let a = pos[vs[i] as usize];
                    let b = pos[vs[(i + 1) % vs.len()] as usize];
                    acc += a.cross(b);
                }
            }
            let len = acc.length();
            if len > 1e-300 && len.is_finite() {
                Dir3::new_unchecked(acc / len)
            } else {
                Dir3::Z
            }
        })
        .collect()
}

/// Refined but *not* limit-projected cage points at `level` (clamped to [`MAX_LEVEL`]) and
/// the faces as vertex-index lists (oracle comparison). Level 0 is the cage itself in
/// ascending id order.
pub fn refine_points(cage: &SubdCage, level: u8) -> (Vec<Point3>, Vec<Vec<u32>>) {
    let (lv, pts) = refine_to(cage, level);
    let faces = (0..lv.num_faces())
        .map(|f| lv.face_verts[lv.face_off[f] as usize..lv.face_off[f + 1] as usize].to_vec())
        .collect();
    (pts, faces)
}

/// Limit position and tangents of every cage vertex (limit masks), in ascending `VertId`
/// order.
pub fn limit_of_vertices(cage: &SubdCage) -> Vec<LimitSample> {
    let (lv, pts) = Level::from_cage(cage);
    let lim = lv.limit(&pts);
    (0..lv.nv)
        .map(|v| {
            let s = lv.ring_off[v] as usize;
            let f = lv.ring_faces[s] as usize;
            let n = (lv.face_off[f + 1] - lv.face_off[f]) as usize;
            let uv = if n == 4 {
                [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]][lv.ring_local[s] as usize % 4]
            } else {
                [0.0, 0.0]
            };
            LimitSample {
                point: lim[v][0],
                du: lim[v][1],
                dv: lim[v][2],
                face: FaceId(lv.face_root[f]),
                uv,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests;
