//! How Form bodies are displayed: the tessellators and the control-frame overlay.
//!
//! - [`FormTessellator`] (registered for every Form body): the limit surface by uniform
//!   refinement with limit normals, and the limit curve of every cage edge.
//! - [`CageTessellator`]: the flat cage polygons and the cage edges. The open form uses it in
//!   [`FormDisplay::Box`](super::FormDisplay::Box) through the scene's per-body tessellators.
//! - [`control_frame`]: cage edges and vertices as RND-07 overlays.
//!
//! **Sub-ids.** In both meshes the face sub-id is the root `FaceId` (faces deleted from the
//! cage keep an empty range) and the edge sub-id is the `EdgeId`, so a pick means the same cage
//! element in every display mode.
//!
//! Everything here except [`control_frame`] runs in the scene adapter's "Display body" job.

use std::ops::Range;
use std::sync::Arc;

use amg_core::{Point3, Transform, Vec3};
use amg_doc::BodyGeom;
use amg_jobs::JobCtx;
use amg_render::{DepthMode, EdgeData, LineStyle, MeshData, OverlayList, PointStyle, Polyline};
use amg_subd::eval::{LimitMesh, refine};
use amg_subd::{EdgeId, FaceId, SHARPNESS_INFINITE, SubdCage, VertId};

use crate::scene::{
    BodyTessellator, DisplayGeometry, DisplayMesh, DisplayQuality, TessellateError,
};

/// Refinement level of a display quality: Preview 1, Normal 2, Fine 3.
pub const fn refine_level(q: DisplayQuality) -> u8 {
    match q {
        DisplayQuality::Preview => 1,
        DisplayQuality::Normal => 2,
        DisplayQuality::Fine => 3,
    }
}

/// Form bodies as their limit surface (see the module docs).
#[derive(Debug, Default, Clone, Copy)]
pub struct FormTessellator;

impl BodyTessellator for FormTessellator {
    fn handles(&self, geom: &BodyGeom) -> bool {
        matches!(geom, BodyGeom::Form(_))
    }

    fn tessellate(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError> {
        self.tessellate_display(geom, quality, ctx).map(|g| g.mesh)
    }

    fn tessellate_display(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayGeometry, TessellateError> {
        smooth_geometry(cage_of(geom)?, refine_level(quality), ctx)
    }

    fn depends_on_quality(&self) -> bool {
        true
    }
}

/// Form bodies as their flat control cage (see the module docs).
#[derive(Debug, Default, Clone, Copy)]
pub struct CageTessellator;

impl BodyTessellator for CageTessellator {
    fn handles(&self, geom: &BodyGeom) -> bool {
        matches!(geom, BodyGeom::Form(_))
    }

    fn tessellate(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError> {
        self.tessellate_display(geom, quality, ctx).map(|g| g.mesh)
    }

    fn tessellate_display(
        &self,
        geom: &BodyGeom,
        _quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayGeometry, TessellateError> {
        box_geometry(cage_of(geom)?, ctx)
    }
}

fn cage_of(geom: &BodyGeom) -> Result<&Arc<SubdCage>, TessellateError> {
    match geom {
        BodyGeom::Form(f) => Ok(f.cage()),
        _ => Err(TessellateError::Failed("not a Form body".into())),
    }
}

/// Elements handled between two cancellation checks.
const CHECK_EVERY: usize = 1 << 12;

fn idx(n: usize) -> u32 {
    // Cage ids are `u32` and the display levels multiply them by at most 64; a mesh that
    // saturates here is far beyond the device limit, which the upload rejects.
    u32::try_from(n).unwrap_or(u32::MAX)
}

/// Collects triangles per cage face into upload buffers rebased to `origin`.
struct MeshOut {
    data: MeshData,
    ranges: Vec<Range<u32>>,
}

impl MeshOut {
    fn new(cage: &SubdCage) -> MeshOut {
        let b = cage.bbox();
        MeshOut {
            data: MeshData {
                origin: if b.is_empty() {
                    Point3::ZERO
                } else {
                    b.center()
                },
                positions: Vec::new(),
                normals: Vec::new(),
                indices: Vec::new(),
                closed: cage.is_closed(),
            },
            ranges: Vec::with_capacity(cage.id_counters()[2] as usize),
        }
    }

    fn vertex(&mut self, p: Point3, n: Vec3) -> u32 {
        let i = idx(self.data.positions.len());
        self.data
            .positions
            .push((p - self.data.origin).as_vec3().to_array());
        self.data.normals.push(n.as_vec3().to_array());
        i
    }

    fn tri(&mut self, t: [u32; 3]) {
        self.data.indices.extend(t);
    }

    /// Ends face `f`: its range is every triangle since the last call, and the ids skipped
    /// since the previous face (deleted faces) get empty ranges.
    fn end_face(&mut self, f: FaceId) {
        let start = self.ranges.last().map_or(0, |r| r.end);
        self.ranges.resize(f.0 as usize, start..start);
        self.ranges.push(start..idx(self.data.indices.len() / 3));
    }

    fn finish(self) -> DisplayMesh {
        DisplayMesh {
            data: self.data,
            face_ranges: self.ranges,
        }
    }
}

/// Collects one polyline per cage edge.
struct EdgesOut {
    data: EdgeData,
    ids: Vec<u32>,
}

impl EdgesOut {
    fn new(origin: Point3) -> EdgesOut {
        EdgesOut {
            data: EdgeData {
                origin,
                points: Vec::new(),
                polylines: Vec::new(),
            },
            ids: Vec::new(),
        }
    }

    fn edge(&mut self, e: EdgeId, pts: impl Iterator<Item = Point3>) {
        let first = idx(self.data.points.len());
        let o = self.data.origin;
        self.data
            .points
            .extend(pts.map(|p| (p - o).as_vec3().to_array()));
        self.data.polylines.push(Polyline {
            first,
            len: idx(self.data.points.len()) - first,
            id: idx(self.ids.len()),
            closed: false,
        });
        self.ids.push(e.0);
    }
}

fn geometry(mesh: MeshOut, edges: EdgesOut) -> DisplayGeometry {
    DisplayGeometry {
        mesh: mesh.finish(),
        edges: Some(edges.data),
        edge_ids: Some(edges.ids),
    }
}

// ---- smooth ------------------------------------------------------------------------------

/// The refined limit mesh with the layout `amg_subd::eval` documents: the quad at corner `j` of
/// cage face `f` is `first[f] + j` at level 1, and quad `q` has the children `4q + j`. Corner 0
/// of a child is the parent's corner, corners 1 and 3 lie on the two sides that meet there.
struct Refined<'a> {
    cage: &'a SubdCage,
    mesh: LimitMesh,
    /// Level-1 quads before each face, by `FaceId` (`u32::MAX` for deleted ids).
    first: Vec<u32>,
}

impl<'a> Refined<'a> {
    fn new(cage: &'a SubdCage, level: u8) -> Refined<'a> {
        let mut first = vec![u32::MAX; cage.id_counters()[2] as usize];
        let mut n = 0;
        for f in cage.faces() {
            first[f.0 as usize] = n;
            n += idx(cage.face_vertices(f).len());
        }
        Refined {
            cage,
            mesh: refine(cage, level.max(1)),
            first,
        }
    }

    /// Quads per level-1 quad.
    fn per_corner(&self) -> u32 {
        1 << (2 * (u32::from(self.mesh.level) - 1))
    }

    /// The quads of face `f`.
    fn quads_of(&self, f: FaceId) -> Range<usize> {
        let k = self.per_corner();
        let first = self.first[f.0 as usize] * k;
        let n = idx(self.cage.face_vertices(f).len()) * k;
        first as usize..(first + n) as usize
    }

    /// The vertex at corner `j` of cage face `f`.
    fn corner(&self, f: FaceId, j: usize) -> u32 {
        // Child 0 keeps the parent's corner 0.
        let q = (self.first[f.0 as usize] + idx(j)) * self.per_corner();
        self.mesh.quads[q as usize][0]
    }

    /// The vertices along side `j` of cage face `f` (from its corner `j` to `j + 1`).
    fn side(&self, f: FaceId, j: usize, out: &mut Vec<u32>) {
        out.clear();
        let n = self.cage.face_vertices(f).len();
        out.push(self.corner(f, j));
        let first = self.first[f.0 as usize];
        let left = self.mesh.level - 1;
        self.walk(first + idx(j), 0, left, out);
        self.walk(first + idx((j + 1) % n), 3, left, out);
    }

    /// Appends the end points of the segments of side `s` of quad `q`, `left` levels above the
    /// mesh.
    fn walk(&self, q: u32, s: usize, left: u8, out: &mut Vec<u32>) {
        if left == 0 {
            out.push(self.mesh.quads[q as usize][(s + 1) % 4]);
            return;
        }
        self.walk(4 * q + idx(s), 0, left - 1, out);
        self.walk(4 * q + idx((s + 1) % 4), 3, left - 1, out);
    }
}

fn is_sharp_edge(cage: &SubdCage, e: EdgeId) -> bool {
    cage.edge_sharpness(e) >= SHARPNESS_INFINITE && cage.edge_faces(e).iter().all(Option::is_some)
}

/// Whether the limit surface has more than one tangent plane at cage vertex `v`: a corner, or a
/// crease through it. (The end of a single crease, a dart, is smooth.)
fn is_split_vertex(cage: &SubdCage, v: VertId) -> bool {
    if cage.vertex_sharpness(v) >= SHARPNESS_INFINITE {
        return true;
    }
    let edges = cage.vertex_edges(v);
    let sharp = edges.iter().filter(|&&e| is_sharp_edge(cage, e)).count();
    sharp > 0 && (sharp > 1 || cage.is_boundary_vertex(v))
}

/// The refined vertices where the surface normal differs between the cage faces that meet:
/// `refine` has one normal per vertex, so each face computes its own there.
fn split_vertices(r: &Refined<'_>) -> Vec<bool> {
    let mut split = vec![false; r.mesh.positions.len()];
    let mut side = Vec::new();
    for f in r.cage.faces() {
        let edges = r.cage.face_edges(f);
        let verts = r.cage.face_vertices(f);
        for (j, (&e, &v)) in edges.iter().zip(&verts).enumerate() {
            if is_split_vertex(r.cage, v) {
                split[r.corner(f, j) as usize] = true;
            }
            if is_sharp_edge(r.cage, e) {
                r.side(f, j, &mut side);
                for &p in &side[1..side.len() - 1] {
                    split[p as usize] = true;
                }
            }
        }
    }
    split
}

/// The one-sided normal at corner `c` of `quad`. The quad's own normal belongs to its middle,
/// half way to the opposite corner, so the corner's follows by linear extrapolation.
fn one_sided(m: &LimitMesh, split: &[bool], quad: &[u32; 4], c: usize) -> Vec3 {
    let p = |i: usize| m.positions[quad[i] as usize];
    let n = (p(2) - p(0)).cross(p(3) - p(1)).normalize_or_zero();
    let opposite = quad[(c + 2) % 4] as usize;
    if split[opposite] {
        n
    } else {
        (n * 2.0 - m.normals[opposite].get()).normalize_or_zero()
    }
}

/// The limit surface of `cage` at refinement `level` (at least 1).
///
/// # Errors
/// [`TessellateError::Cancelled`].
fn smooth_geometry(
    cage: &SubdCage,
    level: u8,
    ctx: &JobCtx,
) -> Result<DisplayGeometry, TessellateError> {
    ctx.checkpoint()?;
    let r = Refined::new(cage, level);
    ctx.checkpoint()?;
    let split = split_vertices(&r);
    let mut out = MeshOut::new(cage);
    // Vertices are shared inside a cage face only (the face id is a vertex attribute):
    // `local[v]` is valid while `owner[v]` is the current face.
    let mut owner = vec![u32::MAX; r.mesh.positions.len()];
    let mut local = vec![0u32; r.mesh.positions.len()];
    // Split vertices of the current face and the sum of their one-sided normals.
    let mut sums: Vec<(u32, Vec3)> = Vec::new();
    for (n, f) in cage.faces().enumerate() {
        if n % CHECK_EVERY == 0 {
            ctx.checkpoint()?;
        }
        sums.clear();
        for q in r.quads_of(f) {
            let quad = r.mesh.quads[q];
            let corners: [u32; 4] = std::array::from_fn(|c| {
                let v = quad[c] as usize;
                if owner[v] != f.0 {
                    owner[v] = f.0;
                    local[v] = out.vertex(r.mesh.positions[v], r.mesh.normals[v].get());
                    if split[v] {
                        sums.push((local[v], Vec3::ZERO));
                    }
                }
                if split[v]
                    && let Some(s) = sums.iter_mut().find(|s| s.0 == local[v])
                {
                    s.1 += one_sided(&r.mesh, &split, &quad, c);
                }
                local[v]
            });
            let [a, b, c, d] = corners;
            out.tri([a, b, c]);
            out.tri([a, c, d]);
        }
        for &(v, sum) in &sums {
            let n = sum.normalize_or_zero();
            if n != Vec3::ZERO {
                out.data.normals[v as usize] = n.as_vec3().to_array();
            }
        }
        out.end_face(f);
    }
    let mut edges = EdgesOut::new(out.data.origin);
    let mut side = Vec::new();
    for (n, e) in cage.edges().enumerate() {
        if n % CHECK_EVERY == 0 {
            ctx.checkpoint()?;
        }
        let Some(f) = cage.edge_faces(e).into_iter().flatten().next() else {
            continue;
        };
        let Some(j) = cage.face_edges(f).iter().position(|&x| x == e) else {
            continue;
        };
        r.side(f, j, &mut side);
        edges.edge(e, side.iter().map(|&v| r.mesh.positions[v as usize]));
    }
    Ok(geometry(out, edges))
}

// ---- box ---------------------------------------------------------------------------------

/// The flat polygons of `cage`.
///
/// # Errors
/// [`TessellateError::Cancelled`].
fn box_geometry(cage: &SubdCage, ctx: &JobCtx) -> Result<DisplayGeometry, TessellateError> {
    let mut out = MeshOut::new(cage);
    for (k, f) in cage.faces().enumerate() {
        if k % CHECK_EVERY == 0 {
            ctx.checkpoint()?;
        }
        let pts: Vec<Point3> = cage
            .face_vertices(f)
            .iter()
            .map(|&v| cage.position(v))
            .collect();
        let n = pts.len();
        // Newell normal: well defined for polygons that are not planar.
        let normal = (0..n)
            .map(|i| (pts[i] - pts[0]).cross(pts[(i + 1) % n] - pts[0]))
            .sum::<Vec3>()
            .normalize_or(Vec3::Z);
        let v: Vec<u32> = pts.iter().map(|&p| out.vertex(p, normal)).collect();
        let faces_out = |a: usize, b: usize, c: usize| {
            (pts[b] - pts[a]).cross(pts[c] - pts[a]).dot(normal) >= 0.0
        };
        match n {
            3 => out.tri([v[0], v[1], v[2]]),
            // The diagonal that keeps both triangles facing out (concave quads have only one).
            4 if faces_out(0, 1, 2) && faces_out(0, 2, 3) => {
                out.tri([v[0], v[1], v[2]]);
                out.tri([v[0], v[2], v[3]]);
            }
            4 => {
                out.tri([v[1], v[2], v[3]]);
                out.tri([v[1], v[3], v[0]]);
            }
            _ => {
                let centre = pts.iter().copied().sum::<Point3>() / n as f64;
                let c = out.vertex(centre, normal);
                for i in 0..n {
                    out.tri([c, v[i], v[(i + 1) % n]]);
                }
            }
        }
        out.end_face(f);
    }
    ctx.checkpoint()?;
    let mut edges = EdgesOut::new(out.data.origin);
    for e in cage.edges() {
        edges.edge(
            e,
            cage.edge_vertices(e).map(|v| cage.position(v)).into_iter(),
        );
    }
    Ok(geometry(out, edges))
}

// ---- control frame -----------------------------------------------------------------------

/// Linear RGBA colours of the control frame.
pub mod colors {
    /// Cage edges.
    pub const EDGE: [f32; 4] = [0.05, 0.30, 0.95, 1.0];
    /// Creased cage edges.
    pub const CREASE: [f32; 4] = [0.95, 0.45, 0.05, 1.0];
    /// Cage vertices.
    pub const VERTEX: [f32; 4] = [0.02, 0.10, 0.45, 1.0];
}

/// Opacity of the parts of the frame behind the body.
const HIDDEN_ALPHA: f32 = 0.25;
/// Diameter of the cage vertices, px.
const VERTEX_PX: f32 = 6.0;

/// Adds the cage of one displayed instance (`world`: body → world): its vertices, and with
/// `edges` its edges too (Box mode draws those with the body).
pub fn control_frame(out: &mut OverlayList, cage: &SubdCage, world: &Transform, edges: bool) {
    let depth = DepthMode::XRay {
        hidden_alpha: HIDDEN_ALPHA,
    };
    let at = |v: VertId| world.transform_point3(cage.position(v));
    if edges {
        for e in cage.edges() {
            let creased = cage.edge_sharpness(e) > 0.0;
            let style = LineStyle {
                width_px: if creased { 2.5 } else { 1.5 },
                color: if creased {
                    colors::CREASE
                } else {
                    colors::EDGE
                },
                dash: None,
                depth,
            };
            out.polyline(&cage.edge_vertices(e).map(at), style, None);
        }
    }
    let pts: Vec<Point3> = cage.vertices().map(at).collect();
    out.points(
        &pts,
        PointStyle {
            size_px: VERTEX_PX,
            color: colors::VERTEX,
            depth,
        },
        None,
    );
}
