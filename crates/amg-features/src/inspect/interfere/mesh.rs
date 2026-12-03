//! The mesh–mesh pair test (S05 §5 step 2): contact from the exact triangle–triangle distance
//! over the triangles inside the common box, containment by the winding number, the shared
//! volume from MESH-05's Manifold intersection.

use std::sync::Arc;

use amg_core::{Aabb3, Dir3, Plane, Point3, Tolerance, Transform, Vec3, Volume};
use amg_jobs::JobCtx;
use amg_mesh::{
    BoolOp, BoolOpts, Bvh, BvhOpts, FaceId, IndexedMesh, KeepSide, MeshBody, MeshError,
    PlaneCutOpts, plane_cut,
};
use rayon::prelude::*;

use super::{Contact, InterferenceOpts};
use crate::inspect::InspectError;
use crate::inspect::cache::{Derived, derived};
use crate::inspect::measure::Exactness;
use crate::inspect::measure::prims::tri_tri;

/// Candidate triangles of one side handled per parallel chunk.
const CHUNK: usize = 256;
/// Most touching faces per side sampled by the geometric overlap test.
const MAX_SAMPLES: usize = 64;

/// A mesh body (or the tessellation of a solid) ready for pair tests.
#[derive(Debug)]
pub(super) struct MeshSide {
    body: MeshBody,
    to_world: Transform,
    from_world: Transform,
    derived: Arc<Derived>,
    /// Closed, and every edge used once in each direction.
    closed: bool,
    /// `Some(d)` when this is a solid tessellated with deflection `d`.
    deflection: Option<f64>,
    /// The placement mirrors (triangles must be flipped to stay outward in world space).
    mirrored: bool,
}

impl MeshSide {
    pub(super) fn new(
        body: MeshBody,
        to_world: Transform,
        deflection: Option<f64>,
        ctx: &JobCtx,
    ) -> Result<MeshSide, InspectError> {
        let det = to_world.matrix3.determinant();
        if !(det.is_finite() && det.abs() > 1e-300) || !to_world.translation.is_finite() {
            return Err(InspectError::Degenerate("singular body placement"));
        }
        let derived = derived(&body, ctx)?;
        let closed = derived.watertight(ctx)?;
        Ok(MeshSide {
            from_world: to_world.inverse(),
            mirrored: det < 0.0,
            body,
            to_world,
            derived,
            closed,
            deflection,
        })
    }

    fn mesh(&self) -> &IndexedMesh {
        self.body.mesh()
    }

    fn world_tri(&self, f: u32) -> [Point3; 3] {
        let m = self.mesh();
        m.tris[f as usize].map(|v| self.to_world.transform_point3(m.positions[v as usize]))
    }

    /// The faces whose world triangle box meets `roi`, with their world corners, by face id.
    fn candidates(&self, roi: &Aabb3) -> Vec<(u32, [Point3; 3])> {
        let local = roi.transformed(&self.from_world);
        let mut faces: Vec<FaceId> = Vec::new();
        self.derived.spatial.faces_in_aabb(&local, &mut faces);
        faces
            .into_iter()
            .filter_map(|f| {
                let t = self.world_tri(f.0);
                let lo = t[0].min(t[1]).min(t[2]);
                let hi = t[0].max(t[1]).max(t[2]);
                (lo.cmple(roi.max).all() && roi.min.cmple(hi).all()).then_some((f.0, t))
            })
            .collect()
    }

    /// The world bounds of the mesh (conservative).
    pub(super) fn world_bounds(&self) -> Aabb3 {
        Aabb3::from_points(self.mesh().positions.iter().copied()).transformed(&self.to_world)
    }

    /// Whether world point `p` lies inside this closed mesh, at least `tol` from its surface
    /// (exact winding number: the point may be close to the surface).
    fn strictly_inside(&self, p: Point3, tol: f64) -> bool {
        if !self.closed {
            return false;
        }
        let q = self.from_world.transform_point3(p);
        let s = &self.derived.spatial;
        // Distances in body space: the placement may scale, so compare in world space.
        let near = s.closest_point(q, f64::INFINITY);
        if let Some(c) = near {
            let w = self.to_world.transform_point3(c.point);
            if w.distance(p) <= tol {
                return false;
            }
        }
        s.winding_number_exact(q) > 0.5
    }

    /// The mesh in world space, outward oriented (for the Manifold intersection).
    fn world_mesh(&self) -> Result<IndexedMesh, InspectError> {
        let m = self.mesh();
        let positions = m
            .positions
            .iter()
            .map(|&p| self.to_world.transform_point3(p))
            .collect();
        let tris = if self.mirrored {
            m.tris.iter().map(|&[a, b, c]| [a, c, b]).collect()
        } else {
            m.tris.clone()
        };
        Ok(IndexedMesh::new(positions, tris)?)
    }

    /// The part of this closed mesh inside the world box `r`, closed by capped plane cuts
    /// (MESH-09), in world space and outward oriented. `Ok(None)`: nothing is inside.
    ///
    /// # Errors
    /// [`InspectError::Degenerate`] when a cap does not close (the caller then intersects the
    /// whole meshes), mesh errors, cancellation.
    fn crop(&self, r: &Aabb3, ctx: &JobCtx) -> Result<Option<IndexedMesh>, InspectError> {
        let m = self.to_world.matrix3;
        let t = self.to_world.translation;
        let mut cur: Option<IndexedMesh> = None;
        for axis in 0..3 {
            for (bound, keep_above) in [(r.min[axis], true), (r.max[axis], false)] {
                // World plane e_axis · x = bound, in body space: (Mᵀe) · x = bound − e · t.
                let mut e = Vec3::ZERO;
                e[axis] = 1.0;
                let n = m.transpose() * e;
                let len = n.length();
                if !(len > 0.0 && len.is_finite()) {
                    return Err(InspectError::Degenerate("singular body placement"));
                }
                let normal = n / len;
                let d = (bound - e.dot(t)) / len;
                let mesh = cur.as_ref().unwrap_or_else(|| self.mesh());
                let (lo, hi) = mesh
                    .positions
                    .iter()
                    .map(|p| normal.dot(*p) - d)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| {
                        (lo.min(s), hi.max(s))
                    });
                let (inside, outside) = if keep_above { (lo, hi) } else { (-hi, -lo) };
                if inside >= 0.0 {
                    continue; // all on the kept side
                }
                if outside <= 0.0 {
                    return Ok(None); // all removed
                }
                let opts = PlaneCutOpts {
                    plane: Plane::from_normal(normal * d, Dir3::new_unchecked(normal)),
                    keep: if keep_above {
                        KeepSide::Positive
                    } else {
                        KeepSide::Negative
                    },
                    cap: true,
                    snap_tolerance: 0.0,
                };
                let res = plane_cut(mesh, &opts, ctx)?;
                if res.open_loops > 0 {
                    return Err(InspectError::Degenerate("a crop cap did not close"));
                }
                let kept = if keep_above {
                    res.positive
                } else {
                    res.negative
                };
                match kept {
                    Some(k) => cur = Some(k),
                    None => return Ok(None),
                }
            }
        }
        let local = cur.unwrap_or_else(|| self.mesh().clone());
        let positions = local
            .positions
            .iter()
            .map(|&p| self.to_world.transform_point3(p))
            .collect();
        let tris = if self.mirrored {
            local.tris.iter().map(|&[a, b, c]| [a, c, b]).collect()
        } else {
            local.tris
        };
        Ok(Some(IndexedMesh::new(positions, tris)?))
    }

    /// `|volume|` of the closed mesh in world space.
    fn world_volume(&self) -> f64 {
        (self.mesh().signed_volume() * self.to_world.matrix3.determinant()).abs()
    }
}

/// The result of one pair test.
#[derive(Debug)]
pub(super) struct PairOutcome {
    pub(super) contact: Contact,
    pub(super) at: Option<Point3>,
    pub(super) region: Option<Arc<IndexedMesh>>,
    pub(super) no_volume: Option<String>,
}

/// What the triangle tests found.
#[derive(Debug, Default)]
pub(super) struct SurfaceContact {
    /// Some triangle pair is within the tolerance; the witness of the lowest pair.
    pub(super) witness: Option<Point3>,
    /// An edge of one side crosses the inside of a face of the other.
    pub(super) crossing: bool,
    /// Candidates of A (indices into the candidate list) that touch B.
    pub(super) a_hits: Vec<usize>,
    /// Candidates of B that touch A.
    pub(super) b_hits: Vec<usize>,
}

/// Unit normal of a triangle, `None` when degenerate.
fn normal(t: &[Point3; 3]) -> Option<Vec3> {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let l = n.length();
    (l > 1e-300 && l.is_finite()).then(|| n / l)
}

/// An edge of `t` crosses the inside of `s`: its ends lie farther than `tol` on opposite sides
/// of `s`'s plane, and the crossing point lies inside `s` farther than `tol` from its edges.
pub(super) fn edge_crosses_face(t: &[Point3; 3], s: &[Point3; 3], tol: f64) -> bool {
    let Some(n) = normal(s) else {
        return false;
    };
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        let (p, q) = (t[i], t[j]);
        let dp = n.dot(p - s[0]);
        let dq = n.dot(q - s[0]);
        if !((dp < -tol && dq > tol) || (dp > tol && dq < -tol)) {
            continue;
        }
        let x = p + (q - p) * (dp / (dp - dq));
        let inside = [(0, 1), (1, 2), (2, 0)].iter().all(|&(a, b)| {
            let e = s[b] - s[a];
            let m = n.cross(e);
            let len = m.length();
            len > 0.0 && m.dot(x - s[a]) / len > tol
        });
        if inside {
            return true;
        }
    }
    false
}

/// Contact between two lists of world triangles.
pub(super) fn surface_contact(
    a: &[[Point3; 3]],
    b: &[[Point3; 3]],
    tol: f64,
    ctx: &JobCtx,
) -> Result<SurfaceContact, InspectError> {
    if a.is_empty() || b.is_empty() {
        return Ok(SurfaceContact::default());
    }
    let tri_box = |t: &[Point3; 3]| Aabb3 {
        min: t[0].min(t[1]).min(t[2]),
        max: t[0].max(t[1]).max(t[2]),
    };
    let b_boxes: Vec<Aabb3> = b.iter().map(|t| tri_box(t).expanded(tol)).collect();
    let bvh = Bvh::build(&b_boxes, &BvhOpts::default(), ctx)?;
    let tol_sq = tol * tol;
    struct Part {
        witness: Option<(usize, usize, Point3)>,
        crossing: bool,
        a_hits: Vec<usize>,
        b_hits: Vec<usize>,
    }
    let parts: Vec<Part> = a
        .par_chunks(CHUNK)
        .enumerate()
        .map(|(c, chunk)| {
            let mut part = Part {
                witness: None,
                crossing: false,
                a_hits: Vec::new(),
                b_hits: Vec::new(),
            };
            if ctx.is_cancelled() {
                return part;
            }
            let mut hits: Vec<u32> = Vec::new();
            for (k, ta) in chunk.iter().enumerate() {
                let ia = c * CHUNK + k;
                hits.clear();
                bvh.query_aabb(&tri_box(ta), &mut |j| hits.push(j));
                hits.sort_unstable();
                let mut touched = false;
                for &j in &hits {
                    let ib = j as usize;
                    let tb = &b[ib];
                    let d = tri_tri(ta, tb);
                    if d.dist_sq > tol_sq {
                        continue;
                    }
                    touched = true;
                    part.b_hits.push(ib);
                    if part.witness.is_none() {
                        part.witness = Some((ia, ib, (d.a + d.b) * 0.5));
                    }
                    if !part.crossing
                        && (edge_crosses_face(ta, tb, tol) || edge_crosses_face(tb, ta, tol))
                    {
                        part.crossing = true;
                    }
                }
                if touched {
                    part.a_hits.push(ia);
                }
            }
            part
        })
        .collect();
    ctx.checkpoint()?;
    let mut out = SurfaceContact::default();
    for p in parts {
        if out.witness.is_none() {
            out.witness = p.witness.map(|(_, _, w)| w);
        }
        out.crossing |= p.crossing;
        out.a_hits.extend(p.a_hits);
        out.b_hits.extend(p.b_hits);
    }
    out.b_hits.sort_unstable();
    out.b_hits.dedup();
    Ok(out)
}

/// A point just inside `side` behind world triangle `t` (by a small fraction of its size,
/// at least `10·tol`), `None` for a degenerate triangle.
fn inner_point(side: &MeshSide, t: &[Point3; 3], tol: f64) -> Option<Point3> {
    let mut n = normal(t)?;
    if side.mirrored {
        // World triangles of a mirrored placement face inward.
        n = -n;
    }
    let size = (t[1] - t[0]).length().max((t[2] - t[0]).length());
    let delta = (1e-4 * size).max(10.0 * tol);
    let c = (t[0] + t[1] + t[2]) / 3.0;
    Some(c - n * delta)
}

/// Geometric decision without a volume: a crossing, or a point just inside a touching face of
/// one closed body that lies inside the other.
fn overlaps_without_volume(
    sa: &MeshSide,
    sb: &MeshSide,
    a: &[(u32, [Point3; 3])],
    b: &[(u32, [Point3; 3])],
    hits: &SurfaceContact,
    tol: f64,
    ctx: &JobCtx,
) -> Result<bool, InspectError> {
    if hits.crossing {
        return Ok(true);
    }
    for (this, other, list, idx) in [(sa, sb, a, &hits.a_hits), (sb, sa, b, &hits.b_hits)] {
        if !(this.closed && other.closed) {
            continue;
        }
        // At most MAX_SAMPLES evenly spread touching faces (each test is linear in the faces).
        let step = idx.len().div_ceil(MAX_SAMPLES).max(1);
        for &i in idx.iter().step_by(step) {
            ctx.checkpoint()?;
            if let Some(p) = inner_point(this, &list[i].1, tol)
                && other.strictly_inside(p, tol)
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn exactness(sa: &MeshSide, sb: &MeshSide) -> Exactness {
    match (sa.deflection, sb.deflection) {
        (None, None) => Exactness::Exact,
        (x, y) => Exactness::Tessellated {
            deflection: x.unwrap_or(0.0).max(y.unwrap_or(0.0)),
        },
    }
}

/// Why no volume can be computed for this pair, if so.
fn volume_blocker(sa: &MeshSide, sb: &MeshSide, opts: &InterferenceOpts) -> Option<String> {
    if !opts.compute_volume {
        return Some("volume not requested".into());
    }
    if !(sa.closed && sb.closed) {
        return Some("the volume needs closed meshes (repair the mesh first)".into());
    }
    None
}

/// `A ∩ B` through Manifold, in world space.
///
/// `A ∩ B` lies inside the common box `roi` of the two bodies, so both are first cropped to
/// `roi` grown by a margin (capped plane cuts keep them closed; the cut planes stay off the
/// shared volume, so their new vertices are not part of it) and only the local pieces go to
/// Manifold: a few thousand triangles instead of every triangle of both bodies. If a crop cap
/// does not close, the whole meshes are intersected.
fn intersection(
    sa: &MeshSide,
    sb: &MeshSide,
    roi: &Aabb3,
    tol: f64,
    ctx: &JobCtx,
) -> Result<IndexedMesh, InspectError> {
    let margin = 1e-3 * roi.diagonal() + 10.0 * tol + 1e-6;
    let grown = roi.expanded(margin);
    let crops = sa
        .crop(&grown, ctx)
        .and_then(|a| Ok((a, sb.crop(&grown, ctx)?)));
    let opts = BoolOpts::default();
    match crops {
        Ok((Some(a), Some(b))) => {
            match amg_mesh::boolean(BoolOp::Intersection, &a, &b, &opts, ctx) {
                Ok((m, _)) => return Ok(m),
                Err(e @ (MeshError::BackendUnavailable | MeshError::Cancelled)) => {
                    return Err(e.into());
                }
                // A crop Manifold refuses: intersect the whole meshes below.
                Err(_) => {}
            }
        }
        // One body has nothing inside the box: they share no volume.
        Ok(_) => return Ok(IndexedMesh::default()),
        Err(e) if super::e_is_cancel(&e) => return Err(e),
        Err(_) => {}
    }
    let (a, b) = (sa.world_mesh()?, sb.world_mesh()?);
    let (m, _) = amg_mesh::boolean(BoolOp::Intersection, &a, &b, &opts, ctx)?;
    Ok(m)
}

fn region_center(m: &IndexedMesh) -> Option<Point3> {
    let b = Aabb3::from_points(m.positions.iter().copied());
    (!b.is_empty()).then(|| b.center())
}

/// The pair test of two meshes. `None`: no contact.
pub(super) fn pair(
    sa: &MeshSide,
    sb: &MeshSide,
    opts: &InterferenceOpts,
    ctx: &JobCtx,
) -> Result<Option<PairOutcome>, InspectError> {
    let tol = opts.tolerance;
    let t = Tolerance {
        linear: tol,
        ..Tolerance::DEFAULT
    };
    let (ba, bb) = (sa.world_bounds(), sb.world_bounds());
    if !ba.intersects(&bb, &t) {
        return Ok(None);
    }
    let roi = Aabb3 {
        min: ba.min.max(bb.min),
        max: ba.max.min(bb.max),
    }
    .expanded(tol);
    let ca = sa.candidates(&roi);
    let cb = sb.candidates(&roi);
    ctx.checkpoint()?;
    let ta: Vec<[Point3; 3]> = ca.iter().map(|c| c.1).collect();
    let tb: Vec<[Point3; 3]> = cb.iter().map(|c| c.1).collect();
    let hits = surface_contact(&ta, &tb, tol, ctx)?;
    let exact = exactness(sa, sb);
    let blocker = volume_blocker(sa, sb, opts);

    let Some(witness) = hits.witness else {
        // No surface contact: one closed body may lie inside the other.
        for (inner, outer, inner_box, outer_box) in [(sa, sb, ba, bb), (sb, sa, bb, ba)] {
            let inside_box = inner_box.min.cmpge(outer_box.min - Vec3::splat(tol)).all()
                && inner_box.max.cmple(outer_box.max + Vec3::splat(tol)).all();
            let Some(&v) = inner.mesh().positions.first() else {
                continue;
            };
            if !(inside_box && outer.closed) {
                continue;
            }
            let p = inner.to_world.transform_point3(v);
            // No surface contact, so the vertex is off `outer`'s surface by more than `tol`.
            if outer
                .derived
                .spatial
                .winding_number_exact(outer.from_world.transform_point3(p))
                <= 0.5
            {
                continue;
            }
            let (volume, region, no_volume) = if !opts.compute_volume {
                (None, None, Some("volume not requested".to_owned()))
            } else if inner.closed {
                let region = if opts.keep_regions {
                    Some(Arc::new(inner.world_mesh()?))
                } else {
                    None
                };
                (Some(Volume::mm3(inner.world_volume())), region, None)
            } else {
                (
                    None,
                    None,
                    Some("the volume needs closed meshes (repair the mesh first)".to_owned()),
                )
            };
            return Ok(Some(PairOutcome {
                contact: Contact::Interfering {
                    volume,
                    exactness: exact,
                },
                at: Some(inner_box.center()),
                region,
                no_volume,
            }));
        }
        return Ok(None);
    };

    // Surface contact: the shared volume decides when it can be computed.
    let mut no_volume = blocker;
    if no_volume.is_none() {
        match intersection(sa, sb, &roi, tol, ctx) {
            Ok(m) => {
                let v = m.signed_volume();
                if v > opts.touch_volume {
                    let at = region_center(&m).or(Some(witness));
                    return Ok(Some(PairOutcome {
                        contact: Contact::Interfering {
                            volume: Some(Volume::mm3(v)),
                            exactness: exact,
                        },
                        at,
                        region: opts.keep_regions.then(|| Arc::new(m)),
                        no_volume: None,
                    }));
                }
                return Ok(Some(PairOutcome {
                    contact: Contact::Touching,
                    at: Some(witness),
                    region: None,
                    no_volume: None,
                }));
            }
            Err(InspectError::Mesh(MeshError::BackendUnavailable)) => {
                no_volume = Some("the mesh boolean backend (Manifold) is not in this build".into());
            }
            Err(e) if super::e_is_cancel(&e) => return Err(e),
            Err(e) => no_volume = Some(format!("the intersection failed: {e}")),
        }
    }
    let contact = if overlaps_without_volume(sa, sb, &ca, &cb, &hits, tol, ctx)? {
        Contact::Interfering {
            volume: None,
            exactness: exact,
        }
    } else {
        Contact::Touching
    };
    let interfering = contact.is_interfering();
    Ok(Some(PairOutcome {
        contact,
        at: Some(witness),
        region: None,
        no_volume: if interfering { no_volume } else { None },
    }))
}
