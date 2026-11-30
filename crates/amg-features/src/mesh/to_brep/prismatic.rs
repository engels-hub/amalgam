//! MESH-25: the **prismatic** conversion: a fitted analytic surface per face of the part,
//! trimmed by the intersections of neighbouring surfaces and sewn into a solid.
//!
//! Pipeline (all inside the caller's job: progress and cancellation in every stage):
//! 1. **Planar regions.** The mesh is welded by bit-equality and split into the MESH-13
//!    coplanar regions ([`planar_faces`]). These are the units of everything below: a
//!    tessellated cylinder is one planar region per facet strip.
//! 2. **Smooth patches (MESH-12).** [`segment_face_groups`] on a copy with
//!    [`SMOOTH_ANGLE`] and no small-group merging: a group is a patch of triangles joined
//!    across edges whose dihedral angle is below the threshold, so sharp edges separate
//!    patches and a plane, its tangent fillet and the next plane share one.
//! 3. **Primitive extraction (MESH-24).** Inside each patch with at least
//!    [`MIN_CURVED_REGIONS`] planar regions, greedily: fit a cylinder, cone, sphere and torus
//!    ([`fit_primitive`], seeded RANSAC + Levenberg–Marquardt) to the vertices of the patch's
//!    remaining regions, refit on the regions it explains, and keep the planar regions whose
//!    corners all lie within `fit_tolerance` of the refined surface and whose triangle normals
//!    are within [`NORMAL_ANGLE`] of it (one orientation). The largest connected set of at
//!    least [`MIN_CURVED_REGIONS`] regions (by area; a later kind must be 2 % larger)
//!    becomes one curved face region; repeat until no fit is accepted. Every planar region
//!    left over is a plane. Leftover planes inside a curved patch that meet another leftover
//!    plane at a dihedral angle below [`SMOOTH_ANGLE`] are **facets**: the fallback where no
//!    analytic surface fits (no B-spline surface is fitted).
//! 4. **Edges.** The boundary of each face region is traced on the mesh (topologically, by
//!    rotating around each vertex inside the region) and cut into chains at *corners*:
//!    vertices where three or more regions (or the open rim) meet, or where a region touches
//!    itself. Each chain is shared by the two regions it separates. Corners are snapped to the
//!    common point of their surfaces, chain vertices to the intersection of the two surfaces
//!    (damped Gauss–Newton). A chain becomes a straight line, a circle (arc) or, for other
//!    intersection curves, a C¹ cubic B-spline through the snapped points with the
//!    intersection's tangents (refined at segment midpoints until it is within 1 % of
//!    `fit_tolerance` of the intersection). Lines and circles are used only when every sample
//!    of the curve lies within `fit_tolerance` of both surfaces.
//! 5. **B-rep.** One `make_face` (BREP-03) per region on its analytic surface, bounded by its
//!    loops (a plane region whose outline touches itself gives several faces), in parallel;
//!    `sew` (BREP-10) with `make_solid` for a closed mesh; the result is checked (BRepCheck).
//!    Both faces of an edge use the same curve, so the sewing tolerance only has to cover the
//!    kernel's projection of the pcurves.
//!
//! Plain functions over `amg-mesh` / `amg-brep` types (no `amg-doc` types), testable without a
//! document; steps 1–4 ([`prismatic_faces`]) need no kernel.

use std::collections::HashMap;

use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg, FaceBounds, Surface, Tag};
use amg_brep::{BrepKernel, CheckOpts, OpResult, SewOpts};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{
    FaceId, FitOpts, IndexedMesh, Primitive, PrimitiveKind, SegmentOpts, fit_primitive,
    segment_face_groups,
};
use rayon::prelude::*;

use super::{ConvertOpts, MeshFeatureError, NONE, cancelled, face_sources, planar_faces};

/// Largest dihedral angle (rad) between two triangles of one smooth patch (step 2): 30°, the
/// MESH-12 default. Facet strips of a tessellated curved surface meet at less; the faces of a
/// polygonal prism with fewer than 12 sides meet at more.
pub const SMOOTH_ANGLE: f64 = 30.0 * std::f64::consts::PI / 180.0;
/// Largest angle (rad) between a triangle's normal and the fitted surface's normal at the
/// triangle's centroid (step 3): 30°.
pub const NORMAL_ANGLE: f64 = 30.0 * std::f64::consts::PI / 180.0;
/// Fewest planar regions (facet strips) of a curved face (step 3). Two strips are not enough:
/// any two adjacent planar regions have their corners on three parallel lines, and a cylinder
/// passes through any three.
pub const MIN_CURVED_REGIONS: usize = 3;
/// A more complex primitive kind replaces a simpler one only with this much more area.
const TIE: f64 = 0.02;
/// Curved kinds in order of preference: on a tie (a band of one row of facets has its corners
/// on two circles, which a cylinder or cone, a sphere and tori all pass through) the ruled
/// surface wins.
const CURVED_KINDS: [PrimitiveKind; 4] = [
    PrimitiveKind::Cylinder,
    PrimitiveKind::Cone,
    PrimitiveKind::Sphere,
    PrimitiveKind::Torus,
];

/// One face region of the prismatic conversion: an analytic surface and the planar regions
/// (MESH-13) it covers.
#[derive(Clone, Debug, PartialEq)]
pub struct FittedRegion {
    /// The fitted surface (a plane for a leftover planar region).
    pub primitive: Primitive,
    /// True for a planar facet of a curved patch that no analytic surface fit (fallback).
    pub facet: bool,
    /// Triangles of the region.
    pub triangles: usize,
    /// MESH-13 planar regions merged into it (1 for a plane).
    pub planar_regions: usize,
}

/// One face to build: the region, its surface and its loops of shared edge curves.
#[derive(Clone, Debug, PartialEq)]
pub struct FittedFace {
    /// Index into [`PrismaticFaces::regions`].
    pub region: u32,
    /// The analytic surface.
    pub surface: Surface,
    /// `Loops` (outer first for a plane), or `Natural` for a closed sphere or torus without
    /// boundary.
    pub bounds: FaceBounds,
    /// `make_face` tolerance, mm: twice the largest distance of an edge sample from its
    /// surfaces, at least 1e-6.
    pub tolerance: f64,
    /// A point of the fitted surface inside the face (the foot of the centroid of the region's
    /// largest triangle) for curved faces: one loop on a closed surface bounds two faces, and
    /// the built face must be the one containing it. `None` for planes.
    pub probe: Option<Point3>,
}

/// The curve type of an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EdgeCurve {
    /// Straight line.
    Line,
    /// Circle or circular arc.
    Circle,
    /// Cubic B-spline through the snapped intersection points.
    BSpline,
}

/// The faces of a prismatic conversion, ready for the kernel ([`prismatic_faces`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PrismaticFaces {
    /// The face regions, ordered by their first planar region (MESH-13 order).
    pub regions: Vec<FittedRegion>,
    /// The faces (one per region unless a plane region's outline touches itself).
    pub faces: Vec<FittedFace>,
    /// Region of every input triangle (`u32::MAX` for a dropped triangle with a repeated
    /// corner).
    pub region_of_tri: Vec<u32>,
    /// Edges with a single triangle (0 for a closed mesh).
    pub open_edges: usize,
    /// The curve type of every edge (chain between two regions).
    pub edges: Vec<EdgeCurve>,
    /// MESH-13 planar regions of the mesh.
    pub planar_regions: usize,
    /// Largest distance of an edge sample from the surfaces it lies on, mm.
    pub max_residual: f64,
}

impl PrismaticFaces {
    /// True for a closed mesh (no open edge).
    pub fn is_closed(&self) -> bool {
        self.open_edges == 0
    }

    /// Number of faces whose surface is of `kind`.
    pub fn faces_of_kind(&self, kind: PrimitiveKind) -> usize {
        self.faces
            .iter()
            .filter(|f| self.regions[f.region as usize].primitive.kind() == kind)
            .count()
    }

    /// Faces on a fitted analytic surface: every face except the planar facets of curved
    /// patches no surface fit.
    pub fn analytic_faces(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| !self.regions[f.region as usize].facet)
            .count()
    }

    /// Planar facet faces (the fallback where no analytic surface fit).
    pub fn facet_faces(&self) -> usize {
        self.faces.len() - self.analytic_faces()
    }
}

/// A prismatic conversion ([`convert_prismatic`]).
#[derive(Debug)]
pub struct PrismaticConverted {
    /// The sewn, checked result: a solid for a closed mesh, an open shell (or a compound)
    /// otherwise. History operands are the faces in [`PrismaticFaces::faces`] order.
    pub result: OpResult,
    /// The faces that went in.
    pub faces: PrismaticFaces,
    /// For every face of `result.shape`, the index of the [`FittedFace`] it was sewn from
    /// (`u32::MAX` if the sew history does not explain it).
    pub face_source: Vec<u32>,
    /// Sewing tolerance used, mm.
    pub sew_tolerance: f64,
}

/// Converts `m` into fitted analytic faces, sewn (and checked) into a solid when `m` is
/// closed (module docs).
///
/// # Errors
/// As [`prismatic_faces`]; [`MeshFeatureError::Brep`] when the kernel cannot build a face,
/// the faces do not sew into a solid, or the result fails the B-rep check; cancellation.
pub fn convert_prismatic(
    k: &dyn BrepKernel,
    m: &IndexedMesh,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<PrismaticConverted, MeshFeatureError> {
    let faces = prismatic_faces(m, opts, &ctx.sub(0.0, 0.5))?;
    ctx.checkpoint().map_err(cancelled)?;
    let build = ctx.sub(0.5, 0.75);
    let n = faces.faces.len().max(1);
    let done = std::sync::atomic::AtomicUsize::new(0);
    let shapes: Vec<amg_brep::Shape> = faces
        .faces
        .par_iter()
        .map(|f| {
            build.checkpoint().map_err(cancelled)?;
            let b = k
                .make_face(&f.surface, &f.bounds, f.tolerance)
                .map_err(|e| face_error(&e, &faces, f))?;
            // One loop on a closed surface bounds two faces and the kernel may build the other
            // one: then the loops run the other way (and, failing that, also on the flipped
            // frame), keeping the build whose face holds the probe point.
            let mut b = b;
            if let Some(mut err) = wrong_side(k, &b.face, f) {
                let rev = reversed(&f.bounds);
                for surface in [f.surface.clone(), flipped(&f.surface)] {
                    if let Ok(again) = k.make_face(&surface, &rev, f.tolerance) {
                        match wrong_side(k, &again.face, f) {
                            None => {
                                b = again;
                                break;
                            }
                            Some(e2) if e2 < err => {
                                err = e2;
                                b = again;
                            }
                            Some(_) => {}
                        }
                    }
                }
            }
            let i = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if i.is_multiple_of(16) {
                #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
                build.progress_msg(i as f32 / n as f32, "building fitted faces");
            }
            Ok(b.face)
        })
        .collect::<Result<_, MeshFeatureError>>()?;
    let max_tol = faces.faces.iter().map(|f| f.tolerance).fold(0.0, f64::max);
    let sew_tolerance = (4.0 * max_tol).max(1e-5);
    let closed = faces.is_closed();
    let sew_ctx = ctx.sub(0.75, 0.97);
    sew_ctx.progress_msg(0.0, "sewing faces");
    let result = k
        .sew(
            &shapes,
            &SewOpts {
                tol: sew_tolerance,
                non_manifold: false,
                make_solid: closed,
            },
            &sew_ctx,
        )
        .map_err(|e| super::brep_error(&e, None))?;
    ctx.progress_msg(0.97, "checking the solid");
    let report = k.check(&result.shape, &CheckOpts::default());
    if !report.valid {
        let first: Vec<&str> = report
            .problems
            .iter()
            .take(4)
            .map(|(_, p)| p.as_str())
            .collect();
        return Err(MeshFeatureError::Brep(format!(
            "the prismatic result is not a valid B-rep ({}); try the faceted method",
            first.join(", ")
        )));
    }
    let face_source = face_sources(&result);
    ctx.progress_msg(1.0, "prismatic conversion");
    Ok(PrismaticConverted {
        result,
        faces,
        face_source,
        sew_tolerance,
    })
}

/// The distance of `f.probe` from the built face when it is off the face (more than 100 ×
/// the face tolerance, at least 1e-4 mm): the kernel built the other side of the loops.
fn wrong_side(k: &dyn BrepKernel, face: &amg_brep::Shape, f: &FittedFace) -> Option<f64> {
    let p = f.probe?;
    let d = k.closest_point(face, p).ok()?.distance;
    (d > (100.0 * f.tolerance).max(1e-4)).then_some(d)
}

/// `bounds` with every loop running the other way.
fn reversed(bounds: &FaceBounds) -> FaceBounds {
    match bounds {
        FaceBounds::Loops(loops) => FaceBounds::Loops(
            loops
                .iter()
                .map(|lp| {
                    lp.iter()
                        .rev()
                        .map(|s| CurveSeg {
                            t0: s.t1,
                            t1: s.t0,
                            ..s.clone()
                        })
                        .collect()
                })
                .collect(),
        ),
        other => other.clone(),
    }
}

/// `s` with its frame normal reversed (x kept, y reversed: still right-handed).
fn flipped(s: &Surface) -> Surface {
    let flip = |p: &Plane| Plane {
        origin: p.origin,
        x: p.x,
        y: Dir3::new_unchecked(-p.y.get()),
        normal: Dir3::new_unchecked(-p.normal.get()),
    };
    match s {
        Surface::Plane(p) => Surface::Plane(flip(p)),
        Surface::Cylinder { frame, radius } => Surface::Cylinder {
            frame: flip(frame),
            radius: *radius,
        },
        Surface::Cone {
            frame,
            ref_radius,
            half_angle,
        } => Surface::Cone {
            frame: flip(frame),
            ref_radius: *ref_radius,
            half_angle: -*half_angle,
        },
        Surface::Sphere { frame, radius } => Surface::Sphere {
            frame: flip(frame),
            radius: *radius,
        },
        Surface::Torus {
            frame,
            major,
            minor,
        } => Surface::Torus {
            frame: flip(frame),
            major: *major,
            minor: *minor,
        },
        other => other.clone(),
    }
}

fn face_error(
    e: &amg_brep::KernelError,
    faces: &PrismaticFaces,
    f: &FittedFace,
) -> MeshFeatureError {
    if matches!(e, amg_brep::KernelError::Cancelled) {
        return cancelled(amg_core::Cancelled);
    }
    if matches!(e, amg_brep::KernelError::BackendUnavailable) {
        return MeshFeatureError::Brep(e.to_string());
    }
    let kind = faces.regions[f.region as usize].primitive.kind();
    MeshFeatureError::Brep(format!("{kind:?} face of region {}: {e}", f.region))
}

// --------------------------------------------------------------------------- topology

/// The welded copy of `m` (positions equal bit for bit are one vertex, triangles with a
/// repeated corner dropped) and the input triangle of every welded triangle.
fn weld(m: &IndexedMesh) -> Result<(IndexedMesh, Vec<u32>), MeshFeatureError> {
    let pos = &m.positions;
    let mut canon: Vec<u32> = Vec::with_capacity(pos.len());
    let mut seen: HashMap<[u64; 3], u32> = HashMap::with_capacity(pos.len());
    for (i, p) in pos.iter().enumerate() {
        let key = [p.x + 0.0, p.y + 0.0, p.z + 0.0].map(f64::to_bits);
        let id = *seen.entry(key).or_insert(u32::try_from(i).unwrap_or(NONE));
        canon.push(id);
    }
    let mut tris = Vec::with_capacity(m.tris.len());
    let mut orig = Vec::with_capacity(m.tris.len());
    for (i, t) in m.tris.iter().enumerate() {
        let c = t.map(|v| canon[v as usize]);
        if c[0] != c[1] && c[1] != c[2] && c[0] != c[2] {
            tris.push(c);
            orig.push(u32::try_from(i).unwrap_or(NONE));
        }
    }
    let w = IndexedMesh::new(pos.clone(), tris).map_err(MeshFeatureError::Mesh)?;
    Ok((w, orig))
}

/// A MESH-13 planar region with the data the fitting needs.
#[derive(Clone, Debug, Default)]
struct Unit {
    tris: Vec<u32>,
    verts: Vec<u32>,
    normal: Vec3,
    area: f64,
    centroid: Point3,
    largest: u32,
}

/// Shared read-only data of the fitting stage.
struct Fit<'a> {
    pos: &'a [Point3],
    tris: &'a [[u32; 3]],
    tri_normal: &'a [Vec3],
    units: &'a [Unit],
    adj: &'a [Vec<u32>],
    tol: f64,
    eps_fit: f64,
    diag: f64,
}

/// Steps 1–4 of the module docs: the face regions, their surfaces and loops (no kernel).
///
/// # Errors
/// As [`planar_faces`] ([`MeshFeatureError::InvalidOption`], [`MeshFeatureError::NonManifold`],
/// [`MeshFeatureError::NotConvertible`]); [`MeshFeatureError::NotConvertible`] for a broken
/// region outline or an unbounded region on an infinite surface; cancellation.
#[allow(clippy::too_many_lines, reason = "the pipeline steps in order")]
pub fn prismatic_faces(
    m: &IndexedMesh,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<PrismaticFaces, MeshFeatureError> {
    let (w, orig) = weld(m)?;
    let planar = planar_faces(&w, opts, &ctx.sub(0.0, 0.2))?;
    ctx.checkpoint().map_err(cancelled)?;
    let tol = opts.fit_tolerance;
    let pos = &w.positions;
    let tris = &w.tris;
    let nt = tris.len();
    let diag = w.aabb().size().length().max(1e-9);

    // Twins.
    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(3 * nt);
    for (f, t) in tris.iter().enumerate() {
        for k in 0..3 {
            edge_map.insert((t[k], t[(k + 1) % 3]), u32::try_from(f).unwrap_or(NONE));
        }
    }
    let twin = |f: u32, k: usize| -> u32 {
        let t = tris[f as usize];
        edge_map
            .get(&(t[(k + 1) % 3], t[k]))
            .copied()
            .unwrap_or(NONE)
    };

    // Units (planar regions).
    let unit_of = &planar.region_of_tri;
    let nu = planar.regions;
    let mut tri_normal = vec![Vec3::ZERO; nt];
    let mut units = vec![Unit::default(); nu];
    for (f, t) in tris.iter().enumerate() {
        let [a, b, c] = t.map(|v| pos[v as usize]);
        let n = (b - a).cross(c - a);
        let area2 = n.length();
        tri_normal[f] = if area2 > 0.0 { n / area2 } else { Vec3::ZERO };
        let u = &mut units[unit_of[f] as usize];
        let fi = u32::try_from(f).unwrap_or(NONE);
        if u.tris.is_empty() || area2 > u.area {
            u.largest = fi;
        }
        u.area = u.area.max(area2);
        u.tris.push(fi);
    }
    for u in &mut units {
        let mut n = Vec3::ZERO;
        let mut area = 0.0;
        let mut vs: Vec<u32> = Vec::with_capacity(3 * u.tris.len());
        for &f in &u.tris {
            let [a, b, c] = tris[f as usize].map(|v| pos[v as usize]);
            let x = (b - a).cross(c - a);
            n += x;
            area += 0.5 * x.length();
            vs.extend_from_slice(&tris[f as usize]);
        }
        vs.sort_unstable();
        vs.dedup();
        #[allow(clippy::cast_precision_loss, reason = "vertex count")]
        let centroid = vs.iter().map(|&v| pos[v as usize]).sum::<Vec3>() / vs.len().max(1) as f64;
        u.normal = n.normalize_or_zero();
        if u.normal == Vec3::ZERO {
            u.normal = tri_normal[u.largest as usize];
        }
        u.area = area;
        u.centroid = centroid;
        u.verts = vs;
    }
    // Unit adjacency.
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); nu];
    for f in 0..nt {
        let fi = u32::try_from(f).unwrap_or(NONE);
        for k in 0..3 {
            let g = twin(fi, k);
            if g != NONE && unit_of[g as usize] != unit_of[f] {
                adj[unit_of[f] as usize].push(unit_of[g as usize]);
            }
        }
    }
    for a in &mut adj {
        a.sort_unstable();
        a.dedup();
    }
    ctx.checkpoint().map_err(cancelled)?;

    // 2. Smooth patches (MESH-12).
    let mut seg = IndexedMesh::new(pos.clone(), tris.clone()).map_err(MeshFeatureError::Mesh)?;
    segment_face_groups(
        &mut seg,
        &SegmentOpts {
            angle_threshold: SMOOTH_ANGLE,
            curvature_threshold: None,
            min_group_faces: 1,
        },
        &ctx.sub(0.2, 0.25),
    )
    .map_err(MeshFeatureError::Mesh)?;
    let group_of_unit: Vec<u32> = units
        .iter()
        .map(|u| seg.groups.group_of(FaceId(u.largest)).0)
        .collect();
    drop(seg);
    let mut by_group: HashMap<u32, Vec<u32>> = HashMap::new();
    for (u, &g) in group_of_unit.iter().enumerate() {
        by_group
            .entry(g)
            .or_default()
            .push(u32::try_from(u).unwrap_or(NONE));
    }
    let mut groups: Vec<(u32, Vec<u32>)> = by_group
        .into_iter()
        .filter(|(_, us)| us.len() >= MIN_CURVED_REGIONS)
        .collect();
    groups.sort_unstable_by_key(|(g, _)| *g);
    ctx.checkpoint().map_err(cancelled)?;

    // 3. Primitive extraction per patch (parallel; seeded, so deterministic).
    let fit = Fit {
        pos,
        tris,
        tri_normal: &tri_normal,
        units: &units,
        adj: &adj,
        tol,
        eps_fit: tol.max((1e-3 * diag).min(0.1)),
        diag,
    };
    let fit_ctx = ctx.sub(0.25, 0.7);
    let ng = groups.len().max(1);
    let done = std::sync::atomic::AtomicUsize::new(0);
    let curved: Vec<Vec<(Primitive, Vec<u32>)>> = groups
        .par_iter()
        .map(|(g, us)| {
            fit_ctx.checkpoint().map_err(cancelled)?;
            let r = fit_patch(&fit, *g, us, &fit_ctx)?;
            let i = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
            fit_ctx.progress_msg(i as f32 / ng as f32, "fitting surfaces");
            Ok(r)
        })
        .collect::<Result<_, MeshFeatureError>>()?;
    ctx.checkpoint().map_err(cancelled)?;

    // Regions: curved ones and one plane per leftover planar region, by first unit.
    let mut region_of_unit = vec![NONE; nu];
    let mut found: Vec<(u32, Primitive, Vec<u32>)> = Vec::new();
    for (prim, us) in curved.into_iter().flatten() {
        let first = us.iter().copied().min().unwrap_or(NONE);
        found.push((first, prim, us));
    }
    for (u, unit) in units.iter().enumerate() {
        let ui = u32::try_from(u).unwrap_or(NONE);
        if found.iter().any(|(_, _, us)| us.contains(&ui)) {
            continue;
        }
        found.push((
            ui,
            Primitive::Plane {
                origin: unit.centroid,
                normal: unit.normal,
            },
            vec![ui],
        ));
    }
    found.sort_by_key(|(first, _, _)| *first);
    let mut regions: Vec<FittedRegion> = Vec::with_capacity(found.len());
    for (r, (_, prim, us)) in found.iter().enumerate() {
        let ri = u32::try_from(r).unwrap_or(NONE);
        for &u in us {
            region_of_unit[u as usize] = ri;
        }
        regions.push(FittedRegion {
            primitive: prim.clone(),
            facet: false,
            triangles: us.iter().map(|&u| units[u as usize].tris.len()).sum(),
            planar_regions: us.len(),
        });
    }
    // Facets: leftover planes of a curved patch meeting another leftover plane of it.
    for (u, nbrs) in adj.iter().enumerate() {
        let r = region_of_unit[u] as usize;
        if regions[r].planar_regions != 1
            || !matches!(regions[r].primitive, Primitive::Plane { .. })
        {
            continue;
        }
        let patch_size = groups
            .binary_search_by_key(&group_of_unit[u], |(g, _)| *g)
            .map_or(0, |i| groups[i].1.len());
        if patch_size < MIN_CURVED_REGIONS {
            continue;
        }
        regions[r].facet = nbrs.iter().any(|&v| {
            let rv = region_of_unit[v as usize] as usize;
            group_of_unit[v as usize] == group_of_unit[u]
                && regions[rv].planar_regions == 1
                && matches!(regions[rv].primitive, Primitive::Plane { .. })
        });
    }
    let region: Vec<u32> = (0..nt)
        .map(|f| region_of_unit[unit_of[f] as usize])
        .collect();
    ctx.progress_msg(0.7, "tracing edges");

    // 4. Boundaries, chains, curves.
    let nr = regions.len();
    let nv = pos.len();
    // Regions around each vertex (rim as NONE).
    let mut vregs: Vec<Vec<u32>> = vec![Vec::new(); nv];
    for f in 0..nt {
        let fi = u32::try_from(f).unwrap_or(NONE);
        for k in 0..3 {
            let v = tris[f][k] as usize;
            let r = region[f];
            if !vregs[v].contains(&r) {
                vregs[v].push(r);
            }
            if twin(fi, k) == NONE {
                for v in [tris[f][k] as usize, tris[f][(k + 1) % 3] as usize] {
                    if !vregs[v].contains(&NONE) {
                        vregs[v].push(NONE);
                    }
                }
            }
        }
    }
    // Boundary half-edges per region; out-degree per (region, vertex).
    let mut bnd: Vec<Vec<(u32, u8)>> = vec![Vec::new(); nr];
    let mut out_deg: HashMap<(u32, u32), u32> = HashMap::new();
    let mut open_edges = 0usize;
    for f in 0..nt {
        let fi = u32::try_from(f).unwrap_or(NONE);
        for (k, &vk) in tris[f].iter().enumerate() {
            let g = twin(fi, k);
            if g == NONE {
                open_edges += 1;
            }
            if g == NONE || region[g as usize] != region[f] {
                #[allow(clippy::cast_possible_truncation, reason = "k < 3")]
                bnd[region[f] as usize].push((fi, k as u8));
                *out_deg.entry((region[f], vk)).or_insert(0) += 1;
            }
        }
    }
    let mut corner = vec![false; nv];
    for (v, rs) in vregs.iter().enumerate() {
        corner[v] = rs.len() >= 3;
    }
    for (&(_, v), &d) in &out_deg {
        if d > 1 {
            corner[v as usize] = true;
        }
    }
    // Next boundary half-edge of region `r` after (f, k): rotate about its end vertex inside
    // the region.
    let next_bnd = |f: u32, k: usize, r: u32| -> Option<(u32, usize)> {
        let (mut f, mut k) = (f, (k + 1) % 3);
        for _ in 0..4096 {
            let g = twin(f, k);
            if g == NONE || region[g as usize] != r {
                return Some((f, k));
            }
            let t = tris[f as usize];
            let (b, c) = (t[k], t[(k + 1) % 3]);
            let tg = tris[g as usize];
            let j = (0..3).find(|&j| tg[j] == c && tg[(j + 1) % 3] == b)?;
            f = g;
            k = (j + 1) % 3;
        }
        None
    };

    let mut chains: Vec<Chain> = Vec::new();
    let mut chain_of_edge: HashMap<(u32, u32), u32> = HashMap::new();
    let mut region_loops: Vec<Vec<Vec<(u32, bool)>>> = vec![Vec::new(); nr];
    for (r, hs) in bnd.iter().enumerate() {
        if r.is_multiple_of(256) {
            ctx.checkpoint().map_err(cancelled)?;
        }
        let ri = u32::try_from(r).unwrap_or(NONE);
        let mut index: HashMap<(u32, u8), usize> = HashMap::with_capacity(hs.len());
        for (i, &h) in hs.iter().enumerate() {
            index.insert(h, i);
        }
        let mut used = vec![false; hs.len()];
        let broken = || {
            MeshFeatureError::NotConvertible(format!("the outline of face region {r} is broken"))
        };
        for start in 0..hs.len() {
            if used[start] {
                continue;
            }
            // The loop of half-edges.
            let mut lp: Vec<(u32, u8)> = Vec::new();
            let mut cur = hs[start];
            loop {
                let i = *index.get(&cur).ok_or_else(broken)?;
                if used[i] {
                    if i == start {
                        break;
                    }
                    return Err(broken());
                }
                used[i] = true;
                lp.push(cur);
                let (f, k) = next_bnd(cur.0, cur.1 as usize, ri).ok_or_else(broken)?;
                #[allow(clippy::cast_possible_truncation, reason = "k < 3")]
                {
                    cur = (f, k as u8);
                }
            }
            let ends = |h: (u32, u8)| {
                let t = tris[h.0 as usize];
                (t[h.1 as usize], t[(h.1 as usize + 1) % 3])
            };
            let nb = |h: (u32, u8)| {
                let g = twin(h.0, h.1 as usize);
                if g == NONE { NONE } else { region[g as usize] }
            };
            let n = lp.len();
            let split: Vec<bool> = (0..n)
                .map(|i| {
                    let (a, _) = ends(lp[i]);
                    corner[a as usize] || nb(lp[(i + n - 1) % n]) != nb(lp[i])
                })
                .collect();
            let mut pieces: Vec<Vec<(u32, u8)>> = Vec::new();
            let closed = !split.iter().any(|&s| s);
            if closed {
                pieces.push(lp);
            } else {
                let s0 = split.iter().position(|&s| s).unwrap_or(0);
                let mut piece = Vec::new();
                for j in 0..n {
                    let i = (s0 + j) % n;
                    if split[i] && !piece.is_empty() {
                        pieces.push(std::mem::take(&mut piece));
                    }
                    piece.push(lp[i]);
                }
                pieces.push(piece);
            }
            let mut out = Vec::with_capacity(pieces.len());
            for piece in pieces {
                let first = ends(piece[0]);
                let other = nb(piece[0]);
                if other != NONE
                    && let Some(&c) = chain_of_edge.get(&(first.1, first.0))
                {
                    out.push((c, true));
                    continue;
                }
                let c = u32::try_from(chains.len()).unwrap_or(NONE);
                let mut verts: Vec<u32> = piece.iter().map(|&h| ends(h).0).collect();
                if !closed {
                    verts.push(ends(piece[piece.len() - 1]).1);
                }
                for &h in &piece {
                    chain_of_edge.insert(ends(h), c);
                }
                chains.push(Chain {
                    verts,
                    closed,
                    a: ri,
                    b: other,
                });
                out.push((c, false));
            }
            region_loops[r].push(out);
        }
    }
    ctx.progress_msg(0.75, "fitting edges");

    // Seams of the rotational surfaces (cylinder, cone, torus): in the middle of the largest
    // angular gap of the boundary chains that do not wrap around the axis. A closed chain that
    // wraps around the axis must cross the seam: it is rotated to start on it, and the seam
    // goes exactly through that start vertex (the kernel cannot split a B-spline edge's pcurve
    // at the seam).
    let mut seam: Vec<Option<f64>> = vec![None; nr];
    let mut rotated = vec![false; chains.len()];
    for (r, loops) in region_loops.iter().enumerate() {
        let Some((o, axis)) = axis_of(&regions[r].primitive) else {
            continue;
        };
        let angle = |q: Point3| about(o, axis, q);
        let mut wrapping: Vec<u32> = Vec::new();
        let mut others: Vec<f64> = Vec::new();
        for &(c, _) in loops.iter().flatten() {
            let ch = &chains[c as usize];
            let pts: Vec<Point3> = ch.verts.iter().map(|&v| pos[v as usize]).collect();
            if ch.closed && winding(&pts, o, axis).abs() > 0.5 {
                wrapping.push(c);
            } else {
                others.extend(pts.into_iter().map(angle));
            }
        }
        let mut theta = largest_gap_middle(&mut others).unwrap_or_else(|| {
            let c = units
                .iter()
                .enumerate()
                .filter(|(u, _)| region_of_unit[*u] as usize == r)
                .map(|(_, unit)| unit.centroid)
                .next()
                .unwrap_or(o);
            angle(c) + std::f64::consts::PI
        });
        for (i, &c) in wrapping.iter().enumerate() {
            let ch = &mut chains[c as usize];
            if !rotated[c as usize] {
                let dist = |v: u32| {
                    let d = (angle(pos[v as usize]) - theta).rem_euclid(std::f64::consts::TAU);
                    d.min(std::f64::consts::TAU - d)
                };
                let start = (0..ch.verts.len())
                    .min_by(|&a, &b| dist(ch.verts[a]).total_cmp(&dist(ch.verts[b])))
                    .unwrap_or(0);
                ch.verts.rotate_left(start);
                rotated[c as usize] = true;
            }
            if i == 0 {
                theta = angle(pos[ch.verts[0] as usize]);
            }
        }
        seam[r] = Some(theta);
    }

    // Corner positions: snapped to every surface around them.
    let surfaces: Vec<&Primitive> = regions.iter().map(|r| &r.primitive).collect();
    let mut corner_at: HashMap<u32, Point3> = HashMap::new();
    for ch in &chains {
        let ends: &[u32] = if ch.closed {
            &[]
        } else {
            &[ch.verts[0], ch.verts[ch.verts.len() - 1]]
        };
        for &v in ends {
            corner_at.entry(v).or_insert_with(|| {
                let s: Vec<&Primitive> = vregs[v as usize]
                    .iter()
                    .filter(|&&r| r != NONE)
                    .map(|&r| surfaces[r as usize])
                    .collect();
                snap(pos[v as usize], &s, tol)
            });
        }
    }
    let edge_ctx = ctx.sub(0.75, 0.95);
    let curves: Vec<(CurveSeg, EdgeCurve, f64)> = chains
        .par_iter()
        .enumerate()
        .map(|(i, ch)| {
            if i.is_multiple_of(64) {
                edge_ctx.checkpoint().map_err(cancelled)?;
            }
            let sa = surfaces[ch.a as usize];
            let sb = (ch.b != NONE).then(|| surfaces[ch.b as usize]);
            let pair: Vec<&Primitive> = std::iter::once(sa).chain(sb).collect();
            let n = ch.verts.len();
            let q: Vec<Point3> = ch
                .verts
                .iter()
                .enumerate()
                .map(|(j, &v)| {
                    if !ch.closed && (j == 0 || j + 1 == n) {
                        corner_at[&v]
                    } else {
                        snap(pos[v as usize], &pair, tol)
                    }
                })
                .collect();
            let (curve, t0, t1, kind, res) = chain_curve(&q, ch.closed, &pair, tol, diag);
            Ok((
                CurveSeg {
                    curve,
                    t0,
                    t1,
                    tag: Tag(i as u64),
                },
                kind,
                res,
            ))
        })
        .collect::<Result<_, MeshFeatureError>>()?;
    ctx.checkpoint().map_err(cancelled)?;

    // Faces.
    // Probe points of the curved regions: the foot of the centroid of their largest triangle.
    let mut probe_tri = vec![(NONE, 0.0f64); nr];
    for (f, t) in tris.iter().enumerate() {
        let r = region[f] as usize;
        let [a, b, c] = t.map(|v| pos[v as usize]);
        let area = (b - a).cross(c - a).length();
        if probe_tri[r].0 == NONE || area > probe_tri[r].1 {
            probe_tri[r] = (u32::try_from(f).unwrap_or(NONE), area);
        }
    }
    let probe_of = |r: usize| -> Option<Point3> {
        let prim = &regions[r].primitive;
        if matches!(prim, Primitive::Plane { .. }) || probe_tri[r].0 == NONE {
            return None;
        }
        let [a, b, c] = tris[probe_tri[r].0 as usize].map(|v| pos[v as usize]);
        let g = (a + b + c) / 3.0;
        Some(snap(g, &[prim], diag))
    };
    let mut faces: Vec<FittedFace> = Vec::new();
    for (r, loops) in region_loops.iter().enumerate() {
        let ri = u32::try_from(r).unwrap_or(NONE);
        let prim = &regions[r].primitive;
        let seg_loops: Vec<(Vec<CurveSeg>, Vec<Point3>, f64)> = loops
            .iter()
            .map(|lp| {
                let mut segs = Vec::with_capacity(lp.len());
                let mut pts = Vec::new();
                let mut res: f64 = 0.0;
                for &(c, rev) in lp {
                    let (seg, _, cres) = &curves[c as usize];
                    let mut s = seg.clone();
                    if rev {
                        std::mem::swap(&mut s.t0, &mut s.t1);
                    }
                    segs.push(s);
                    res = res.max(*cres);
                    let vs = &chains[c as usize].verts;
                    let cnt = if chains[c as usize].closed {
                        vs.len()
                    } else {
                        vs.len() - 1
                    };
                    if rev {
                        pts.extend(vs.iter().rev().take(cnt).map(|&v| pos[v as usize]));
                    } else {
                        pts.extend(vs.iter().take(cnt).map(|&v| pos[v as usize]));
                    }
                }
                (segs, pts, res)
            })
            .collect();
        let surface = surface_of(prim, &units, &region_of_unit, ri, seam[r]);
        let face_tol = |res: f64| (2.0 * res).max(Tolerance::DEFAULT.linear);
        if seg_loops.is_empty() {
            if matches!(prim, Primitive::Sphere { .. } | Primitive::Torus { .. }) {
                faces.push(FittedFace {
                    region: ri,
                    surface,
                    bounds: FaceBounds::Natural,
                    tolerance: Tolerance::DEFAULT.linear,
                    probe: probe_of(r),
                });
                continue;
            }
            return Err(MeshFeatureError::NotConvertible(format!(
                "face region {r} has no outline"
            )));
        }
        if let Primitive::Plane { normal, .. } = prim {
            // Outer loops (counter-clockwise about the outward normal) and their holes.
            let n = *normal;
            let mut outers: Vec<(usize, f64)> = Vec::new();
            let mut holes: Vec<usize> = Vec::new();
            for (i, (_, pts, _)) in seg_loops.iter().enumerate() {
                let a = super::signed_area(pts, n);
                if a > 0.0 {
                    outers.push((i, a));
                } else {
                    holes.push(i);
                }
            }
            if outers.is_empty() {
                return Err(MeshFeatureError::NotConvertible(format!(
                    "planar face region {r} has no outer outline"
                )));
            }
            let mut members: Vec<Vec<usize>> = outers.iter().map(|&(i, _)| vec![i]).collect();
            for h in holes {
                let target = if outers.len() == 1 {
                    0
                } else {
                    let pts = &seg_loops[h].1;
                    let probe = (pts[0] + pts[1 % pts.len()]) * 0.5;
                    outers
                        .iter()
                        .enumerate()
                        .filter(|(_, (o, _))| super::contains(&seg_loops[*o].1, probe, n))
                        .min_by(|a, b| a.1.1.total_cmp(&b.1.1))
                        .map_or(0, |(i, _)| i)
                };
                members[target].push(h);
            }
            for ms in members {
                let res = ms.iter().map(|&i| seg_loops[i].2).fold(0.0, f64::max);
                faces.push(FittedFace {
                    region: ri,
                    surface: surface.clone(),
                    bounds: FaceBounds::Loops(ms.iter().map(|&i| seg_loops[i].0.clone()).collect()),
                    tolerance: face_tol(res),
                    probe: None,
                });
            }
        } else {
            // Curved: one face, longest loop first.
            let mut order: Vec<usize> = (0..seg_loops.len()).collect();
            let len = |pts: &[Point3]| {
                (0..pts.len())
                    .map(|i| (pts[(i + 1) % pts.len()] - pts[i]).length())
                    .sum::<f64>()
            };
            order.sort_by(|&a, &b| len(&seg_loops[b].1).total_cmp(&len(&seg_loops[a].1)));
            let res = seg_loops.iter().map(|l| l.2).fold(0.0, f64::max);
            faces.push(FittedFace {
                region: ri,
                surface,
                bounds: FaceBounds::Loops(order.iter().map(|&i| seg_loops[i].0.clone()).collect()),
                tolerance: face_tol(res),
                probe: probe_of(r),
            });
        }
    }
    let max_residual = curves.iter().map(|c| c.2).fold(0.0, f64::max);
    let mut region_of_tri = vec![NONE; m.tris.len()];
    for (f, &o) in orig.iter().enumerate() {
        region_of_tri[o as usize] = region[f];
    }
    ctx.progress_msg(1.0, "fitted faces");
    Ok(PrismaticFaces {
        regions,
        faces,
        region_of_tri,
        open_edges,
        edges: curves.iter().map(|c| c.1).collect(),
        planar_regions: nu,
        max_residual,
    })
}

/// A boundary chain between region `a` (which traced it, in its loop direction) and region
/// `b` (`NONE` for the open rim).
#[derive(Clone, Debug)]
struct Chain {
    /// Vertices in order; an open chain runs corner to corner, a closed one has no repeated
    /// closing vertex.
    verts: Vec<u32>,
    closed: bool,
    a: u32,
    b: u32,
}

// --------------------------------------------------------------------------- fitting

/// Most corners of one planar region given to the fitting: a large plane of a smooth patch
/// would otherwise outnumber the facet strips of a curved face, and RANSAC's minimal samples
/// (8 points for a torus) would rarely be all on the curved face.
const POINTS_PER_REGION: usize = 8;

/// Area-weighted vertex normals over the triangles of the planar regions `us` (one smooth
/// patch, so a sharp edge does not bend them).
fn patch_normals(fit: &Fit<'_>, us: &[u32]) -> HashMap<u32, Vec3> {
    let mut vn: HashMap<u32, Vec3> = HashMap::new();
    for &u in us {
        for &f in &fit.units[u as usize].tris {
            let t = fit.tris[f as usize];
            let [a, b, c] = t.map(|v| fit.pos[v as usize]);
            let n = (b - a).cross(c - a);
            for v in t {
                *vn.entry(v).or_insert(Vec3::ZERO) += n;
            }
        }
    }
    vn
}

/// Points (corners of the given planar regions, at most [`POINTS_PER_REGION`] each, evenly
/// spread over their vertex list) and their patch vertex normals.
fn unit_points(fit: &Fit<'_>, us: &[u32], vn: &HashMap<u32, Vec3>) -> (Vec<Point3>, Vec<Vec3>) {
    let mut p = Vec::new();
    let mut n = Vec::new();
    for &u in us {
        let unit = &fit.units[u as usize];
        let k = unit.verts.len();
        let take = k.min(POINTS_PER_REGION);
        for i in 0..take {
            let v = unit.verts[i * k / take];
            p.push(fit.pos[v as usize]);
            let m = vn
                .get(&v)
                .copied()
                .unwrap_or(Vec3::ZERO)
                .normalize_or_zero();
            n.push(if m == Vec3::ZERO { unit.normal } else { m });
        }
    }
    (p, n)
}

/// The orientation (+1 / -1) of planar region `u` against `prim` when all its corners lie
/// within `tol` of the surface and every triangle normal is within [`NORMAL_ANGLE`] of the
/// surface normal at the triangle's centroid, with one orientation; `None` otherwise.
fn unit_fits(fit: &Fit<'_>, u: u32, prim: &Primitive, tol: f64) -> Option<i8> {
    let unit = &fit.units[u as usize];
    if unit
        .verts
        .iter()
        .any(|&v| prim.signed_distance(fit.pos[v as usize]).abs() > tol)
    {
        return None;
    }
    let cos_n = NORMAL_ANGLE.cos();
    let mut sign = 0i8;
    for &f in &unit.tris {
        let n = fit.tri_normal[f as usize];
        if n == Vec3::ZERO {
            continue;
        }
        let [a, b, c] = fit.tris[f as usize].map(|v| fit.pos[v as usize]);
        let g = grad(prim, (a + b + c) / 3.0);
        let d = n.dot(g);
        if d.abs() < cos_n {
            return None;
        }
        let s = if d > 0.0 { 1 } else { -1 };
        if sign == 0 {
            sign = s;
        } else if sign != s {
            return None;
        }
    }
    (sign != 0).then_some(sign)
}

/// Whether a fitted curved primitive is usable as a B-rep surface.
fn sane(p: &Primitive, diag: f64) -> bool {
    let big = 1e3 * diag;
    let ok = |r: f64| r.is_finite() && r > 0.0 && r < big;
    match *p {
        Primitive::Plane { .. } => true,
        Primitive::Sphere { center, radius }
        | Primitive::Cylinder {
            origin: center,
            radius,
            ..
        } => center.is_finite() && ok(radius),
        Primitive::Cone {
            apex, half_angle, ..
        } => {
            apex.is_finite() && half_angle > 1e-6 && half_angle < std::f64::consts::FRAC_PI_2 - 1e-6
        }
        Primitive::Torus {
            center,
            major,
            minor,
            ..
        } => center.is_finite() && ok(major) && ok(minor) && minor < major,
    }
}

struct Candidate {
    area: f64,
    prim: Primitive,
    units: Vec<u32>,
}

/// Step 3 for one smooth patch: the curved face regions found in it.
fn fit_patch(
    fit: &Fit<'_>,
    group: u32,
    us: &[u32],
    ctx: &JobCtx,
) -> Result<Vec<(Primitive, Vec<u32>)>, MeshFeatureError> {
    let mut remaining: Vec<u32> = us.to_vec();
    let vn = patch_normals(fit, us);
    let mut out = Vec::new();
    let mut round = 0u64;
    while remaining.len() >= MIN_CURVED_REGIONS {
        ctx.checkpoint().map_err(cancelled)?;
        let (pts, nrm) = unit_points(fit, &remaining, &vn);
        let mut best: Option<Candidate> = None;
        for kind in CURVED_KINDS {
            let fo = FitOpts {
                kinds: vec![kind],
                epsilon: fit.eps_fit,
                normal_threshold: 25f64.to_radians(),
                min_support: 6,
                min_coverage: 0.0,
                seed: (u64::from(group) << 8) ^ round,
                max_iterations: 1000,
            };
            let Some(f1) = fit_primitive(&pts, &nrm, kind, &fo) else {
                continue;
            };
            if !sane(&f1.primitive, fit.diag) {
                continue;
            }
            let loose: Vec<u32> = remaining
                .iter()
                .copied()
                .filter(|&u| unit_fits(fit, u, &f1.primitive, fit.eps_fit).is_some())
                .collect();
            if loose.len() < MIN_CURVED_REGIONS {
                continue;
            }
            let (p2, n2) = unit_points(fit, &loose, &vn);
            let Some(f2) = fit_primitive(&p2, &n2, kind, &fo) else {
                continue;
            };
            if !sane(&f2.primitive, fit.diag) {
                continue;
            }
            let prim = f2.primitive;
            let signs: HashMap<u32, i8> = remaining
                .iter()
                .filter_map(|&u| unit_fits(fit, u, &prim, fit.tol).map(|s| (u, s)))
                .collect();
            if signs.len() < MIN_CURVED_REGIONS {
                continue;
            }
            // Connected components (same orientation) of the fitting regions.
            let mut seen: HashMap<u32, bool> = HashMap::new();
            let mut keys: Vec<u32> = signs.keys().copied().collect();
            keys.sort_unstable();
            for &s0 in &keys {
                if seen.contains_key(&s0) {
                    continue;
                }
                seen.insert(s0, true);
                let mut comp = vec![s0];
                let mut stack = vec![s0];
                while let Some(u) = stack.pop() {
                    for &v in &fit.adj[u as usize] {
                        if !seen.contains_key(&v) && signs.get(&v) == signs.get(&s0) {
                            seen.insert(v, true);
                            comp.push(v);
                            stack.push(v);
                        }
                    }
                }
                if comp.len() < MIN_CURVED_REGIONS {
                    continue;
                }
                comp.sort_unstable();
                let area: f64 = comp.iter().map(|&u| fit.units[u as usize].area).sum();
                if best.as_ref().is_none_or(|b| area > b.area * (1.0 + TIE)) {
                    best = Some(Candidate {
                        area,
                        prim: prim.clone(),
                        units: comp,
                    });
                }
            }
        }
        let Some(c) = best else {
            break;
        };
        remaining.retain(|u| c.units.binary_search(u).is_err());
        out.push((c.prim, c.units));
        round += 1;
    }
    Ok(out)
}

/// Unit normal of `p` at (the foot point of) `x`, the gradient of its signed distance.
fn grad(p: &Primitive, x: Point3) -> Vec3 {
    match *p {
        Primitive::Plane { normal, .. } => normal,
        Primitive::Sphere { center, .. } => (x - center).normalize_or_zero(),
        Primitive::Cylinder { origin, axis, .. } => {
            let v = x - origin;
            (v - axis * v.dot(axis)).normalize_or_zero()
        }
        Primitive::Cone {
            apex,
            axis,
            half_angle,
        } => {
            let v = x - apex;
            let radial = (v - axis * v.dot(axis)).normalize_or_zero();
            radial * half_angle.cos() - axis * half_angle.sin()
        }
        Primitive::Torus {
            center,
            axis,
            major,
            ..
        } => {
            let v = x - center;
            let h = v.dot(axis);
            let radial = (v - axis * h).normalize_or_zero();
            let rho = (v - axis * h).length();
            (radial * (rho - major) + axis * h).normalize_or_zero()
        }
    }
}

/// `p` moved onto the common points of `surfs` (damped Gauss–Newton from `p`); `p` itself
/// when that moves it by more than `10 × tol` (the surfaces do not meet near it).
fn snap(p: Point3, surfs: &[&Primitive], tol: f64) -> Point3 {
    if surfs.is_empty() {
        return p;
    }
    let mut x = p;
    let scale = 1.0 + p.length();
    for _ in 0..40 {
        let mut a = [[0.0f64; 3]; 3];
        let mut b = Vec3::ZERO;
        let mut worst: f64 = 0.0;
        for s in surfs {
            let d = s.signed_distance(x);
            let g = grad(s, x);
            let ga = g.to_array();
            for (i, row) in a.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    *v += ga[i] * ga[j];
                }
            }
            b += g * d;
            worst = worst.max(d.abs());
        }
        if worst <= 1e-14 * scale {
            break;
        }
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += 1e-9;
        }
        let Some(dx) = solve3(a, b) else {
            break;
        };
        x -= dx;
        if dx.length() <= 1e-16 * scale {
            break;
        }
    }
    if x.is_finite() && (x - p).length() <= 10.0 * tol {
        x
    } else {
        p
    }
}

/// Solves `a x = b` (Cramer's rule); `None` for a singular `a`.
fn solve3(a: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
    let c0 = Vec3::new(a[0][0], a[1][0], a[2][0]);
    let c1 = Vec3::new(a[0][1], a[1][1], a[2][1]);
    let c2 = Vec3::new(a[0][2], a[1][2], a[2][2]);
    let det = c0.dot(c1.cross(c2));
    if !(det.is_finite() && det.abs() > 1e-300) {
        return None;
    }
    Some(Vec3::new(
        b.dot(c1.cross(c2)) / det,
        c0.dot(b.cross(c2)) / det,
        c0.dot(c1.cross(b)) / det,
    ))
}

// --------------------------------------------------------------------------- curves

/// Largest distance from `surfs` of `samples` points of the curve between `t0` and `t1`.
fn residual(curve: &Curve3, t0: f64, t1: f64, surfs: &[&Primitive], samples: u32) -> f64 {
    let mut worst: f64 = 0.0;
    for i in 0..=samples {
        let t = t0 + (t1 - t0) * f64::from(i) / f64::from(samples);
        let Some(p) = curve.point_at(t) else {
            return f64::INFINITY;
        };
        for s in surfs {
            worst = worst.max(s.signed_distance(p).abs());
        }
    }
    worst
}

/// The curve of a chain through the snapped points `q` (corner to corner, or a closed chain
/// without its repeated closing point): `(curve, t0, t1, kind, residual)`.
fn chain_curve(
    q: &[Point3],
    closed: bool,
    surfs: &[&Primitive],
    tol: f64,
    diag: f64,
) -> (Curve3, f64, f64, EdgeCurve, f64) {
    let n = q.len();
    // Straight line (open chains).
    if !closed && n >= 2 {
        let d = q[n - 1] - q[0];
        let len = d.length();
        if len > 0.0 && q.iter().all(|&p| super::seg_dist(p, q[0], q[n - 1]) <= tol) {
            let curve = Curve3::Line {
                origin: q[0],
                dir: Dir3::new_unchecked(d / len),
            };
            let res = residual(&curve, 0.0, len, surfs, 8);
            if res <= tol {
                return (curve, 0.0, len, EdgeCurve::Line, res);
            }
        }
    }
    // Circle or arc.
    if n >= 3 {
        let (i1, i2) = if closed {
            (n / 3, 2 * n / 3)
        } else {
            (n / 2, n - 1)
        };
        if let Some((curve, t1)) = circle_through(q[0], q[i1], q[i2], q[1], closed, q[n - 1]) {
            let ok = q.iter().all(|&p| circle_dist(&curve, p) <= tol);
            if ok {
                let res = residual(&curve, 0.0, t1, surfs, 16);
                if res <= tol {
                    return (curve, 0.0, t1, EdgeCurve::Circle, res);
                }
            }
        }
    }
    // Cubic B-spline through refined intersection points.
    let mut pts: Vec<Point3> = q.to_vec();
    if closed {
        pts.push(q[0]);
    }
    let target = 0.01 * tol;
    for _ in 0..8 {
        let tans = tangents(&pts, surfs, closed);
        let mut next = Vec::with_capacity(2 * pts.len());
        let mut changed = false;
        for i in 0..pts.len() - 1 {
            next.push(pts[i]);
            let h = (pts[i + 1] - pts[i]).length();
            let b1 = pts[i] + tans[i] * (h / 3.0);
            let b2 = pts[i + 1] - tans[i + 1] * (h / 3.0);
            let mid = (pts[i] + b1 * 3.0 + b2 * 3.0 + pts[i + 1]) / 8.0;
            if surfs.len() >= 2 && pts.len() < 4096 {
                let s = snap(mid, surfs, tol.max(h));
                if (s - mid).length() > target && (s - mid).length() < h {
                    next.push(s);
                    changed = true;
                }
            }
        }
        next.push(pts[pts.len() - 1]);
        pts = next;
        if !changed {
            break;
        }
    }
    let tans = tangents(&pts, surfs, closed);
    let data = hermite(&pts, &tans);
    let t1 = data.knots.last().copied().unwrap_or(1.0);
    let curve = Curve3::BSpline(data);
    let samples = u32::try_from((4 * pts.len()).min(4096)).unwrap_or(4096);
    let res = residual(&curve, 0.0, t1, surfs, samples.max(8));
    let _ = diag;
    (curve, 0.0, t1, EdgeCurve::BSpline, res)
}

/// The circle through `a`, `b`, `c` as a curve starting at `a` and running towards `next`:
/// `(curve, end parameter)`, the end at `end` (or a full turn when `closed`).
fn circle_through(
    a: Point3,
    b: Point3,
    c: Point3,
    next: Point3,
    closed: bool,
    end: Point3,
) -> Option<(Curve3, f64)> {
    let ab = b - a;
    let ac = c - a;
    let n = ab.cross(ac);
    let n2 = n.length_squared();
    if !(n2.is_finite() && n2 > 1e-24 * ab.length_squared() * ac.length_squared()) || n2 <= 0.0 {
        return None;
    }
    let centre =
        a + (n.cross(ab) * ac.length_squared() + ac.cross(n) * ab.length_squared()) / (2.0 * n2);
    let r = (a - centre).length();
    if !(r.is_finite() && r > 0.0) {
        return None;
    }
    let x = (a - centre) / r;
    // Travel direction: from a towards next.
    let mut normal = n / n2.sqrt();
    if (a - centre).cross(next - centre).dot(normal) < 0.0 {
        normal = -normal;
    }
    let y = normal.cross(x);
    let frame = Plane {
        origin: centre,
        x: Dir3::new_unchecked(x),
        y: Dir3::new_unchecked(y),
        normal: Dir3::new_unchecked(normal),
    };
    let t1 = if closed {
        std::f64::consts::TAU
    } else {
        let v = end - centre;
        let t = v.dot(y).atan2(v.dot(x)).rem_euclid(std::f64::consts::TAU);
        if t <= 1e-12 { std::f64::consts::TAU } else { t }
    };
    Some((Curve3::Circle { frame, radius: r }, t1))
}

/// Distance of `p` from a circle curve.
fn circle_dist(c: &Curve3, p: Point3) -> f64 {
    let Curve3::Circle { frame, radius } = c else {
        return f64::INFINITY;
    };
    let v = p - frame.origin;
    let h = v.dot(frame.normal.get());
    let rho = (v - frame.normal.get() * h).length();
    (rho - radius).hypot(h)
}

/// Unit tangents along `pts`: the intersection direction of the two surfaces where it is
/// well defined, else the chord direction; oriented along the point order.
fn tangents(pts: &[Point3], surfs: &[&Primitive], closed: bool) -> Vec<Vec3> {
    let n = pts.len();
    (0..n)
        .map(|i| {
            let (prev, next) = if closed && (i == 0 || i + 1 == n) {
                (pts[n - 2], pts[1])
            } else {
                (pts[i.saturating_sub(1)], pts[(i + 1).min(n - 1)])
            };
            let chord = (next - prev).normalize_or_zero();
            let t = if surfs.len() >= 2 {
                let x = grad(surfs[0], pts[i]).cross(grad(surfs[1], pts[i]));
                if x.length() > 1e-3 {
                    x.normalize()
                } else {
                    chord
                }
            } else {
                chord
            };
            if t.dot(chord) < 0.0 { -t } else { t }
        })
        .collect()
}

/// The C¹ piecewise cubic through `pts` with unit tangents `tans`, parametrised by chord
/// length, as a B-spline with triple interior knots.
fn hermite(pts: &[Point3], tans: &[Vec3]) -> BSplineCurveData {
    let mut knots = vec![0.0];
    let mut mults = vec![4u32];
    let mut poles = vec![pts[0]];
    let mut s = 0.0;
    for i in 0..pts.len() - 1 {
        let h = (pts[i + 1] - pts[i]).length().max(1e-12);
        poles.push(pts[i] + tans[i] * (h / 3.0));
        poles.push(pts[i + 1] - tans[i + 1] * (h / 3.0));
        poles.push(pts[i + 1]);
        s += h;
        knots.push(s);
        mults.push(3);
    }
    if let Some(m) = mults.last_mut() {
        *m = 4;
    }
    BSplineCurveData {
        degree: 3,
        knots,
        mults,
        poles,
        weights: None,
        periodic: false,
    }
}

/// The axis (a point on it and its direction) of a rotational surface with a seam.
fn axis_of(p: &Primitive) -> Option<(Point3, Vec3)> {
    match *p {
        Primitive::Cylinder { origin, axis, .. } => Some((origin, axis)),
        Primitive::Cone { apex, axis, .. } => Some((apex, axis)),
        Primitive::Torus { center, axis, .. } => Some((center, axis)),
        Primitive::Plane { .. } | Primitive::Sphere { .. } => None,
    }
}

/// The angle of `q` about the axis through `o` along `axis`, from the x of
/// `Plane::from_normal(o, axis)` (the frame [`surface_of`] rotates).
fn about(o: Point3, axis: Vec3, q: Point3) -> f64 {
    let b = Plane::from_normal(o, Dir3::new_unchecked(axis.normalize()));
    let v = q - o;
    v.dot(b.y.get()).atan2(v.dot(b.x.get()))
}

/// Turns of the closed polygon `pts` about the axis.
fn winding(pts: &[Point3], o: Point3, axis: Vec3) -> f64 {
    let n = pts.len();
    let mut total = 0.0;
    for i in 0..n {
        let a = about(o, axis, pts[i]);
        let b = about(o, axis, pts[(i + 1) % n]);
        let mut d = b - a;
        if d > std::f64::consts::PI {
            d -= std::f64::consts::TAU;
        } else if d < -std::f64::consts::PI {
            d += std::f64::consts::TAU;
        }
        total += d;
    }
    total / std::f64::consts::TAU
}

/// The middle of the largest gap between the angles (sorted in place); `None` without any.
fn largest_gap_middle(ang: &mut [f64]) -> Option<f64> {
    if ang.is_empty() {
        return None;
    }
    ang.sort_by(f64::total_cmp);
    let n = ang.len();
    let mut best = (ang[0] + std::f64::consts::TAU - ang[n - 1], ang[n - 1]);
    for k in 1..n {
        let gap = ang[k] - ang[k - 1];
        if gap > best.0 {
            best = (gap, ang[k - 1]);
        }
    }
    Some(best.1 + 0.5 * best.0)
}

/// The B-rep surface of region `r`'s primitive, its frame chosen so that the parametrisation
/// seam (and a sphere's poles) avoid the region where possible.
fn surface_of(
    p: &Primitive,
    units: &[Unit],
    region_of_unit: &[u32],
    r: u32,
    seam: Option<f64>,
) -> Surface {
    let mut c = Vec3::ZERO;
    let mut w = 0.0;
    for (u, unit) in units.iter().enumerate() {
        if region_of_unit[u] == r {
            c += unit.centroid * unit.area;
            w += unit.area;
        }
    }
    let centroid = if w > 0.0 { c / w } else { Vec3::ZERO };
    let dir = |v: Vec3| Dir3::new_unchecked(v.normalize());
    let tol = Tolerance::DEFAULT;
    // A frame about `axis` whose x points away from `toward` (the region's side).
    let away = |origin: Point3, axis: Vec3, toward: Vec3| {
        Plane::from_normal_x(origin, dir(axis), -toward, &tol)
            .unwrap_or_else(|_| Plane::from_normal(origin, dir(axis)))
    };
    // A frame about `axis` whose x (the parametrisation seam) is at the angle `seam` (see
    // [`about`]).
    let seam_frame = |origin: Point3, axis: Vec3| {
        let base = Plane::from_normal(origin, dir(axis));
        match seam {
            Some(t) => Plane::from_normal_x(
                origin,
                dir(axis),
                base.x.get() * t.cos() + base.y.get() * t.sin(),
                &tol,
            )
            .unwrap_or(base),
            None => away(origin, axis, centroid - origin),
        }
    };
    match *p {
        Primitive::Plane { origin, normal } => {
            Surface::Plane(Plane::from_normal(origin, dir(normal)))
        }
        Primitive::Cylinder {
            origin,
            axis,
            radius,
        } => Surface::Cylinder {
            frame: seam_frame(origin, axis),
            radius,
        },
        Primitive::Cone {
            apex,
            axis,
            half_angle,
        } => {
            let h0 = (centroid - apex).dot(axis).abs().max(1e-9);
            let origin = apex + axis * h0;
            Surface::Cone {
                frame: seam_frame(origin, axis),
                ref_radius: h0 * half_angle.tan(),
                half_angle,
            }
        }
        Primitive::Sphere { center, radius } => {
            // Poles off the region: the axis normal to the region's direction, the seam on
            // the far side; a region larger than a hemisphere keeps its centre at a pole.
            let d = (centroid - center).normalize_or_zero();
            let spread = (centroid - center).length() / radius;
            let frame = if d == Vec3::ZERO || spread < 0.6 {
                Plane::from_normal(center, if d == Vec3::ZERO { Dir3::Z } else { dir(d) })
            } else {
                let axis = Dir3::new_unchecked(d).any_orthogonal();
                away(center, axis.get(), d)
            };
            Surface::Sphere { frame, radius }
        }
        Primitive::Torus {
            center,
            axis,
            major,
            minor,
        } => Surface::Torus {
            frame: seam_frame(center, axis),
            major,
            minor,
        },
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use super::*;

    /// A closed cylinder (`k` facets around, `rows` rows), axis along z, outward.
    fn tess_cylinder(r: f64, h: f64, k: u32, rows: u32) -> IndexedMesh {
        let mut pos = Vec::new();
        let mut tris = Vec::new();
        for j in 0..=rows {
            for i in 0..k {
                let a = TAU * f64::from(i) / f64::from(k);
                pos.push(Point3::new(
                    r * a.cos(),
                    r * a.sin(),
                    h * f64::from(j) / f64::from(rows),
                ));
            }
        }
        let id = |i: u32, j: u32| j * k + (i % k);
        for j in 0..rows {
            for i in 0..k {
                tris.push([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                tris.push([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        let c0 = u32::try_from(pos.len()).unwrap_or(0);
        pos.push(Point3::new(0.0, 0.0, 0.0));
        pos.push(Point3::new(0.0, 0.0, h));
        for i in 0..k {
            tris.push([c0, id(i + 1, 0), id(i, 0)]);
            tris.push([c0 + 1, id(i, rows), id(i + 1, rows)]);
        }
        IndexedMesh::new(pos, tris).expect("cylinder")
    }

    #[test]
    fn a_tessellated_cylinder_gives_two_discs_and_a_cylinder() {
        let m = tess_cylinder(5.0, 12.0, 48, 3);
        assert!(m.signed_volume() > 0.0);
        let f = prismatic_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).expect("faces");
        assert_eq!(f.regions.len(), 3, "{:?}", f.regions);
        assert_eq!(f.faces.len(), 3);
        assert_eq!(f.faces_of_kind(PrimitiveKind::Cylinder), 1);
        assert_eq!(f.faces_of_kind(PrimitiveKind::Plane), 2);
        assert_eq!(f.facet_faces(), 0);
        assert_eq!(f.edges, [EdgeCurve::Circle, EdgeCurve::Circle]);
        assert!(f.max_residual < 1e-9, "{}", f.max_residual);
        let cyl = f
            .regions
            .iter()
            .find_map(|r| match r.primitive {
                Primitive::Cylinder { radius, axis, .. } => Some((radius, axis)),
                _ => None,
            })
            .expect("cylinder");
        assert!((cyl.0 - 5.0).abs() < 1e-9, "{cyl:?}");
        assert!(cyl.1.z.abs() > 1.0 - 1e-12);
        for face in &f.faces {
            let FaceBounds::Loops(l) = &face.bounds else {
                panic!("loops");
            };
            let want = if matches!(face.surface, Surface::Cylinder { .. }) {
                2
            } else {
                1
            };
            assert_eq!(l.len(), want);
        }
    }

    #[test]
    fn a_coarse_prism_stays_planar() {
        // An octagonal prism (45° between sides) is not a cylinder.
        let m = tess_cylinder(5.0, 12.0, 8, 1);
        let f = prismatic_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).expect("faces");
        assert_eq!(f.faces.len(), 10);
        assert_eq!(f.faces_of_kind(PrimitiveKind::Plane), 10);
        assert!(f.edges.iter().all(|&e| e == EdgeCurve::Line));
    }

    #[test]
    fn snapping_reaches_the_intersection() {
        let a = Primitive::Plane {
            origin: Point3::ZERO,
            normal: Vec3::Z,
        };
        let b = Primitive::Cylinder {
            origin: Point3::ZERO,
            axis: Vec3::Z,
            radius: 3.0,
        };
        let p = snap(Point3::new(3.0004, 0.0003, -0.0002), &[&a, &b], 1e-3);
        assert!(a.signed_distance(p).abs() < 1e-12);
        assert!(b.signed_distance(p).abs() < 1e-12);
        // Too far: unchanged.
        let q = Point3::new(9.0, 0.0, 0.0);
        assert_eq!(snap(q, &[&a, &b], 1e-3), q);
    }

    #[test]
    fn a_hermite_spline_follows_a_cylinder_cylinder_intersection() {
        // Two orthogonal cylinders r 5 (z axis) and r 3 (x axis): the curve x² + y² = 25,
        // y² + z² = 9 near y = 0, x > 0, z > 0.
        let a = Primitive::Cylinder {
            origin: Point3::ZERO,
            axis: Vec3::Z,
            radius: 5.0,
        };
        let b = Primitive::Cylinder {
            origin: Point3::ZERO,
            axis: Vec3::X,
            radius: 3.0,
        };
        let q: Vec<Point3> = (0..=6)
            .map(|i| {
                let t = -PI / 3.0 + f64::from(i) * PI / 9.0;
                let (y, z) = (3.0 * t.sin(), 3.0 * t.cos());
                Point3::new((25.0 - y * y).sqrt(), y, z)
            })
            .collect();
        let (curve, t0, t1, kind, res) = chain_curve(&q, false, &[&a, &b], 1e-3, 10.0);
        assert_eq!(kind, EdgeCurve::BSpline);
        assert!(res < 1e-5, "{res}");
        assert!((curve.point_at(t0).expect("start") - q[0]).length() < 1e-12);
        assert!((curve.point_at(t1).expect("end") - q[6]).length() < 1e-12);
    }
}
