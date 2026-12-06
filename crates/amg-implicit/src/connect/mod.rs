//! Automated modeling (IMP-10, S08; design note §11): a shape that connects chosen faces and
//! keeps a clearance to obstacle bodies, built as an implicit graph (QUESTIONS #62: the
//! implicit heuristic first).
//!
//! [`connect`] does, in order:
//! 1. **Ports.** Each connect face (an open, outward-oriented triangle patch) gives an anchor
//!    (the face point nearest its area centroid), the face normal there and a standoff point
//!    in front of the face (pad + tube radius + blend away).
//! 2. **Keep-out field.** `min(obstacle − clearance, connect bodies)`: tubes stay
//!    [`ConnectParams::route_radius`] away from it.
//! 3. **Free space.** A routing grid over the ports and the nearby obstacles; a node is free
//!    when the keep-out value is at least the route radius plus `L · h · √3/2`, so every
//!    segment between neighbouring free nodes is clear (8³ blocks decided by interval
//!    evaluation when possible).
//! 4. **Tree.** A Steiner tree through the free nodes (multi-source Dijkstra from the tree to
//!    the nearest unconnected port, Takahashi–Matsuyama), so branches share trunks and meet
//!    in Y-junctions.
//! 5. **Chains.** The tree split at junctions into chains (anchor → standoff → grid path …),
//!    shortened by string pulling and smoothed by [`SMOOTHING_ROUNDS`] rounds of Chaikin
//!    corner cutting; every new segment is checked against the keep-out field by sphere
//!    tracing.
//! 6. **Graph.** Each chain is a sharp union of capsules (no seams between collinear
//!    segments); chains and face pads (the face thickened outward, [`pad_mesh`]) are joined
//!    with the smooth union of radius `blend`; each obstacle grown by the clearance is cut with
//!    the smooth difference (which only removes material, so the clearance holds exactly); each
//!    connect body is cut sharply, so the result rests on the faces without entering their
//!    bodies.
//!
//! The result is an implicit body like any other: meshed by [`crate::to_mesh`] on demand.

mod pad;
mod route;

use std::sync::Arc;

use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{BoolOp, BvhOpts, IndexedMesh, MeshSpatial};

use crate::{
    GraphBuilder, ImplicitError, ImplicitResult, MeshSdf, Node, NodeId, Primitive, Scalar, SdfGraph,
};

pub use pad::pad_mesh;
use route::{Grid, KeepOut, TreeError};

/// Most connect faces of one connection.
pub const MAX_CONNECT_FACES: usize = 32;
/// Automatic routing cell: this many cells along the longest axis of the routing box.
pub const ROUTE_CELLS: f64 = 96.0;
/// Most routing grid nodes (the automatic cell grows to stay below).
pub const MAX_ROUTE_NODES: usize = 4_000_000;
/// Chaikin rounds applied to each chain after string pulling.
pub const SMOOTHING_ROUNDS: usize = 2;

/// Parameters of a connection (lengths in mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConnectParams {
    /// Tube radius, > 0.
    pub radius: f64,
    /// Smallest distance kept to every obstacle, ≥ 0.
    pub clearance: f64,
    /// Smooth-union radius between tubes and pads (also rounds the obstacle cuts), ≥ 0.
    pub blend: f64,
    /// Thickness of the pad that covers each connect face; `None` = no pad (the tube alone
    /// meets the face).
    pub pad: Option<f64>,
    /// Routing grid cell; `None` = automatic ([`ROUTE_CELLS`] across the routing box).
    pub route_cell: Option<f64>,
}

impl ConnectParams {
    /// Tubes of `radius`, `clearance` to obstacles, `blend`, pads as thick as the radius,
    /// automatic routing cell.
    pub fn new(radius: f64, clearance: f64, blend: f64) -> ConnectParams {
        ConnectParams {
            radius,
            clearance,
            blend,
            pad: Some(radius),
            route_cell: None,
        }
    }

    /// The distance tube centre lines keep from the keep-out field: the radius plus the
    /// largest growth of a smooth union (`blend / 4`).
    pub fn route_radius(&self) -> f64 {
        self.radius + 0.25 * self.blend
    }

    /// Distance of the standoff point from the face: pad + radius + blend.
    pub fn standoff(&self) -> f64 {
        self.pad.unwrap_or(0.0) + self.radius + self.blend
    }

    /// The smallest mesh distance band obstacles and connect bodies need so that routing
    /// with cell `route_cell` and the clearance cut are exact.
    pub fn min_mesh_band(&self, route_cell: f64) -> f64 {
        self.clearance + self.route_radius() + self.blend + route_cell * 3f64.sqrt() + 1.0
    }

    fn validate(&self) -> ImplicitResult<()> {
        let bad = |field: &'static str, msg: String| ImplicitError::InvalidValue { field, msg };
        if !(self.radius.is_finite() && self.radius > 0.0) {
            return Err(bad(
                "radius",
                format!(
                    "the tube radius must be greater than zero, got {} mm",
                    self.radius
                ),
            ));
        }
        if !(self.clearance.is_finite() && self.clearance >= 0.0) {
            return Err(bad(
                "clearance",
                format!(
                    "the clearance must be at least zero, got {} mm",
                    self.clearance
                ),
            ));
        }
        if !(self.blend.is_finite() && self.blend >= 0.0) {
            return Err(bad(
                "blend",
                format!(
                    "the smoothness must be at least zero, got {} mm",
                    self.blend
                ),
            ));
        }
        if let Some(t) = self.pad
            && !(t.is_finite() && t > 0.0)
        {
            return Err(bad(
                "pad",
                format!("the pad thickness must be greater than zero, got {t} mm"),
            ));
        }
        if let Some(h) = self.route_cell
            && !(h.is_finite() && h > 0.0)
        {
            return Err(bad(
                "route_cell",
                format!("the routing cell must be greater than zero, got {h} mm"),
            ));
        }
        Ok(())
    }
}

/// What to connect and what to avoid.
#[derive(Clone, Copy, Debug)]
pub struct ConnectInput<'a> {
    /// The connect faces: open triangle patches oriented outward (away from their body).
    /// At least two.
    pub faces: &'a [Arc<IndexedMesh>],
    /// The bodies the faces lie on (negative inside). Tubes avoid them (no clearance) and they
    /// are cut sharply from the result, so it touches the faces without entering the bodies.
    pub bodies: &'a [Arc<SdfGraph>],
    /// Bodies to keep [`ConnectParams::clearance`] away from.
    pub obstacles: &'a [Arc<SdfGraph>],
    /// Sizes.
    pub params: ConnectParams,
}

/// Where a tube meets a connect face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Port {
    /// Face point nearest the face's area centroid.
    pub anchor: Point3,
    /// Unit face normal at the anchor (outward).
    pub normal: Vec3,
    /// `anchor + normal · standoff`: where routing starts.
    pub standoff: Point3,
    /// Face area, mm².
    pub area: f64,
}

/// A connection: the implicit graph and what the routing found.
#[derive(Clone, Debug)]
pub struct Connection {
    /// The connecting shape (bounded; meshed on demand).
    pub graph: SdfGraph,
    /// One port per connect face, in order.
    pub ports: Vec<Port>,
    /// Tube centre lines after shortening and smoothing (anchor and junction ends).
    pub chains: Vec<Vec<Point3>>,
    /// Routing grid cell, mm.
    pub route_cell: f64,
    /// Routing grid nodes per axis.
    pub route_dims: [usize; 3],
    /// Fraction of routing nodes that were free.
    pub free_fraction: f64,
    /// Things worth a warning (an obstacle in front of a face, narrow mesh bands, …).
    pub notes: Vec<String>,
}

impl Connection {
    /// Total tube centre-line length, mm.
    pub fn tube_length(&self) -> f64 {
        self.chains.iter().map(|c| route::length(c)).sum()
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

/// The port of one connect face (`index` names it in errors, 0-based).
///
/// # Errors
/// `InvalidValue` on `faces` for a face without area; BVH errors; cancellation.
pub fn port(
    face: &Arc<IndexedMesh>,
    index: usize,
    params: &ConnectParams,
    ctx: &JobCtx,
) -> ImplicitResult<Port> {
    let mut area = 0.0;
    let mut centroid = Vec3::ZERO;
    for t in &face.tris {
        let [a, b, c] = t.map(|i| face.positions[i as usize]);
        let w = 0.5 * (b - a).cross(c - a).length();
        area += w;
        centroid += (a + b + c) * (w / 3.0);
    }
    if !(area > 1e-12 && area.is_finite()) {
        return Err(invalid(
            "faces",
            format!("connect face {} has no area", index + 1),
        ));
    }
    let centroid = centroid / area;
    let spatial = MeshSpatial::build(Arc::clone(face), &BvhOpts::default(), ctx)?;
    let Some(cp) = spatial.closest_point(centroid, f64::INFINITY) else {
        return Err(invalid(
            "faces",
            format!("connect face {} has no area", index + 1),
        ));
    };
    let t = face.tris[cp.face.0 as usize].map(|i| face.positions[i as usize]);
    let mut normal = (t[1] - t[0]).cross(t[2] - t[0]);
    let n = normal.length();
    if n.is_nan() || n <= 1e-300 {
        // A sliver at the anchor: the face's mean normal.
        normal = face
            .tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| face.positions[i as usize]);
                (b - a).cross(c - a)
            })
            .sum();
    }
    let l = normal.length();
    if !(l > 1e-300 && l.is_finite()) {
        return Err(invalid(
            "faces",
            format!("connect face {} has no normal", index + 1),
        ));
    }
    let normal = normal / l;
    Ok(Port {
        anchor: cp.point,
        normal,
        standoff: cp.point + normal * params.standoff(),
        area,
    })
}

/// The smallest mesh distance band among the `MeshSdf` nodes of `g` (`None` without mesh
/// nodes).
fn mesh_band(g: &SdfGraph) -> Option<f64> {
    g.nodes()
        .iter()
        .filter_map(|n| match n {
            Node::MeshSdf(m) => Some(m.band()),
            _ => None,
        })
        .reduce(f64::min)
}

/// `b.import(g)` offset outward by `by` (no node for 0).
fn grown(b: &mut GraphBuilder, g: &SdfGraph, by: f64) -> ImplicitResult<NodeId> {
    let n = b.import(g);
    if by == 0.0 {
        return Ok(n);
    }
    b.add(Node::Offset {
        child: n,
        distance: Scalar::Const(by),
    })
}

/// The keep-out graph `min(obstacle − clearance, bodies)`, its Lipschitz bound and the value
/// at which clamped mesh distances start (`None` without obstacles and bodies).
fn keep_out(input: &ConnectInput<'_>) -> ImplicitResult<Option<(SdfGraph, f64)>> {
    let p = &input.params;
    let mut b = GraphBuilder::new();
    let mut root: Option<NodeId> = None;
    let mut cap = f64::INFINITY;
    let parts = input
        .obstacles
        .iter()
        .map(|g| (g, p.clearance))
        .chain(input.bodies.iter().map(|g| (g, 0.0)));
    for (g, by) in parts {
        if let Some(band) = mesh_band(g) {
            cap = cap.min(band - by);
        }
        let n = grown(&mut b, g, by)?;
        root = Some(match root {
            None => n,
            Some(a) => b.add(Node::Bool {
                op: BoolOp::Union,
                a,
                b: n,
                blend: 0.0,
            })?,
        });
    }
    let Some(root) = root else {
        return Ok(None);
    };
    // Clamped mesh distances are at least `cap`, minus a hair for rounding.
    Ok(Some((b.finish_field(root)?, cap - 1e-9)))
}

/// The routing box: the standoffs and anchors, plus the keep-out bounds near them (clipped to
/// the ports' box grown by its diagonal), grown by the route radius and two cells.
fn route_box(ports: &[Port], keep: Option<&SdfGraph>, params: &ConnectParams) -> Aabb3 {
    let mut b0 = Aabb3::from_points(ports.iter().flat_map(|p| [p.anchor, p.standoff]));
    let reach = b0.diagonal() + 4.0 * params.route_radius();
    let near = b0.expanded(reach);
    if let Some(k) = keep {
        let kb = k.bounds_at(params.route_radius());
        let clipped = Aabb3 {
            min: kb.min.max(near.min),
            max: kb.max.min(near.max),
        };
        if clipped.min.cmple(clipped.max).all() {
            b0 = b0.union(&clipped);
        }
    }
    b0.expanded(2.0 * params.route_radius() + params.radius)
}

/// The automatic routing cell of a box.
fn auto_cell(b: &Aabb3) -> f64 {
    let s = b.size();
    let longest = s.max_element().max(1e-6);
    let vol = (s.x.max(1e-6)) * (s.y.max(1e-6)) * (s.z.max(1e-6));
    (longest / ROUTE_CELLS).max((vol / MAX_ROUTE_NODES as f64).cbrt())
}

/// Builds the connecting shape (see the module docs). Runs on rayon through `ctx` (progress,
/// cancellation).
///
/// # Errors
/// `InvalidValue` on `faces` (fewer than two, more than [`MAX_CONNECT_FACES`], a face without
/// area, no room for a tube in front of a face, a face that cannot be reached without
/// crossing an obstacle's clearance), on `radius` / `clearance` / `blend` / `pad` /
/// `route_cell` for bad sizes; mesh errors of the pads; cancellation.
pub fn connect(input: &ConnectInput<'_>, ctx: &JobCtx) -> ImplicitResult<Connection> {
    let p = input.params;
    p.validate()?;
    let n = input.faces.len();
    if n < 2 {
        return Err(invalid("faces", "pick at least two faces to connect"));
    }
    if n > MAX_CONNECT_FACES {
        return Err(invalid(
            "faces",
            format!("at most {MAX_CONNECT_FACES} faces can be connected"),
        ));
    }
    let mut notes = Vec::new();
    ctx.progress_msg(0.0, "connect faces");
    let mut ports = Vec::with_capacity(n);
    for (i, f) in input.faces.iter().enumerate() {
        ctx.checkpoint()?;
        ports.push(port(f, i, &p, &ctx.sub(0.0, 0.02))?);
    }
    let keep = keep_out(input)?;
    let keep_view = KeepOut {
        graph: keep.as_ref().map(|(g, _)| g),
        lipschitz: keep.as_ref().map_or(1.0, |(g, _)| g.lipschitz().max(1.0)),
        cap: keep.as_ref().map_or(f64::INFINITY, |(_, c)| *c),
    };
    let need = p.route_radius();

    // Routing grid.
    let rb = route_box(&ports, keep.as_ref().map(|(g, _)| g), &p);
    let h = p.route_cell.unwrap_or_else(|| auto_cell(&rb));
    let dims = rb
        .size()
        .to_array()
        .map(|s| ((s / h).ceil() as usize + 1).max(2));
    if dims.iter().product::<usize>() > 4 * MAX_ROUTE_NODES {
        return Err(invalid(
            "route_cell",
            format!(
                "the routing cell {h} mm needs {} × {} × {} nodes; use a larger cell",
                dims[0], dims[1], dims[2]
            ),
        ));
    }
    let grid = Grid {
        origin: rb.min,
        h,
        dims,
    };
    if keep_view.cap < need + keep_view.lipschitz * h * 3f64.sqrt() {
        notes.push(format!(
            "a mesh distance band is narrower than routing needs ({:.2} mm); tubes may pass \
             closer to obstacles than planned and be cut there",
            p.min_mesh_band(h)
        ));
    }
    let threshold = need + keep_view.lipschitz * h * 0.5 * 3f64.sqrt();
    let free = route::free_map(&grid, &keep_view, threshold, &ctx.sub(0.02, 0.5))?;
    let free_count = free.iter().filter(|f| **f).count();

    // Obstacles in front of the faces.
    let min_step = 0.02 * h;
    if !input.obstacles.is_empty()
        && let Some((og, cap)) = keep_out(&ConnectInput {
            bodies: &[],
            ..*input
        })?
    {
        let ov = KeepOut {
            graph: Some(&og),
            lipschitz: og.lipschitz().max(1.0),
            cap,
        };
        for (i, port) in ports.iter().enumerate() {
            if !ov.segment_clear(port.anchor, port.standoff, p.radius, min_step) {
                notes.push(format!(
                    "an obstacle is closer than the clearance in front of face {}; the \
                     connection there may be cut",
                    i + 1
                ));
            }
        }
    }

    // Start nodes: free nodes near each standoff that the standoff reaches in a clear line.
    let mut starts = Vec::with_capacity(n);
    for (i, port) in ports.iter().enumerate() {
        ctx.checkpoint()?;
        let c = grid.nearest(port.standoff);
        let mut best: Option<(f64, usize)> = None;
        for reach in [1isize, 2, 3] {
            for dk in -reach..=reach {
                for dj in -reach..=reach {
                    for di in -reach..=reach {
                        let (Some(x), Some(y), Some(z)) = (
                            c[0].checked_add_signed(di),
                            c[1].checked_add_signed(dj),
                            c[2].checked_add_signed(dk),
                        ) else {
                            continue;
                        };
                        if x >= dims[0] || y >= dims[1] || z >= dims[2] {
                            continue;
                        }
                        let node = grid.index([x, y, z]);
                        if !free[node] {
                            continue;
                        }
                        let d = (grid.point(node) - port.standoff).length();
                        if best.is_some_and(|(bd, bn)| (bd, bn) <= (d, node)) {
                            continue;
                        }
                        if keep_view.segment_clear(port.standoff, grid.point(node), need, min_step)
                        {
                            best = Some((d, node));
                        }
                    }
                }
            }
            if best.is_some() {
                break;
            }
        }
        let Some((_, node)) = best else {
            return Err(invalid(
                "faces",
                format!(
                    "there is no room for a tube in front of face {}: lower the clearance or \
                     the tube size, or move the obstacle",
                    i + 1
                ),
            ));
        };
        starts.push(node);
    }

    // Tree.
    let branches = match route::steiner_tree(&grid, &free, &starts, &ctx.sub(0.5, 0.8)) {
        Ok(b) => b,
        Err(TreeError::Cancelled(e)) => return Err(e),
        Err(TreeError::Unreachable(ports)) => {
            let list: Vec<String> = ports.iter().map(|p| (p + 1).to_string()).collect();
            return Err(invalid(
                "faces",
                format!(
                    "face {} cannot be reached without passing closer than the clearance to an \
                     obstacle; lower the clearance or the tube size",
                    list.join(", ")
                ),
            ));
        }
    };

    // Chains, shortened and smoothed.
    ctx.progress_msg(0.8, "smooth tubes");
    let anchors: Vec<Point3> = ports.iter().map(|p| p.anchor).collect();
    let standoffs: Vec<Point3> = ports.iter().map(|p| p.standoff).collect();
    let mut chains = route::chains(&grid, &branches, &starts, &anchors, &standoffs);
    for c in &mut chains {
        ctx.checkpoint()?;
        let mut s = route::shorten(c, &keep_view, need, min_step);
        for _ in 0..SMOOTHING_ROUNDS {
            s = route::smooth(&s, &keep_view, need, min_step);
        }
        *c = s;
    }

    // Graph.
    ctx.progress_msg(0.9, "build shape");
    let graph = build_graph(input, &chains, h, &ctx.sub(0.9, 1.0))?;
    ctx.progress(1.0);
    Ok(Connection {
        graph,
        ports,
        chains: chains.into_iter().map(|c| c.points).collect(),
        route_cell: h,
        route_dims: dims,
        free_fraction: free_count as f64 / grid.len().max(1) as f64,
        notes,
    })
}

fn build_graph(
    input: &ConnectInput<'_>,
    chains: &[route::Chain],
    route_cell: f64,
    ctx: &JobCtx,
) -> ImplicitResult<SdfGraph> {
    let p = &input.params;
    let mut b = GraphBuilder::new();
    let mut acc: Option<NodeId> = None;
    let smooth = |b: &mut GraphBuilder, acc: Option<NodeId>, x: NodeId| -> ImplicitResult<NodeId> {
        match acc {
            None => Ok(x),
            Some(a) => b.add(Node::Bool {
                op: BoolOp::Union,
                a,
                b: x,
                blend: p.blend,
            }),
        }
    };
    if let Some(t) = p.pad {
        for (i, face) in input.faces.iter().enumerate() {
            ctx.checkpoint()?;
            ctx.progress_msg(i as f32 / input.faces.len() as f32, "face pads");
            let m = Arc::new(pad_mesh(face, t)?);
            let spatial = MeshSpatial::build(m, &BvhOpts::default(), ctx)?;
            spatial.prepare_winding(ctx)?;
            let band = t + p.radius + 2.0 * p.blend + 2.0 * route_cell + 1.0;
            let node = b.add(Node::MeshSdf(Arc::new(MeshSdf::new(
                Arc::new(spatial),
                band,
            ))))?;
            acc = Some(smooth(&mut b, acc, node)?);
        }
    }
    for c in chains {
        let mut chain: Option<NodeId> = None;
        for w in c.points.windows(2) {
            let cap = b.add(Node::Prim(Primitive::Capsule {
                a: w[0],
                b: w[1],
                r: p.radius,
            }))?;
            chain = Some(match chain {
                None => cap,
                Some(a) => b.add(Node::Bool {
                    op: BoolOp::Union,
                    a,
                    b: cap,
                    blend: 0.0,
                })?,
            });
        }
        if let Some(cn) = chain {
            acc = Some(smooth(&mut b, acc, cn)?);
        }
    }
    let Some(mut root) = acc else {
        return Err(invalid("faces", "nothing to connect"));
    };
    for o in input.obstacles {
        let cut = grown(&mut b, o, p.clearance)?;
        root = b.add(Node::Bool {
            op: BoolOp::Difference,
            a: root,
            b: cut,
            blend: p.blend,
        })?;
    }
    for body in input.bodies {
        let cut = b.import(body);
        root = b.add(Node::Bool {
            op: BoolOp::Difference,
            a: root,
            b: cut,
            blend: 0.0,
        })?;
    }
    b.finish(root)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]

    use super::*;

    /// A square face `size` wide centred at `c`, facing `n` (±X, ±Y or ±Z).
    fn square(c: Point3, n: Vec3, size: f64) -> Arc<IndexedMesh> {
        let u = if n.x.abs() > 0.5 { Vec3::Y } else { Vec3::X };
        let v = n.cross(u);
        let h = 0.5 * size;
        let pts = vec![
            c - u * h - v * h,
            c + u * h - v * h,
            c + u * h + v * h,
            c - u * h + v * h,
        ];
        Arc::new(IndexedMesh::new(pts, vec![[0, 1, 2], [0, 2, 3]]).unwrap())
    }

    fn sphere(c: Point3, r: f64) -> Arc<SdfGraph> {
        let mut b = GraphBuilder::new();
        let s = b.add(Node::Prim(Primitive::Sphere { r })).unwrap();
        let x = b
            .add(Node::Xform {
                child: s,
                xf: crate::Similarity::translation(c),
            })
            .unwrap();
        Arc::new(b.finish(x).unwrap())
    }

    #[test]
    fn ports_sit_on_the_face_centre_and_face_outward() {
        let f = square(Point3::new(1.0, 2.0, 3.0), Vec3::Z, 10.0);
        let p = port(
            &f,
            0,
            &ConnectParams::new(2.0, 1.0, 1.0),
            &JobCtx::detached(),
        )
        .unwrap();
        assert!((p.anchor - Point3::new(1.0, 2.0, 3.0)).length() < 1e-12);
        assert!((p.normal - Vec3::Z).length() < 1e-12);
        assert!((p.area - 100.0).abs() < 1e-9);
        assert!((p.standoff.z - (3.0 + 2.0 + 2.0 + 1.0)).abs() < 1e-12);
    }

    #[test]
    fn two_faces_around_a_sphere_keep_the_clearance() {
        let faces = [
            square(Point3::new(-30.0, 0.0, 0.0), Vec3::X, 8.0),
            square(Point3::new(30.0, 0.0, 0.0), -Vec3::X, 8.0),
        ];
        let obstacle = sphere(Point3::ZERO, 8.0);
        let params = ConnectParams::new(2.0, 2.0, 1.0);
        let c = connect(
            &ConnectInput {
                faces: &faces,
                bodies: &[],
                obstacles: &[Arc::clone(&obstacle)],
                params,
            },
            &JobCtx::detached(),
        )
        .unwrap();
        assert_eq!(c.chains.len(), 1);
        // Every centre-line point keeps radius + clearance to the sphere.
        for w in c.chains[0].windows(2) {
            for k in 0..=20 {
                let q = w[0] + (w[1] - w[0]) * (k as f64 / 20.0);
                assert!(q.length() >= 8.0 + 2.0 + 2.0 - 1e-6, "{q:?}");
            }
        }
        // The graph is solid at both anchors' fronts and empty in the keep-out.
        assert!(c.graph.eval(Point3::new(-29.5, 0.0, 0.0)) < 0.0);
        assert!(c.graph.eval(Point3::new(29.5, 0.0, 0.0)) < 0.0);
        assert!(c.graph.eval(Point3::ZERO) > 0.0);
        // Deterministic.
        let again = connect(
            &ConnectInput {
                faces: &faces,
                bodies: &[],
                obstacles: &[obstacle],
                params,
            },
            &JobCtx::detached(),
        )
        .unwrap();
        assert_eq!(again.graph.hash(), c.graph.hash());
    }

    #[test]
    fn bad_inputs_name_their_field() {
        let f = square(Point3::ZERO, Vec3::Z, 4.0);
        let one = [Arc::clone(&f)];
        let err = |faces: &[Arc<IndexedMesh>], params: ConnectParams| match connect(
            &ConnectInput {
                faces,
                bodies: &[],
                obstacles: &[],
                params,
            },
            &JobCtx::detached(),
        ) {
            Err(ImplicitError::InvalidValue { field, .. }) => field,
            other => panic!("{other:?}"),
        };
        assert_eq!(err(&one, ConnectParams::new(1.0, 1.0, 1.0)), "faces");
        let two = [
            Arc::clone(&f),
            square(Point3::new(0.0, 0.0, 20.0), -Vec3::Z, 4.0),
        ];
        assert_eq!(err(&two, ConnectParams::new(0.0, 1.0, 1.0)), "radius");
        assert_eq!(err(&two, ConnectParams::new(1.0, -1.0, 1.0)), "clearance");
        assert_eq!(err(&two, ConnectParams::new(1.0, 1.0, f64::NAN)), "blend");
    }

    #[test]
    fn a_face_inside_an_obstacle_has_no_room() {
        let faces = [
            square(Point3::ZERO, Vec3::Z, 4.0),
            square(Point3::new(40.0, 0.0, 0.0), Vec3::Z, 4.0),
        ];
        let obstacle = sphere(Point3::new(0.0, 0.0, 4.0), 3.0);
        match connect(
            &ConnectInput {
                faces: &faces,
                bodies: &[],
                obstacles: &[obstacle],
                params: ConnectParams::new(1.0, 1.0, 0.5),
            },
            &JobCtx::detached(),
        ) {
            Err(ImplicitError::InvalidValue { field, msg }) => {
                assert_eq!(field, "faces");
                assert!(msg.contains("face 1"), "{msg}");
            }
            other => panic!("{other:?}"),
        }
    }
}
