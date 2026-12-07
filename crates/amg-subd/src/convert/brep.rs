//! Faces + sewing + solid through the kernel (FRM-06, note §7.4).

use amg_brep::geom::{FaceBounds, Surface, Tag};
use amg_brep::{BrepKernel, InputSub, OpResult, Relation, SewOpts, Shape, SubKind, SubShape};
use amg_core::Point3;
use amg_jobs::JobCtx;

use super::pack::GridMap;
use super::{BrepOpts, ConversionReport, PatchSurface, to_patches};
use crate::error::SubdError;
use crate::mesh::SubdMesh;

/// Patch corners closer than this (mm) to a face edge's end are that edge's ends.
const CORNER_MATCH: f64 = 1e-6;
/// Cage vertices closer than this (mm) to a sewn edge's end are that end (sewing moves
/// vertices within its tolerance).
const SIDE_MATCH: f64 = 1e-4;

/// Faces + sew + solid via the kernel: one face per [`to_patches`] patch (`make_face`,
/// `FaceBounds::Natural`), sewn with history (`sew`, cutting the cage edges an n-gon or a split
/// face halves and the sides of packed patches where a neighbour ends), a solid when the cage
/// is closed (an open cage gives an open shell).
///
/// `OpResult.history` is the sewing's (operand `i` = patch `i`) plus the tags: every output
/// face carries its patch's [`super::face_tag`], every output edge the tag of the patch side it
/// came from ([`super::edge_tag`], [`super::inner_edge_tag`]; for an edge the sewing cut, the
/// half's tag; for one along several cage edges, the lowest edge's). Progress: patches 0–30 %,
/// faces 30–60 %, sewing 60–100 %.
///
/// # Errors
/// As [`to_patches`]; [`SubdError::Kernel`] when the kernel fails (no backend, a face OCCT
/// rejects, sewing that leaves a closed cage open).
pub fn to_brep(
    m: &SubdMesh,
    k: &dyn BrepKernel,
    o: &BrepOpts,
    ctx: &JobCtx,
) -> Result<(OpResult, ConversionReport), SubdError> {
    let (patches, report) = to_patches(m, o, &ctx.sub(0.0, 0.3))?;
    let n = patches.len();
    let mut faces: Vec<Shape> = Vec::with_capacity(n);
    for (i, p) in patches.iter().enumerate() {
        if i % 64 == 0 {
            ctx.checkpoint()?;
            #[allow(
                clippy::cast_precision_loss,
                clippy::cast_possible_truncation,
                reason = "progress fraction"
            )]
            ctx.progress_msg(0.3 + 0.3 * (i as f64 / n as f64) as f32, "Building faces");
        }
        let surface = Surface::BSpline((&p.surface).into());
        faces.push(k.make_face(&surface, &FaceBounds::Natural, o.sew_tol)?.face);
    }
    ctx.checkpoint()?;
    ctx.progress_msg(0.6, "Sewing faces");
    let opts = SewOpts {
        tol: o.sew_tol,
        non_manifold: false,
        make_solid: m.cage().is_closed(),
    };
    let mut res = k.sew(&faces, &opts, &ctx.sub(0.6, 1.0))?;
    add_tags(&mut res, &faces, &patches);
    ctx.progress(1.0);
    Ok((res, report))
}

/// Output sub-shapes of input `sub` of operand `i`.
fn outputs(res: &OpResult, i: usize, sub: SubShape) -> Vec<SubShape> {
    let input = InputSub {
        operand: u16::try_from(i).unwrap_or(u16::MAX),
        sub,
    };
    res.history
        .of_input(input)
        .flat_map(|r| match r {
            Relation::Modified(o) | Relation::Generated(o) => o.to_vec(),
            Relation::Kept(o) => vec![*o],
            Relation::Deleted => Vec::new(),
        })
        .collect()
}

/// Tags of the output edges `pieces` that side `side` of a packed patch became: the lowest cage
/// edge each one runs along. A piece that ends inside a cage edge gets none here; the
/// neighbour that cut it there has its tag.
fn side_piece_tags(
    out: &Shape,
    pieces: &[SubShape],
    p: &PatchSurface,
    g: &GridMap,
    side: usize,
) -> Vec<(SubShape, Tag)> {
    let points: Vec<Point3> = g
        .side_params(side)
        .iter()
        .map(|st| p.surface.eval(st[0], st[1]))
        .collect();
    let nearest = |v: Point3| {
        let dist = |i: &usize| (points[*i] - v).length();
        (0..points.len())
            .min_by(|a, b| dist(a).total_cmp(&dist(b)))
            .filter(|i| dist(i) < SIDE_MATCH)
    };
    pieces
        .iter()
        .filter(|o| o.kind == SubKind::Edge)
        .filter_map(|&o| {
            let [a, b] = out
                .edge_vertices(amg_brep::EdgeId(o.index))
                .map(|v| out.vertex_point(v));
            let (a, b) = (nearest(a)?, nearest(b)?);
            Some((o, g.side_tag(side, a.min(b)..a.max(b))?))
        })
        .collect()
}

/// Face and edge tags into `res.history.tags` (sorted by sub-shape, one tag each; where two
/// patch sides give one output edge, the larger tag, i.e. the more specific segment, wins).
fn add_tags(res: &mut OpResult, faces: &[Shape], patches: &[PatchSurface]) {
    let mut tags: Vec<(SubShape, Tag)> = res.history.tags.clone();
    for (i, (f, p)) in faces.iter().zip(patches).enumerate() {
        let face0 = SubShape {
            kind: SubKind::Face,
            index: 0,
        };
        let tag = super::face_tag(p.face, p.sub);
        tags.extend(outputs(res, i, face0).into_iter().map(|o| (o, tag)));
        let size = p.grid_size().map(|n| n as f64);
        let corners = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
            .map(|c: [f64; 2]| p.surface.eval(c[0] * size[0], c[1] * size[1]));
        for &e in f.face_edges(amg_brep::FaceId(0)) {
            let [a, b] = f.edge_vertices(e).map(|v| f.vertex_point(v));
            let near = |x: Point3, y: Point3| (x - y).length() < CORNER_MATCH;
            let Some(side) = (0..4).find(|&s| {
                let (c0, c1) = (corners[s], corners[(s + 1) % 4]);
                (near(a, c0) && near(b, c1)) || (near(a, c1) && near(b, c0))
            }) else {
                continue;
            };
            let sub = SubShape {
                kind: SubKind::Edge,
                index: e.0,
            };
            let pieces = outputs(res, i, sub);
            if let Some(g) = &p.grid {
                tags.extend(side_piece_tags(&res.shape, &pieces, p, g, side));
            } else {
                let tag = p.edge_tags[side];
                tags.extend(pieces.into_iter().map(|o| (o, tag)));
            }
        }
    }
    tags.sort();
    // Keep the largest tag per sub-shape.
    let mut out: Vec<(SubShape, Tag)> = Vec::with_capacity(tags.len());
    for (s, t) in tags {
        match out.last_mut() {
            Some(last) if last.0 == s => last.1 = last.1.max(t),
            _ => out.push((s, t)),
        }
    }
    res.history.tags = out;
}
