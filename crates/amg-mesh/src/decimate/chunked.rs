//! Chunked parallel MESH-07 (IMP-17; the MESH-10 robust-shell pattern, moved into
//! `amg-mesh`).
//!
//! Faces go to the cubic chunk of their centroid. A vertex used by faces of two or more chunks
//! is a seam vertex and is locked in every chunk, so the chunks decimate independently (in
//! parallel) and stitch back by their seam vertices, which keep their exact positions. A
//! second pass on a grid shifted by half a chunk decimates the bands left along the first
//! pass's seams, and a last pass decimates the (by then much smaller) mesh in one piece, so no
//! seam is left. The topology is what MESH-07 keeps in one piece (closed stays closed,
//! manifold stays manifold); the result is identical for any thread count.
//!
//! With [`ChunkedDecimateOpts::avoid_new_self_intersections`] every pass ends with a MESH-19
//! check: a chunk whose changed faces take part in an intersecting pair is decimated again at
//! a quarter of the error, then kept as it was; repeated until no changed face intersects
//! (after a redo only faces near the redone chunks are checked again). So every intersecting
//! pair of the output was already a pair of the input.

use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::{CollapseFilter, DecimateOpts, DecimateTarget, Extra, run};
use crate::{
    BvhOpts, IndexedMesh, MeshError, MeshResult, MeshSpatial, SelfIntersectOpts, self_intersections,
};

/// Chunks with fewer faces than this are kept as they are (too small to gain anything).
pub const CHUNK_MIN_FACES: usize = 64;

/// The final one-piece pass ([`ChunkedDecimateOpts::final_pass`]) runs only on meshes of at
/// most this many faces after the chunked passes: it is single-threaded, and a single new
/// intersecting pair reverts all of it (on R2's 0.77 M faces it took 10 s and was reverted).
/// After two shifted chunked passes only the points where both grids' seams cross are left
/// undecimated, which matters on small meshes (a decimated box) and not on big ones.
pub const FINAL_PASS_MAX_FACES: usize = 100_000;

/// Options of [`decimate_chunked`].
#[derive(Clone, Debug)]
pub struct ChunkedDecimateOpts {
    /// MESH-07 options of every chunk. A `FaceCount` or `Ratio` target is the goal of the
    /// whole run (each chunk gets the ratio its pass still needs); `protected_faces` lock their
    /// corners as in [`super::decimate`].
    pub decimate: DecimateOpts,
    /// Edge of the cubic chunks, mm (finite, > 0). About 32 raw edge lengths keeps the seam
    /// bands small and the chunks many.
    pub chunk_edge: f64,
    /// Decimate again on a grid shifted by half a chunk (reduces the bands of undecimated
    /// faces along the first seams). Default `true`.
    pub second_pass: bool,
    /// Finish with one pass over the whole reduced mesh in one piece when it has at most
    /// [`FINAL_PASS_MAX_FACES`] faces (single-threaded; no seam is left). Default `true`.
    pub final_pass: bool,
    /// Demote chunks whose decimated faces intersect other faces (see the module docs).
    /// Default `true`.
    pub avoid_new_self_intersections: bool,
}

impl ChunkedDecimateOpts {
    /// `decimate` in chunks of `chunk_edge` mm, two chunked passes and a final one, no new
    /// self-intersections.
    pub fn new(decimate: DecimateOpts, chunk_edge: f64) -> Self {
        Self {
            decimate,
            chunk_edge,
            second_pass: true,
            final_pass: true,
            avoid_new_self_intersections: true,
        }
    }
}

/// Outcome of [`decimate_chunked`].
#[derive(Clone, Debug, PartialEq)]
pub struct ChunkedDecimateReport {
    /// Input face count.
    pub faces_before: usize,
    /// Output face count.
    pub faces_after: usize,
    /// Chunks of the first pass.
    pub chunks: usize,
    /// Chunk results replaced because their faces intersected (all passes).
    pub demotions: usize,
    /// Chunks kept undecimated after demotions (all passes).
    pub reverted_chunks: usize,
    /// Intersecting pairs in the output, when they were checked
    /// ([`ChunkedDecimateOpts::avoid_new_self_intersections`]).
    pub self_intersections: Option<usize>,
    /// Largest area-weighted RMS plane distance (mm) over the accepted collapses.
    pub max_quadric_error: f64,
}

/// Decimates `m` with MESH-07 in parallel chunks (module docs); `filter` tests every collapse
/// as in [`super::decimate_filtered`]. Vertex attributes and face groups are not carried over
/// (the output has the default group); use [`super::decimate`] for meshes that need them.
///
/// # Errors
/// [`MeshError::Empty`] without faces, [`MeshError::InvalidOption`] for a bad chunk edge or
/// decimation option, [`MeshError::Cancelled`].
pub fn decimate_chunked(
    m: &IndexedMesh,
    opts: &ChunkedDecimateOpts,
    filter: Option<&dyn CollapseFilter>,
    ctx: &JobCtx,
) -> MeshResult<(IndexedMesh, ChunkedDecimateReport)> {
    let nf = m.tris.len();
    if nf == 0 {
        return Err(MeshError::Empty);
    }
    if !(opts.chunk_edge.is_finite() && opts.chunk_edge > 0.0) {
        return Err(MeshError::InvalidOption {
            name: "chunk_edge",
            reason: "must be finite and > 0".into(),
        });
    }
    let mut dopts = opts.decimate.clone();
    dopts.preserve_attributes = false;
    // Face-count goals (a count, or a ratio of the input) hold for the whole run: each pass
    // aims at the ratio still missing.
    let goal = match dopts.target {
        DecimateTarget::FaceCount(n) => Some(n.max(4) as f64),
        DecimateTarget::Ratio(r) if r > 0.0 && r.is_finite() => Some(r * nf as f64),
        _ => None,
    };
    if let Some(g) = goal {
        dopts.target = DecimateTarget::Ratio((g / nf as f64).min(1.0));
    }
    let mut locked = vec![false; m.positions.len()];
    if let Some(p) = dopts.protected_faces.take() {
        if p.len() != nf {
            return Err(MeshError::InvalidOption {
                name: "protected_faces",
                reason: format!("has {} flags for {nf} faces", p.len()),
            });
        }
        for (t, _) in m.tris.iter().zip(&p).filter(|(_, k)| **k) {
            for &v in t {
                locked[v as usize] = true;
            }
        }
    }
    // Validates the options once (an invalid option fails here, not in a chunk).
    let probe = IndexedMesh::new(
        vec![Point3::ZERO, Point3::X, Point3::Y, Point3::Z],
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
    )?;
    run(&probe, &dopts, Extra::default(), &JobCtx::detached())?;

    let mesh = IndexedMesh::new(m.positions.clone(), m.tris.clone())?;
    let edge = opts.chunk_edge;
    let first = pass(
        &mesh,
        &locked,
        &dopts,
        opts,
        filter,
        edge,
        Vec3::ZERO,
        &ctx.sub(0.0, 0.6),
    )?;
    let mut rep = ChunkedDecimateReport {
        faces_before: nf,
        faces_after: first.mesh.tris.len(),
        chunks: first.chunks,
        demotions: first.demotions,
        reverted_chunks: first.reverted,
        self_intersections: first.pairs,
        max_quadric_error: first.max_err,
    };
    let mut out = first;
    // A single chunk was the whole mesh already.
    let mut more: Vec<(f64, Vec3, JobCtx)> = Vec::new();
    if out.chunks > 1 {
        if opts.second_pass {
            more.push((edge, Vec3::splat(0.5 * edge), ctx.sub(0.6, 0.8)));
        }
        if opts.final_pass {
            more.push((f64::INFINITY, Vec3::ZERO, ctx.sub(0.8, 1.0)));
        }
    }
    for (edge, shift, sub) in more {
        if edge.is_infinite() && out.mesh.tris.len() > FINAL_PASS_MAX_FACES {
            break;
        }
        if let Some(g) = goal {
            let now = out.mesh.tris.len() as f64;
            if now <= g {
                break;
            }
            dopts.target = DecimateTarget::Ratio(g / now);
        }
        let next = pass(
            &out.mesh,
            &out.locked,
            &dopts,
            opts,
            filter,
            edge,
            shift,
            &sub,
        )?;
        rep.demotions += next.demotions;
        rep.reverted_chunks += next.reverted;
        rep.self_intersections = next.pairs;
        rep.max_quadric_error = rep.max_quadric_error.max(next.max_err);
        out = next;
    }
    ctx.progress(1.0);
    rep.faces_after = out.mesh.tris.len();
    Ok((out.mesh, rep))
}

/// One pass over one chunk grid.
struct PassOut {
    mesh: IndexedMesh,
    /// Locked flags carried to the output vertices.
    locked: Vec<bool>,
    chunks: usize,
    demotions: usize,
    reverted: usize,
    pairs: Option<usize>,
    max_err: f64,
}

/// A decimated chunk: output vertices (positions and their vertex in the pass input), faces
/// over them, which faces changed, largest quadric error.
struct Piece {
    positions: Vec<Point3>,
    src: Vec<u32>,
    tris: Vec<[u32; 3]>,
    changed: Vec<bool>,
    max_err: f64,
}

/// Demotion levels of a chunk: the options, a quarter of the error, unchanged.
const LEVELS: u8 = 3;

/// The options of demotion `level`, or `None` for "keep the chunk as it is".
fn level_opts(base: &DecimateOpts, level: u8) -> Option<DecimateOpts> {
    match level {
        0 => Some(base.clone()),
        1 => {
            let DecimateTarget::MaxError(e) = base.target else {
                return None;
            };
            Some(DecimateOpts {
                target: DecimateTarget::MaxError(0.25 * e),
                max_error: base.max_error.map(|x| 0.25 * x),
                ..base.clone()
            })
        }
        _ => None,
    }
}

#[allow(clippy::too_many_arguments)]
fn pass(
    m: &IndexedMesh,
    locked: &[bool],
    dopts: &DecimateOpts,
    opts: &ChunkedDecimateOpts,
    filter: Option<&dyn CollapseFilter>,
    edge: f64,
    shift: Vec3,
    ctx: &JobCtx,
) -> MeshResult<PassOut> {
    let nv = m.positions.len();
    // An infinite edge puts every face in chunk 0 (one piece).
    let origin = m.aabb().min - shift;
    let cell = |p: Point3| {
        let c = ((p - origin) / edge).floor();
        let k = |v: f64| (v.max(0.0) as u64).min((1 << 21) - 1);
        (k(c.x) << 42) | (k(c.y) << 21) | k(c.z)
    };
    let keys: Vec<u64> = m
        .tris
        .par_iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            cell((a + b + c) / 3.0)
        })
        .collect();
    let mut uniq = keys.clone();
    uniq.par_sort_unstable();
    uniq.dedup();
    let chunk_of: Vec<u32> = keys
        .par_iter()
        .map(|k| uniq.binary_search(k).unwrap_or(0) as u32)
        .collect();
    drop(keys);
    let mut owner = vec![u32::MAX; nv];
    let mut seam = vec![false; nv];
    for (t, &c) in m.tris.iter().zip(&chunk_of) {
        for &v in t {
            let o = &mut owner[v as usize];
            if *o == u32::MAX {
                *o = c;
            } else if *o != c {
                seam[v as usize] = true;
            }
        }
    }
    drop(owner);
    let mut faces_of: Vec<Vec<u32>> = vec![Vec::new(); uniq.len()];
    for (f, &c) in chunk_of.iter().enumerate() {
        faces_of[c as usize].push(f as u32);
    }
    drop(chunk_of);
    let pin: Vec<bool> = seam.iter().zip(locked).map(|(s, l)| *s || *l).collect();
    ctx.checkpoint()?;

    let piece = |c: usize, level: u8| -> MeshResult<Piece> {
        if ctx.is_cancelled() {
            return Err(MeshError::Cancelled);
        }
        make_piece(m, &faces_of[c], &pin, dopts, level, filter)
    };
    let nchunks = uniq.len();
    let mut level = vec![0u8; nchunks];
    let mut pieces: Vec<Piece> = (0..nchunks)
        .into_par_iter()
        .map(|c| piece(c, 0))
        .collect::<MeshResult<_>>()?;
    ctx.progress(0.6);
    let mut demotions = 0;
    // Intersecting pairs of the stitched output, faces as (chunk, face of the chunk).
    let mut pairs: Vec<[(u32, u32); 2]> = Vec::new();
    // Chunks redone since the last check (`None`: nothing checked yet).
    let mut redone: Option<Vec<bool>> = None;
    loop {
        let (mesh, face_chunk, out_locked) = stitch(m, &seam, locked, &pieces)?;
        let max_err = pieces.iter().fold(0.0f64, |a, p| a.max(p.max_err));
        let done = |mesh, pairs| {
            let reverted = level.iter().filter(|&&l| l + 1 >= LEVELS).count();
            Ok(PassOut {
                mesh,
                locked: out_locked,
                chunks: nchunks,
                demotions,
                reverted,
                pairs,
                max_err,
            })
        };
        if !opts.avoid_new_self_intersections {
            return done(mesh, None);
        }
        let mut first = vec![0u32; nchunks + 1];
        for (c, p) in pieces.iter().enumerate() {
            first[c + 1] = first[c] + p.tris.len() as u32;
        }
        let ident = |f: crate::FaceId| {
            let c = face_chunk[f.0 as usize];
            (c, f.0 - first[c as usize])
        };
        // Pairs among faces of chunks that were not redone are unchanged; only pairs with a
        // face of a redone chunk are looked for again.
        let mesh = match &redone {
            None => {
                let (mesh, found) = intersecting_pairs(mesh, ctx)?;
                pairs = found.iter().map(|p| p.map(ident)).collect();
                mesh
            }
            Some(r) => {
                pairs.retain(|p| !r[p[0].0 as usize] && !r[p[1].0 as usize]);
                let (mesh, found) = pairs_near(mesh, &face_chunk, r, ctx)?;
                pairs.extend(found.iter().map(|p| p.map(ident)));
                mesh
            }
        };
        let mut demote: Vec<u32> = pairs
            .iter()
            .flatten()
            .filter(|(c, i)| pieces[*c as usize].changed[*i as usize])
            .map(|(c, _)| *c)
            .collect();
        demote.sort_unstable();
        demote.dedup();
        if demote.is_empty() {
            return done(mesh, Some(pairs.len()));
        }
        ctx.checkpoint()?;
        demotions += demote.len();
        let mut r = vec![false; nchunks];
        for &c in &demote {
            r[c as usize] = true;
            let l = &mut level[c as usize];
            *l += 1;
            // A level without options (no error target) means "unchanged".
            while *l + 1 < LEVELS && level_opts(dopts, *l).is_none() {
                *l += 1;
            }
        }
        redone = Some(r);
        let again: Vec<Piece> = demote
            .par_iter()
            .map(|&c| piece(c as usize, level[c as usize]))
            .collect::<MeshResult<_>>()?;
        for (&c, p) in demote.iter().zip(again) {
            pieces[c as usize] = p;
        }
    }
}

/// Decimates the faces `faces` of `m` at demotion `level` with the `pin` vertices locked.
fn make_piece(
    m: &IndexedMesh,
    faces: &[u32],
    pin: &[bool],
    base: &DecimateOpts,
    level: u8,
    filter: Option<&dyn CollapseFilter>,
) -> MeshResult<Piece> {
    let mut local = std::collections::HashMap::with_capacity(faces.len());
    let mut src: Vec<u32> = Vec::new();
    let mut positions = Vec::new();
    let tris: Vec<[u32; 3]> = faces
        .iter()
        .map(|&f| {
            m.tris[f as usize].map(|v| {
                *local.entry(v).or_insert_with(|| {
                    src.push(v);
                    positions.push(m.positions[v as usize]);
                    (src.len() - 1) as u32
                })
            })
        })
        .collect();
    let opts = if faces.len() >= CHUNK_MIN_FACES {
        level_opts(base, level)
    } else {
        None
    };
    let Some(opts) = opts else {
        let n = tris.len();
        return Ok(Piece {
            positions,
            src,
            tris,
            changed: vec![false; n],
            max_err: 0.0,
        });
    };
    let lock: Vec<bool> = src.iter().map(|&g| pin[g as usize]).collect();
    let piece = IndexedMesh::new(positions, tris)?;
    let extra = Extra {
        filter,
        locked: Some(&lock),
    };
    let (out, rep, trace) = run(&piece, &opts, extra, &JobCtx::detached())?;
    Ok(Piece {
        positions: out.positions,
        src: trace.vertex_src.iter().map(|&l| src[l as usize]).collect(),
        tris: out.tris,
        changed: trace.face_changed,
        max_err: rep.max_quadric_error,
    })
}

/// Output mesh of `pieces`: seam vertices first (input order, one slot each), then each
/// chunk's own vertices (faces in chunk order); plus each face's chunk and the carried locks.
type Stitched = (IndexedMesh, Vec<u32>, Vec<bool>);

fn stitch(
    m: &IndexedMesh,
    seam: &[bool],
    locked: &[bool],
    pieces: &[Piece],
) -> MeshResult<Stitched> {
    let nv = m.positions.len();
    let mut slot = vec![u32::MAX; nv];
    let mut positions = Vec::new();
    let mut out_locked = Vec::new();
    for v in 0..nv {
        if seam[v] {
            slot[v] = positions.len() as u32;
            positions.push(m.positions[v]);
            out_locked.push(locked[v]);
        }
    }
    let nf: usize = pieces.iter().map(|p| p.tris.len()).sum();
    let mut tris = Vec::with_capacity(nf);
    let mut face_chunk = Vec::with_capacity(nf);
    let mut map = Vec::new();
    for (c, p) in pieces.iter().enumerate() {
        map.clear();
        for (&pos, &g) in p.positions.iter().zip(&p.src) {
            if seam[g as usize] {
                map.push(slot[g as usize]);
            } else {
                map.push(positions.len() as u32);
                positions.push(pos);
                out_locked.push(locked[g as usize]);
            }
        }
        tris.extend(p.tris.iter().map(|t| t.map(|i| map[i as usize])));
        face_chunk.extend(std::iter::repeat_n(c as u32, p.tris.len()));
    }
    // Seam vertices whose faces all collapsed away elsewhere cannot exist (they are locked), so
    // every slot is used; `compact` would only reorder.
    let mesh = IndexedMesh::new(positions, tris)?;
    Ok((mesh, face_chunk, out_locked))
}

/// MESH-19 pairs of `m` with at least one face in a `redone` chunk (`face_chunk` per face):
/// the check runs on the faces of those chunks and every face whose box touches theirs
/// (vertex identity kept, so shared-vertex rules are the same as on the whole mesh). Gives
/// the mesh back.
fn pairs_near(
    m: IndexedMesh,
    face_chunk: &[u32],
    redone: &[bool],
    ctx: &JobCtx,
) -> MeshResult<(IndexedMesh, Vec<[crate::FaceId; 2]>)> {
    let fbox = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        (a.min(b).min(c), a.max(b).max(c))
    };
    let nchunks = redone.len();
    let mut cbox = vec![
        (
            Point3::splat(f64::INFINITY),
            Point3::splat(f64::NEG_INFINITY)
        );
        nchunks
    ];
    for (t, &c) in m.tris.iter().zip(face_chunk) {
        let (lo, hi) = fbox(t);
        let b = &mut cbox[c as usize];
        *b = (b.0.min(lo), b.1.max(hi));
    }
    let touch =
        |a: &(Point3, Point3), b: &(Point3, Point3)| a.0.cmple(b.1).all() && b.0.cmple(a.1).all();
    let hot: Vec<(Point3, Point3)> = (0..nchunks)
        .filter(|&c| redone[c])
        .map(|c| cbox[c])
        .collect();
    // Chunks that can hold a face touching a redone chunk.
    let near: Vec<bool> = cbox
        .iter()
        .map(|b| hot.iter().any(|h| touch(b, h)))
        .collect();
    let keep: Vec<bool> = m
        .tris
        .par_iter()
        .zip(face_chunk)
        .map(|(t, &c)| {
            let c = c as usize;
            redone[c]
                || (near[c] && {
                    let b = fbox(t);
                    hot.iter().any(|h| touch(&b, h))
                })
        })
        .collect();
    let mut map = vec![u32::MAX; m.positions.len()];
    let mut positions = Vec::new();
    let mut tris = Vec::new();
    let mut back = Vec::new();
    for (f, (t, _)) in m
        .tris
        .iter()
        .zip(&keep)
        .enumerate()
        .filter(|(_, (_, k))| **k)
    {
        tris.push(t.map(|v| {
            let s = &mut map[v as usize];
            if *s == u32::MAX {
                *s = positions.len() as u32;
                positions.push(m.positions[v as usize]);
            }
            *s
        }));
        back.push(f as u32);
    }
    if tris.is_empty() {
        return Ok((m, Vec::new()));
    }
    let (_, found) = intersecting_pairs(IndexedMesh::new(positions, tris)?, ctx)?;
    let found = found
        .into_iter()
        .map(|p| p.map(|f| crate::FaceId(back[f.0 as usize])))
        .filter(|p| p.iter().any(|f| redone[face_chunk[f.0 as usize] as usize]))
        .collect();
    Ok((m, found))
}

/// MESH-19 pairs of `m`; gives the mesh back.
fn intersecting_pairs(
    m: IndexedMesh,
    ctx: &JobCtx,
) -> MeshResult<(IndexedMesh, Vec<[crate::FaceId; 2]>)> {
    let spatial = MeshSpatial::build(Arc::new(m), &BvhOpts::default(), ctx)?;
    let pairs = self_intersections(&spatial, &SelfIntersectOpts::default(), ctx)?;
    let arc = Arc::clone(spatial.mesh());
    drop(spatial);
    Ok((Arc::unwrap_or_clone(arc), pairs))
}
