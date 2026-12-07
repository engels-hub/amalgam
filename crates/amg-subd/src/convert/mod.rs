//! SubD → NURBS B-rep conversion (S09 FRM-06, `docs/notes/subd-modeling.md` §7).
//!
//! [`to_patches`] is pure Rust: one bicubic B-spline surface per cage quad, `n` per n-gon (its
//! `n` sub-domains), and a quad (or n-gon sub-domain) with two or more extraordinary corners
//! split in 4 first, so every patch has at most one extraordinary corner. [`to_brep`] makes a
//! face per patch, sews them with history (`sew` cuts the cage edges that an n-gon or a split
//! face halves) and makes a solid when the cage is closed.
//!
//! **Exact patches.** The limit surface of a patch without an extraordinary corner is
//! piecewise bicubic over the patch table's quadtree (FRM-15): one polynomial per leaf. The
//! conversion takes the union of the leaf boundaries as knot lines, gets the Bézier net of each
//! cell from 4×4 exact evaluations, and extracts the B-spline control points with blossoms.
//! The limit surface is C2 inside a root face (infinitely sharp edges only run along cage
//! edges), so the knots are simple: a regular quad is one Bézier patch, a face next to a
//! semi-sharp crease gets interior knots at the dyadic lines its quadtree needs.
//!
//! **Extraordinary corners** (`ExtraordinaryMode::G1`, Rhino's "local G1x" shape): the patch
//! gets a double knot at `h = 2^-g` in u and v (`g = 1`, the note's knot at ½, unless a
//! semi-sharp crease near the vertex or the accuracy check needs a smaller corner cell). Every
//! cell outside `[0, h]²` stays exact; the corner cell is the bicubic whose free control points
//! are the limit point, the two edge handles along the exact limit tangents (lengths fitted to
//! the exact boundary curve, so both faces of an edge build the same curve) and the twist. The
//! twist is a least-squares fit that makes the cross-boundary derivative along both corner
//! edges perpendicular to the exact limit normal (G1 to every neighbour that does the same) and
//! keeps the cell on the limit surface. All faces around one vertex use the same corner-cell
//! size in edge units. A vertex whose faces miss 0.4° or 0.08 % of the diagonal gets a smaller
//! corner cell (at most `2^-6`). `ExtraordinaryMode::Approximate` fits the twist to the limit
//! surface only (no G1 term, one pass).
//!
//! **Packed output** (`BrepOpts::packed`, FRM-11): rectangular grids of cage quads without
//! creases or extraordinary vertices become one B-spline surface each, with simple knots at the
//! cage edges. The surface is the same; only the faces are larger. See `pack` for the choice of
//! the grids.
//!
//! **Tags** (note §7.5): [`face_tag`] of the root face and the patch's sub-index (the n-gon
//! sub-domain; split patches use [`SPLIT_SUB_BASE`]` + 4·sub + child`), [`edge_tag`] for
//! patch sides on cage edges, [`inner_edge_tag`] for sides inside a cage face. A packed patch
//! has the tag of its lowest root face, an edge along several cage edges that of the lowest.

mod brep;
mod build;
mod measure;
mod pack;
mod plan;
#[cfg(test)]
mod tests;

use amg_brep::geom::Tag;
use amg_jobs::JobCtx;
use amg_nurbs::NurbsSurface3;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::cage::{EdgeId, FaceId};
use crate::error::SubdError;
use crate::mesh::SubdMesh;

pub use brep::to_brep;

/// How patches at extraordinary vertices are built.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ExtraordinaryMode {
    /// G1 bicubic patches with a double knot (note §7.3; see the module docs).
    #[default]
    G1,
    /// Plain bicubic approximation: the corner cell fitted to the limit surface, no G1 term.
    Approximate,
}

/// Options of the B-rep conversion.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BrepOpts {
    /// Extraordinary-vertex construction.
    pub extraordinary: ExtraordinaryMode,
    /// Merge rectangular grids of regular quads into one face each (FRM-11).
    pub packed: bool,
    /// Sewing tolerance, mm.
    pub sew_tol: f64,
}

impl Default for BrepOpts {
    /// G1, unpacked, `sew_tol` 1e-6 mm.
    fn default() -> Self {
        BrepOpts {
            extraordinary: ExtraordinaryMode::G1,
            packed: false,
            sew_tol: 1e-6,
        }
    }
}

/// One NURBS patch of the conversion.
#[derive(Clone, Debug)]
pub struct PatchSurface {
    /// Bicubic B-spline on `[0, 1]²`, or on `[0, w] × [0, h]` for a packed patch of `w × h`
    /// cage quads ([`PatchSurface::grid_size`]); `∂u × ∂v` points out of the form.
    pub surface: NurbsSurface3,
    /// Root cage face (of a packed patch: the lowest one).
    pub face: FaceId,
    /// Sub-index in the face tag: the n-gon sub-domain (0 for a quad), or
    /// [`SPLIT_SUB_BASE`]` + 4·sub-domain + child` for a split patch.
    pub sub: u8,
    /// Tags of the four sides: `v = 0`, `u = 1`, `v = 1`, `u = 0` (CCW from `(0, 0)`). A side of
    /// a packed patch has the tag of its lowest cage edge.
    pub edge_tags: [Tag; 4],
    /// Where the patch lies in the patch table's parameter domain.
    pub(crate) map: plan::DomainMap,
    /// The patch has an extraordinary corner (at its `(0, 0)`).
    pub extraordinary: bool,
    /// The grid of a packed patch of two or more cage quads.
    pub(crate) grid: Option<pack::GridMap>,
}

impl PatchSurface {
    /// The patch table parameter `(sub-domain, uv)` at patch parameter `st`, in the root face
    /// that [`PatchSurface::table_at`] gives: [`PatchSurface::face`] unless the patch is packed.
    pub fn table_uv(&self, st: [f64; 2]) -> (u8, [f64; 2]) {
        let (_, sub, uv) = self.table_at(st);
        (sub, uv)
    }

    /// The root face, sub-domain and `uv` at patch parameter `st` (for
    /// [`crate::eval::PatchTable::eval`]).
    pub fn table_at(&self, st: [f64; 2]) -> (FaceId, u8, [f64; 2]) {
        let (m, st) = match &self.grid {
            None => (&self.map, st),
            Some(g) => g.locate(st),
        };
        (m.face, m.root_sub, m.uv(st))
    }

    /// Cage quads along `u` and `v`: `[1, 1]` unless the patch is packed.
    pub fn grid_size(&self) -> [usize; 2] {
        self.grid.as_ref().map_or([1, 1], |g| g.size)
    }

    /// The root faces the patch covers, column by column (`v` fastest).
    pub fn root_faces(&self) -> Vec<FaceId> {
        match &self.grid {
            None => vec![self.face],
            Some(g) => g.cells.iter().map(|m| m.face).collect(),
        }
    }

    /// The patch's extraordinary corner cell is `[0, h]²` (`None` for an exact patch).
    pub fn corner_cell(&self) -> Option<f64> {
        self.extraordinary.then_some(self.map.h)
    }
}

/// Accuracy of a conversion, measured on the patches (note §7.4).
#[derive(Clone, Debug, PartialEq)]
pub struct ConversionReport {
    /// Number of patches (B-rep faces before sewing).
    pub patches: usize,
    /// Patches that cover two or more cage quads ([`BrepOpts::packed`]).
    pub packed_patches: usize,
    /// Distinct extraordinary points (cage vertices, n-gon centres) the patches meet.
    pub extraordinary_vertices: usize,
    /// Largest deviation from the limit surface, mm (both kinds below).
    pub max_deviation: f64,
    /// Largest G1 normal angle across an edge at an extraordinary vertex, rad.
    pub max_g1_angle_ev: f64,
    /// Largest G1 normal angle across any other smooth edge, rad.
    pub max_g1_angle_regular: f64,
    /// Largest deviation on patches without an extraordinary corner, mm (parameter-wise
    /// distance to `PatchTable::eval` on 16×16 samples, an upper bound).
    pub max_deviation_regular: f64,
    /// Largest deviation on patches with an extraordinary corner, mm (16×16 samples; inside
    /// the corner cell the distance to the limit surface over the patch's root face, by
    /// Gauss–Newton on `PatchTable::eval`: an upper bound of the true distance).
    pub max_deviation_ev: f64,
    /// Largest position gap between neighbouring patches at the G1 samples, mm.
    pub max_gap: f64,
    /// Patches with an extraordinary corner.
    pub ev_patches: usize,
    /// Bounding-box diagonal of the cage, mm (the deviation budget is relative to it).
    pub bbox_diagonal: f64,
    /// Smooth edge samples measured (9 per patch side, both sides of each edge).
    pub g1_samples: usize,
}

/// G1 budget at extraordinary vertices: 0.5° (S09 FRM-06 Done-when 2).
pub const G1_BUDGET_EV: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// G1 budget on other smooth edges, rad.
pub const G1_BUDGET_REGULAR: f64 = 1e-6;
/// Deviation budget of extraordinary-vertex patches, relative to the bbox diagonal.
pub const DEVIATION_BUDGET_EV: f64 = 1e-3;
/// Deviation budget of the other patches, mm.
pub const DEVIATION_BUDGET_REGULAR: f64 = 1e-9;

/// First sub-index of split patches (see [`PatchSurface::sub`]).
pub const SPLIT_SUB_BASE: u8 = 128;

/// Bit set on every edge tag (face tags never set it: `FaceId < 2^55`).
const EDGE_BIT: u64 = 1 << 63;
/// Bit set on edge tags of sides inside a cage face.
const INNER_BIT: u64 = 1 << 62;

/// Face tag of patch `sub` of root face `face`: `(face << 8) | sub` (note §7.5).
pub fn face_tag(face: FaceId, sub: u8) -> Tag {
    Tag((u64::from(face.0) << 8) | u64::from(sub))
}

/// Edge tag of a patch side on cage edge `edge`: `(1 << 63) | (edge << 8) | half` (note §7.5).
/// `half` is 0 for the whole edge, 1 and 2 for the halves from `edge_vertices(edge)[0]` and
/// `[1]`, `3 + i` for the quarter `i` (from `[0]`).
pub fn edge_tag(edge: EdgeId, half: u8) -> Tag {
    Tag(EDGE_BIT | (u64::from(edge.0) << 8) | u64::from(half))
}

/// Edge tag of a patch side inside cage face `face`: `(1 << 63) | (1 << 62) | (face << 16) |
/// (line << 8) | segment`. `line` `j < 128` is the n-gon edge from the midpoint of edge `j` to
/// the centre; `128 + 2·sub + d` is the split line `u = ½` (`d = 0`) or `v = ½` (`d = 1`) of
/// sub-domain `sub`. `segment` numbers the piece as [`edge_tag`]'s `half`.
pub fn inner_edge_tag(face: FaceId, line: u8, segment: u8) -> Tag {
    Tag(EDGE_BIT
        | INNER_BIT
        | (u64::from(face.0) << 16)
        | (u64::from(line) << 8)
        | u64::from(segment))
}

/// Pure-Rust step: one NURBS patch per (split) quad, or per grid of quads with
/// [`BrepOpts::packed`], with its tags, and the accuracy report.
/// Runs on the calling thread pool (rayon); progress goes to `ctx` and cancellation is checked
/// between batches of patches.
///
/// # Errors
/// [`SubdError::Cancelled`]; [`SubdError::Degenerate`] for an empty form or a surface the
/// construction cannot represent (non-finite points).
pub fn to_patches(
    m: &SubdMesh,
    o: &BrepOpts,
    ctx: &JobCtx,
) -> Result<(Vec<PatchSurface>, ConversionReport), SubdError> {
    let cage = m.cage();
    if m.is_empty() || cage.face_count() == 0 {
        return Err(SubdError::Degenerate("the form has no faces".into()));
    }
    ctx.progress_msg(0.0, "Evaluating the form");
    let table = m.patches();
    let diag = cage.bbox().size().length();
    let mut plan = plan::Plan::new(cage, table);
    ctx.checkpoint()?;
    let n = plan.domains.len();
    let mut built: Vec<Option<build::Built>> = vec![None; n];
    // Measured deviation of each extraordinary-vertex patch (reused by the report).
    let mut devs: Vec<Option<f64>> = vec![None; n];
    let mut pending: Vec<usize> = (0..plan.groups.len()).collect();
    let rounds = match o.extraordinary {
        ExtraordinaryMode::G1 => plan::MAX_EV_LEVEL,
        ExtraordinaryMode::Approximate => 1,
    };
    for round in 0..rounds {
        let todo: Vec<usize> = (0..n).filter(|&i| built[i].is_none()).collect();
        let total = todo.len().max(1);
        for (ci, chunk) in todo.chunks(BATCH).enumerate() {
            ctx.checkpoint()?;
            let span = if round == 0 { 0.6 } else { 0.05 };
            #[allow(
                clippy::cast_precision_loss,
                clippy::cast_possible_truncation,
                reason = "progress fraction"
            )]
            ctx.progress_msg(
                (0.6 - span + span * (ci * BATCH) as f64 / total as f64) as f32,
                "Converting the form to NURBS patches",
            );
            let out: Vec<Result<build::Built, SubdError>> = chunk
                .par_iter()
                .map(|&i| build::build(table, &plan.domains[i], o.extraordinary))
                .collect();
            for (&i, b) in chunk.iter().zip(out) {
                built[i] = Some(b?);
            }
        }
        if o.extraordinary == ExtraordinaryMode::Approximate || pending.is_empty() {
            break;
        }
        ctx.checkpoint()?;
        ctx.progress_msg(0.6, "Checking G1 at extraordinary vertices");
        // Vertices whose faces miss the G1 or deviation margin get a smaller corner cell.
        let done: Vec<measure::Placed<'_>> =
            built.iter().flatten().map(measure::Placed::own).collect();
        let checked = measure::check_groups(cage, table, &plan, &done, diag, &pending);
        pending.clear();
        for (gi, fails, measured) in checked {
            for (di, dev) in measured {
                devs[di] = Some(dev);
            }
            if fails && plan.refine_group(gi) {
                for &d in &plan.groups[gi].domains {
                    built[d] = None;
                    devs[d] = None;
                }
                pending.push(gi);
            }
        }
        if pending.is_empty() {
            break;
        }
    }
    ctx.checkpoint()?;
    let done: Vec<build::Built> = built.into_iter().flatten().collect();
    let grids = if o.packed {
        ctx.progress_msg(0.8, "Merging regular faces");
        pack::grids(cage, &plan)
    } else {
        Vec::new()
    };
    let mut merged: Vec<(pack::GridMap, build::Built)> = Vec::new();
    let multi: Vec<&pack::Grid> = grids.iter().filter(|g| g.cells.len() > 1).collect();
    for chunk in multi.chunks(BATCH) {
        ctx.checkpoint()?;
        let out: Vec<Result<_, SubdError>> = chunk
            .par_iter()
            .map(|g| {
                let map = pack::GridMap::new(cage, &plan, g);
                let b = build::build_grid(table, &plan, g, &map)?;
                Ok((map, b))
            })
            .collect();
        for m in out {
            merged.push(m?);
        }
    }
    ctx.checkpoint()?;
    ctx.progress_msg(0.9, "Measuring the conversion");
    let mut placed: Vec<measure::Placed<'_>> = done.iter().map(measure::Placed::own).collect();
    for (p, (g, (map, b))) in multi.iter().zip(&merged).enumerate() {
        for (c, (cell, m)) in g.cells.iter().zip(&map.cells).enumerate() {
            let at = [(c / g.size[1]) as f64, (c % g.size[1]) as f64];
            placed[cell.domain] = measure::Placed {
                surface: &b.surface,
                grid: Some((p, m.clone(), at)),
            };
        }
    }
    let mut report = measure::report(cage, table, &plan, &placed, diag, &devs);
    if o.packed {
        report.patches = grids.len();
        report.packed_patches = merged.len();
    }
    let own = |d: &plan::Domain, b: build::Built| PatchSurface {
        surface: b.surface,
        face: d.map.face,
        sub: d.tag_sub,
        edge_tags: plan::side_tags(cage, &d.map),
        map: d.map.clone(),
        extraordinary: d.ev.is_some(),
        grid: None,
    };
    let patches = if o.packed {
        let mut done: Vec<Option<build::Built>> = done.into_iter().map(Some).collect();
        let mut merged = merged.into_iter();
        let mut patches = Vec::with_capacity(grids.len());
        for g in &grids {
            let first = g.first();
            let d = &plan.domains[first];
            let p = if g.cells.len() > 1 {
                merged.next().map(|(map, b)| PatchSurface {
                    edge_tags: map.side_tags(),
                    grid: Some(map),
                    ..own(d, b)
                })
            } else {
                done[first].take().map(|b| own(d, b))
            };
            patches.extend(p);
        }
        patches
    } else {
        plan.domains
            .iter()
            .zip(done)
            .map(|(d, b)| own(d, b))
            .collect()
    };
    ctx.progress(1.0);
    Ok((patches, report))
}

/// Patches per parallel batch between cancellation checks.
const BATCH: usize = 256;
