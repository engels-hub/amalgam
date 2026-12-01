//! Dual contouring over sampled bricks with one vertex per marching-cubes patch (design
//! note §6).
//!
//! The domain is the samples `0 ..= n` of an [`SdfBricks`] (per axis); samples beyond it are
//! forced outside, which caps a surface cut by the bounds. Cells run `-1 ..= n` per axis
//! (cell `c` spans samples `c .. c + 1`), so the cells straddling the domain boundary carry
//! the caps.
//!
//! Steps (each a parallel map over a sorted array, so the output does not depend on the
//! thread count):
//! 1. **Cells.** Every cell with mixed corner signs: the cells of the stored bricks, read
//!    straight from the brick data, plus the cells straddling the domain boundary.
//! 2. **Edges.** Every crossed edge, owned by the cell at its lower end. The crossing starts
//!    at the linear interpolation of the samples and takes [`SECANT_STEPS`] regula-falsi
//!    steps on the f64 tape; its normal is the tape gradient. An edge to a forced sample
//!    crosses at its in-domain end with the outward axis as normal.
//! 3. **Vertices.** One per patch (table [`super::table`]): the QEF minimiser of the patch's
//!    crossings, biased to their mass point and clamped into the cell (the mass point when
//!    sharp features are off).
//! 4. **Quads.** One per crossed edge over the patch vertices of its four cells, oriented
//!    outward and split along the shorter diagonal.

use amg_compute::f16;
use amg_compute::grid::{BrickCoord, Slot};
use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;

use super::qef;
use super::table::{self, NONE, case};
use crate::eval::SdfBricks;
use crate::{ImplicitResult, SdfGraph};

/// Regula-falsi steps per edge crossing on the f64 tape.
pub const SECANT_STEPS: usize = 2;
/// Cells per brick edge.
const BRICK: i32 = 8;
/// Samples per brick axis.
const SPA: usize = 9;

/// The raw dual-contouring mesh and the mass point of every vertex (for the
/// self-intersection relaxation).
#[derive(Debug)]
pub(crate) struct DcMesh {
    pub mesh: IndexedMesh,
    pub mass: Vec<Point3>,
    /// Quads dropped because a cell around a crossed edge was not found (0 unless the
    /// sampling broke its pruning contract; the closed check then fails and the caller
    /// falls back).
    pub missing: usize,
    /// Pinch repair: faces flipped, pinches left.
    pub pinches: (usize, usize),
}

#[derive(Clone, Copy, Debug)]
struct Cell {
    key: u64,
    c: [i32; 3],
    mask: u8,
    /// Flipped faces (bits `2f + v`, see [`table`]).
    flips: u8,
}

impl Cell {
    fn case(&self) -> &'static table::Case {
        case(self.mask, self.flips)
    }
}

#[derive(Clone, Copy, Debug)]
struct Edge {
    key: u64,
    /// Lower sample.
    s: [i32; 3],
    /// Axis.
    k: usize,
    /// The lower sample is inside.
    lower_inside: bool,
}

/// Bracket of a crossing: inside point and value, outside point and value.
#[derive(Clone, Copy, Debug)]
struct Bracket {
    pi: Point3,
    fi: f64,
    po: Point3,
    fo: f64,
    /// Crossing fixed at a forced boundary: point and normal.
    fixed: Option<(Point3, Vec3)>,
}

impl Bracket {
    fn interp(&self) -> Point3 {
        if let Some((p, _)) = self.fixed {
            return p;
        }
        let den = self.fi - self.fo;
        let t = if den.is_finite() && den != 0.0 {
            (self.fi / den).clamp(0.0, 1.0)
        } else {
            0.5
        };
        self.pi + (self.po - self.pi) * t
    }

    fn update(&mut self, p: Point3, f: f64) {
        if self.fixed.is_some() || !f.is_finite() {
            return;
        }
        if f < 0.0 {
            (self.pi, self.fi) = (p, f);
        } else {
            (self.po, self.fo) = (p, f);
        }
    }
}

struct Domain<'a> {
    bricks: &'a SdfBricks,
    /// Last in-domain sample per axis.
    n: [i32; 3],
    origin: Point3,
    h: f64,
    /// Key stride.
    stride: u64,
    /// Inside flags of the samples on the six domain faces: `[axis][side]`, indexed over the
    /// other two axes `(a, b) = ((k + 1) % 3, (k + 2) % 3)` as `i_a + (n_a + 1) · i_b`.
    faces: [[Vec<bool>; 2]; 3],
}

impl Domain<'_> {
    fn key(&self, c: [i32; 3]) -> u64 {
        let u = c.map(|v| (v + 1) as u64);
        u[0] + self.stride * (u[1] + self.stride * u[2])
    }

    fn in_domain(&self, s: [i32; 3]) -> bool {
        (0..3).all(|k| s[k] >= 0 && s[k] <= self.n[k])
    }

    fn point(&self, s: [i32; 3]) -> Point3 {
        Point3::new(
            self.origin.x + f64::from(s[0]) * self.h,
            self.origin.y + f64::from(s[1]) * self.h,
            self.origin.z + f64::from(s[2]) * self.h,
        )
    }

    /// Sign of an in-domain sample on the domain boundary, from the face tables.
    fn face_inside(&self, s: [i32; 3]) -> bool {
        for k in 0..3 {
            let side = if s[k] == 0 {
                0
            } else if s[k] == self.n[k] {
                1
            } else {
                continue;
            };
            let (a, b) = ((k + 1) % 3, (k + 2) % 3);
            let i = s[a] as usize + (self.n[a] as usize + 1) * s[b] as usize;
            return self.faces[k][side][i];
        }
        // Not on the boundary: only reached for interior samples, which use the bricks.
        self.bricks.is_inside(s)
    }

    /// Value (mm) of an in-domain sample: the stored f16, or the clamp of its fill.
    fn value(&self, s: [i32; 3]) -> f64 {
        match self.bricks.sample(s) {
            Some(v) => f64::from(v),
            None => {
                let c = self.bricks.clamp() * self.h;
                if self.bricks.is_inside(s) { -c } else { c }
            }
        }
    }
}

/// Inside flag of sample `s` straight from the grid: one brick lookup, the canonical brick
/// (moved back inside the grid on its upper faces) first, then the bricks whose aprons hold
/// it.
fn grid_inside(bricks: &SdfBricks, s: [i32; 3]) -> bool {
    let dims = bricks.dims();
    let canon = BrickCoord([0, 1, 2].map(|a| (s[a] / BRICK).min(dims[a] / BRICK - 1)));
    match bricks.grid().lookup(canon) {
        Slot::Brick(_, data) => {
            let l = [0, 1, 2].map(|a| (s[a] - canon.0[a] * BRICK) as usize);
            data[l[0] + SPA * (l[1] + SPA * l[2])].to_f32() < 0.0
        }
        Slot::Fill(_) => bricks.is_inside(s),
    }
}

/// Runs the extraction. `n` is the last in-domain sample per axis (each `≥ 1` and at most
/// `bricks.dims()`).
pub(crate) fn extract(
    g: &SdfGraph,
    bricks: &SdfBricks,
    n: [i32; 3],
    sharp: bool,
    ctx: &JobCtx,
) -> ImplicitResult<DcMesh> {
    let h = bricks.cell_size();
    let origin = bricks.origin();
    let stride = u64::from(n.into_iter().max().unwrap_or(0).unsigned_abs()) + 3;

    // Face tables.
    let faces: [[Vec<bool>; 2]; 3] = std::array::from_fn(|k| {
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        std::array::from_fn(|side| {
            let w = n[a] as usize + 1;
            let len = w * (n[b] as usize + 1);
            (0..len)
                .into_par_iter()
                .with_min_len(1024)
                .map(|i| {
                    let mut s = [0i32; 3];
                    s[k] = if side == 0 { 0 } else { n[k] };
                    s[a] = (i % w) as i32;
                    s[b] = (i / w) as i32;
                    grid_inside(bricks, s)
                })
                .collect()
        })
    });
    let dom = Domain {
        bricks,
        n,
        origin,
        h,
        stride,
        faces,
    };
    ctx.checkpoint()?;

    // ── 1. cells ──
    let stored: Vec<(BrickCoord, &[f16])> = bricks.grid().bricks().collect();
    let mut cells: Vec<Cell> = stored
        .par_iter()
        .flat_map_iter(|&(b, data)| {
            let base = b.min_cell();
            let mut out = Vec::new();
            for z in 0..BRICK as usize {
                for y in 0..BRICK as usize {
                    for x in 0..BRICK as usize {
                        let c = [base[0] + x as i32, base[1] + y as i32, base[2] + z as i32];
                        if (0..3).any(|k| c[k] < 0 || c[k] >= n[k]) {
                            continue;
                        }
                        let mut mask = 0u8;
                        for corner in 0..8usize {
                            let l = [x + (corner & 1), y + ((corner >> 1) & 1), z + (corner >> 2)];
                            if data[l[0] + SPA * (l[1] + SPA * l[2])].to_f32() < 0.0 {
                                mask |= 1 << corner;
                            }
                        }
                        if mask != 0 && mask != 0xff {
                            out.push(Cell {
                                key: dom.key(c),
                                c,
                                mask,
                                flips: 0,
                            });
                        }
                    }
                }
            }
            out
        })
        .collect();
    // Cells straddling the domain boundary (some coordinate is -1 or n).
    let shell: Vec<Cell> = (-1..=n[2])
        .into_par_iter()
        .flat_map_iter(|z| {
            let dom = &dom;
            let mut out = Vec::new();
            for y in -1..=n[1] {
                let full = z == -1 || z == n[2] || y == -1 || y == n[1];
                let xs: Vec<i32> = if full {
                    (-1..=n[0]).collect()
                } else {
                    vec![-1, n[0]]
                };
                for x in xs {
                    let c = [x, y, z];
                    let mut mask = 0u8;
                    for corner in 0..8u8 {
                        let s = corner_sample(c, corner);
                        if dom.in_domain(s) && dom.face_inside(s) {
                            mask |= 1 << corner;
                        }
                    }
                    if mask != 0 {
                        out.push(Cell {
                            key: dom.key(c),
                            c,
                            mask,
                            flips: 0,
                        });
                    }
                }
            }
            out
        })
        .collect();
    cells.extend(shell);
    cells.par_sort_unstable_by_key(|c| c.key);
    ctx.checkpoint()?;
    let pinches = repair_pinches(&dom, &mut cells);
    ctx.checkpoint()?;
    ctx.progress(0.2);

    // ── 2. edges ──
    let edges: Vec<Edge> = cells
        .par_iter()
        .flat_map_iter(|cell| {
            let lower = cell.mask & 1 == 1;
            (0..3).filter_map(move |k| {
                let upper = (cell.mask >> (1 << k)) & 1 == 1;
                (lower != upper).then_some(Edge {
                    key: cell.key * 3 + k as u64,
                    s: cell.c,
                    k,
                    lower_inside: lower,
                })
            })
        })
        .collect();
    let mut brackets: Vec<Bracket> = edges
        .par_iter()
        .with_min_len(256)
        .map(|e| {
            let mut s1 = e.s;
            s1[e.k] += 1;
            let (p0, p1) = (dom.point(e.s), dom.point(s1));
            let mut axis = Vec3::ZERO;
            axis[e.k] = 1.0;
            match (dom.in_domain(e.s), dom.in_domain(s1)) {
                (true, true) => {
                    let (v0, v1) = (dom.value(e.s), dom.value(s1));
                    if e.lower_inside {
                        Bracket {
                            pi: p0,
                            fi: v0.min(-0.0),
                            po: p1,
                            fo: v1.max(0.0),
                            fixed: None,
                        }
                    } else {
                        Bracket {
                            pi: p1,
                            fi: v1.min(-0.0),
                            po: p0,
                            fo: v0.max(0.0),
                            fixed: None,
                        }
                    }
                }
                // Upper sample forced outside: cap at the lower one, normal +axis.
                (true, false) => fixed(p0, axis),
                // Lower sample forced outside: cap at the upper one, normal −axis.
                _ => fixed(p1, -axis),
            }
        })
        .collect();
    ctx.checkpoint()?;
    let mut pts: Vec<Point3> = Vec::with_capacity(brackets.len());
    let mut vals: Vec<f64> = Vec::new();
    for _ in 0..SECANT_STEPS {
        pts.clear();
        pts.par_extend(brackets.par_iter().map(Bracket::interp));
        vals.clear();
        vals.resize(pts.len(), 0.0);
        g.eval_batch(&pts, &mut vals);
        brackets
            .par_iter_mut()
            .zip(pts.par_iter().zip(vals.par_iter()))
            .for_each(|(b, (&p, &f))| b.update(p, f));
        ctx.checkpoint()?;
    }
    let crossings: Vec<(Point3, Vec3)> = brackets
        .par_iter()
        .zip(edges.par_iter())
        .with_min_len(256)
        .map(|(b, e)| {
            if let Some(f) = b.fixed {
                return f;
            }
            let p = b.interp();
            let (_, grad) = g.eval_grad(p);
            let len = grad.length();
            let n = if len.is_finite() && len > 1e-12 {
                grad / len
            } else {
                // No usable gradient: the edge direction, inside to outside.
                let mut a = Vec3::ZERO;
                a[e.k] = if e.lower_inside { 1.0 } else { -1.0 };
                a
            };
            (p, n)
        })
        .collect();
    drop(brackets);
    ctx.checkpoint()?;
    ctx.progress(0.5);

    // ── 3. vertices ──
    let lookup_edge = |s: [i32; 3], k: usize| -> Option<usize> {
        let key = dom.key(s) * 3 + k as u64;
        edges.binary_search_by_key(&key, |e| e.key).ok()
    };
    let lo = origin;
    let hi = dom.point(n);
    let per_cell: Vec<Vec<(Point3, Point3)>> = cells
        .par_iter()
        .with_min_len(64)
        .map(|cell| {
            let case = cell.case();
            let cmin = dom.point(cell.c);
            let cmax = cmin + Vec3::splat(h);
            let mut out = Vec::with_capacity(usize::from(case.patches));
            let mut ps: Vec<Point3> = Vec::with_capacity(12);
            let mut ns: Vec<Vec3> = Vec::with_capacity(12);
            for patch in 0..case.patches {
                ps.clear();
                ns.clear();
                for (e, &p) in case.edge_patch.iter().enumerate() {
                    if p != patch {
                        continue;
                    }
                    let (start, k) = table::edge_start(e);
                    let s = corner_sample(cell.c, start);
                    if let Some(i) = lookup_edge(s, k) {
                        ps.push(crossings[i].0);
                        ns.push(crossings[i].1);
                    }
                }
                let (v, mass) = if ps.is_empty() {
                    let c = cmin + Vec3::splat(0.5 * h);
                    (c, c)
                } else if sharp {
                    qef::solve(&ps, &ns)
                } else {
                    let (_, m) = qef::solve(&ps, &[]);
                    (m, m)
                };
                let v = v.clamp(cmin, cmax).clamp(lo, hi);
                let mass = mass.clamp(cmin, cmax).clamp(lo, hi);
                out.push((v, mass));
            }
            out
        })
        .collect();
    ctx.checkpoint()?;
    let mut base: Vec<u32> = Vec::with_capacity(cells.len());
    let mut total: usize = 0;
    for v in &per_cell {
        base.push(
            u32::try_from(total).map_err(|_| amg_mesh::MeshError::TooLarge { count: total })?,
        );
        total += v.len();
    }
    let mut positions: Vec<Point3> = Vec::with_capacity(total);
    let mut mass: Vec<Point3> = Vec::with_capacity(total);
    for v in per_cell {
        for (p, m) in v {
            positions.push(p);
            mass.push(m);
        }
    }
    ctx.progress(0.7);

    // ── 4. quads ──
    let quads: Vec<Option<[[u32; 3]; 2]>> = edges
        .par_iter()
        .with_min_len(256)
        .map(|e| {
            let (a, b) = ((e.k + 1) % 3, (e.k + 2) % 3);
            let mut v = [0u32; 4];
            for (slot, (da, db)) in [(0, 0), (1, 0), (1, 1), (0, 1)].into_iter().enumerate() {
                let mut c = e.s;
                c[a] -= da;
                c[b] -= db;
                let key = dom.key(c);
                let i = cells.binary_search_by_key(&key, |c| c.key).ok()?;
                let start = ((da as u8) << a) | ((db as u8) << b);
                let patch = cells[i].case().edge_patch[table::edge_id(start, e.k)];
                if patch == NONE {
                    return None;
                }
                v[slot] = base[i] + u32::from(patch);
            }
            if !e.lower_inside {
                v.reverse();
            }
            let d02 = positions[v[0] as usize].distance_squared(positions[v[2] as usize]);
            let d13 = positions[v[1] as usize].distance_squared(positions[v[3] as usize]);
            Some(if d02 <= d13 {
                [[v[0], v[1], v[2]], [v[0], v[2], v[3]]]
            } else {
                [[v[1], v[2], v[3]], [v[1], v[3], v[0]]]
            })
        })
        .collect();
    let missing = quads.iter().filter(|q| q.is_none()).count();
    let tris: Vec<[u32; 3]> = quads.into_iter().flatten().flatten().collect();
    ctx.checkpoint()?;
    ctx.progress(0.8);
    let mesh = IndexedMesh::new(positions, tris)?;
    Ok(DcMesh {
        mesh,
        mass,
        missing,
        pinches,
    })
}

/// Rounds of the pinch repair.
const PINCH_ROUNDS: usize = 16;

/// Pinch repair (see [`table`]): flips every ambiguous face whose segments both of its cells
/// join, and repeats while flipping creates new ones (a flip changes the cells' other
/// faces too). Returns `(faces flipped, pinches left)`.
fn repair_pinches(dom: &Domain<'_>, cells: &mut [Cell]) -> (usize, usize) {
    let mut flipped = 0;
    for _ in 0..PINCH_ROUNDS {
        // Faces (lower cell index, upper cell index, axis) joined from both sides.
        let view: &[Cell] = cells;
        let bad: Vec<(usize, usize, usize)> = view
            .par_iter()
            .enumerate()
            .with_min_len(1024)
            .flat_map_iter(|(i, cell)| {
                let joined = cell.case().joined;
                (0..3).filter_map(move |f| {
                    if (joined >> (2 * f + 1)) & 1 == 0 {
                        return None;
                    }
                    let mut c = cell.c;
                    c[f] += 1;
                    let key = dom.key(c);
                    let j = view.binary_search_by_key(&key, |c| c.key).ok()?;
                    ((view[j].case().joined >> (2 * f)) & 1 == 1).then_some((i, j, f))
                })
            })
            .collect();
        if bad.is_empty() {
            return (flipped, 0);
        }
        flipped += bad.len();
        for &(i, j, f) in &bad {
            cells[i].flips ^= 1 << (2 * f + 1);
            cells[j].flips ^= 1 << (2 * f);
        }
    }
    let left = cells
        .iter()
        .enumerate()
        .filter(|(_, cell)| {
            let joined = cell.case().joined;
            (0..3).any(|f| {
                if (joined >> (2 * f + 1)) & 1 == 0 {
                    return false;
                }
                let mut c = cell.c;
                c[f] += 1;
                let key = dom.key(c);
                cells
                    .binary_search_by_key(&key, |c| c.key)
                    .is_ok_and(|j| (cells[j].case().joined >> (2 * f)) & 1 == 1)
            })
        })
        .count();
    (flipped, left)
}

fn fixed(p: Point3, n: Vec3) -> Bracket {
    Bracket {
        pi: p,
        fi: -0.0,
        po: p,
        fo: 0.0,
        fixed: Some((p, n)),
    }
}

/// Sample at `corner` of cell `c`.
fn corner_sample(c: [i32; 3], corner: u8) -> [i32; 3] {
    [
        c[0] + i32::from(corner & 1),
        c[1] + i32::from((corner >> 1) & 1),
        c[2] + i32::from((corner >> 2) & 1),
    ]
}

/// Bounding box of the domain samples (`origin ..= origin + n · h`).
pub(crate) fn domain_box(origin: Point3, h: f64, n: [i32; 3]) -> Aabb3 {
    Aabb3::new(
        origin,
        origin + Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])) * h,
    )
}
