//! [`BeamGraph::from_periodic`]: a periodic strut lattice instantiated inside a region
//! (design note §7.3).

use std::collections::HashMap;

use amg_core::{Aabb3, Point3};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;
use rayon::prelude::*;

use super::{Beam, BeamGraph, LatticeKind, LatticeNode};
use crate::graph::{Scalar, validate_lattice_node};
use crate::{ImplicitError, ImplicitResult};

/// Crossings are located to this length along the beam (mm).
pub const CLIP_TOLERANCE: f64 = 1e-4;
/// Beams shorter than this after clipping are dropped (mm).
pub const MIN_BEAM_LENGTH: f64 = 1e-3;
/// Most beams [`BeamGraph::from_periodic`] instantiates before clipping.
pub const MAX_BEAMS: usize = 50_000_000;

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

impl BeamGraph {
    /// Instantiates a periodic strut lattice inside `region` (`d ≤ 0`): every cell overlapping
    /// `bounds` is placed, shared nodes and beams are merged, beams with both ends inside are
    /// kept, beams with one end inside are cut at the crossing (bisection on the region to
    /// [`CLIP_TOLERANCE`], keeping the inside end, so every kept end has `d ≤ 0`), the rest are
    /// dropped, as are beams shorter than [`MIN_BEAM_LENGTH`]. Radii are half the (constant)
    /// strut diameter; the result is deterministic.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a lattice that is not a strut lattice, a
    /// field-driven thickness (IMP-16), invalid lattice values, empty or infinite bounds, or
    /// more than [`MAX_BEAMS`] beams; [`ImplicitError::Cancelled`].
    pub fn from_periodic(
        lattice: &LatticeNode,
        region: &dyn ScalarField,
        bounds: Aabb3,
        ctx: &JobCtx,
    ) -> ImplicitResult<BeamGraph> {
        let lattice = validate_lattice_node(lattice.clone(), None)?;
        let LatticeKind::Strut(unit) = &lattice.kind else {
            return Err(invalid("kind", "from_periodic needs a strut lattice"));
        };
        let radius = match lattice.thickness {
            Scalar::Const(t) => 0.5 * t,
            Scalar::Field { .. } => {
                return Err(invalid(
                    "thickness",
                    "from_periodic needs a constant strut diameter",
                ));
            }
        };
        if bounds.is_empty() || !(bounds.min.is_finite() && bounds.max.is_finite()) {
            return Err(invalid("bounds", "must be finite and not empty"));
        }
        let frame = lattice.frame;
        let inv = frame.inverse();
        let cell = lattice.cell;
        // The bounds in the lattice frame, then the cells whose closure touches them.
        let corners = (0..8).map(|i| {
            Point3::new(
                if i & 1 == 0 {
                    bounds.min.x
                } else {
                    bounds.max.x
                },
                if i & 2 == 0 {
                    bounds.min.y
                } else {
                    bounds.max.y
                },
                if i & 4 == 0 {
                    bounds.min.z
                } else {
                    bounds.max.z
                },
            )
        });
        let lb = Aabb3::from_points(corners.map(|p| inv.transform_point3(p)));
        let lo = (lb.min / cell).floor();
        let hi = (lb.max / cell).floor();
        let n_cells = (hi - lo + Point3::ONE).to_array();
        let total = n_cells.iter().product::<f64>() * unit.beams.len() as f64;
        if total.is_nan() || total > MAX_BEAMS as f64 {
            return Err(invalid(
                "bounds",
                format!("more than {MAX_BEAMS} beams ({total:.0}) before clipping"),
            ));
        }
        let lo = lo.to_array().map(|v| v as i64);
        let hi = hi.to_array().map(|v| v as i64);

        // ── instantiate (sequential: deterministic node and beam order) ──
        // Node key: lattice coordinates in units of 1/2^20 cell, rounded.
        const Q: f64 = (1u64 << 20) as f64;
        let mut node_ids: HashMap<[i64; 3], u32> = HashMap::new();
        let mut positions: Vec<Point3> = Vec::new();
        let mut beam_set: HashMap<(u32, u32), ()> = HashMap::new();
        let mut beams: Vec<(u32, u32)> = Vec::new();
        let unit_keys: Vec<[f64; 3]> = unit.nodes.iter().map(|n| n.to_array()).collect();
        let mut done = 0usize;
        for cz in lo[2]..=hi[2] {
            ctx.checkpoint()?;
            for cy in lo[1]..=hi[1] {
                for cx in lo[0]..=hi[0] {
                    let c = [cx, cy, cz];
                    let mut id = |u: usize| -> u32 {
                        let l = [0, 1, 2].map(|i| c[i] as f64 + unit_keys[u][i]);
                        let key = l.map(|v| (v * Q).round() as i64);
                        *node_ids.entry(key).or_insert_with(|| {
                            let p = Point3::new(l[0] * cell.x, l[1] * cell.y, l[2] * cell.z);
                            positions.push(frame.transform_point3(p));
                            positions.len() as u32 - 1
                        })
                    };
                    for [a, b] in &unit.beams {
                        let (ia, ib) = (id(*a as usize), id(*b as usize));
                        let e = (ia.min(ib), ia.max(ib));
                        if ia != ib && beam_set.insert(e, ()).is_none() {
                            beams.push(e);
                        }
                    }
                }
            }
            done += 1;
            ctx.progress(0.3 * done as f32 / (hi[2] - lo[2] + 1) as f32);
        }
        drop(beam_set);
        drop(node_ids);
        clip_to_region(&positions, &beams, radius, region, ctx)
    }
}

/// Keeps, cuts or drops the `beams` (node pairs into `positions`) against `region` (`d ≤ 0`
/// inside) and assembles the graph with strut radius `radius`, dropping short beams and unused
/// nodes; progress 0.3 → 1.0 (shared by [`BeamGraph::from_periodic`] and
/// [`BeamGraph::from_conformal`]).
pub(crate) fn clip_to_region(
    positions: &[Point3],
    beams: &[(u32, u32)],
    radius: f64,
    region: &dyn ScalarField,
    ctx: &JobCtx,
) -> ImplicitResult<BeamGraph> {
    // ── classify the nodes ──
    let mut d = vec![0.0; positions.len()];
    region.values(positions, &mut d);
    ctx.checkpoint()?;
    ctx.progress(0.5);
    let inside = |v: f64| v <= 0.0;

    // ── keep, clip (parallel, in beam order) or drop ──
    enum Out {
        Keep(u32, u32),
        Cut(u32, Point3),
        Drop,
    }
    let outs: Vec<Out> = beams
        .par_iter()
        .map(|&(a, b)| {
            let (ia, ib) = (inside(d[a as usize]), inside(d[b as usize]));
            match (ia, ib) {
                (true, true) => Out::Keep(a, b),
                (false, false) => Out::Drop,
                _ => {
                    let (pin, pout, keep) = if ia {
                        (positions[a as usize], positions[b as usize], a)
                    } else {
                        (positions[b as usize], positions[a as usize], b)
                    };
                    let (mut t_in, mut t_out) = (0.0f64, 1.0f64);
                    let len = (pout - pin).length();
                    while (t_out - t_in) * len > CLIP_TOLERANCE {
                        let t = 0.5 * (t_in + t_out);
                        if inside(region.value(pin + (pout - pin) * t)) {
                            t_in = t;
                        } else {
                            t_out = t;
                        }
                    }
                    Out::Cut(keep, pin + (pout - pin) * t_in)
                }
            }
        })
        .collect();
    ctx.checkpoint()?;
    ctx.progress(0.9);

    // ── assemble, dropping short beams and unused nodes ──
    let mut remap = vec![u32::MAX; positions.len()];
    let mut nodes: Vec<Point3> = Vec::new();
    let mut map = |i: u32, nodes: &mut Vec<Point3>| -> u32 {
        let r = &mut remap[i as usize];
        if *r == u32::MAX {
            nodes.push(positions[i as usize]);
            *r = nodes.len() as u32 - 1;
        }
        *r
    };
    let mut out = Vec::with_capacity(outs.len());
    for o in outs {
        let (a, pb) = match o {
            Out::Drop => continue,
            Out::Keep(a, b) => {
                if (positions[a as usize] - positions[b as usize]).length() < MIN_BEAM_LENGTH {
                    continue;
                }
                let a = map(a, &mut nodes);
                let b = map(b, &mut nodes);
                out.push(Beam {
                    a,
                    b,
                    r_a: radius,
                    r_b: radius,
                });
                continue;
            }
            Out::Cut(a, p) => (a, p),
        };
        if (positions[a as usize] - pb).length() < MIN_BEAM_LENGTH {
            continue;
        }
        let a = map(a, &mut nodes);
        nodes.push(pb);
        out.push(Beam {
            a,
            b: nodes.len() as u32 - 1,
            r_a: radius,
            r_b: radius,
        });
    }
    ctx.progress(1.0);
    Ok(BeamGraph {
        nodes,
        beams: out,
        ball_radius: None,
    })
}
