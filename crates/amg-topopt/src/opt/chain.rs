//! Design variables → physical densities (note §6.1) and the adjoint back.
//!
//! `x` (one per symmetry orbit of `Design` cells, [`DesignGrid::variable_map`]) → element field
//! → density filter → `x̃`, copied from each orbit's representative to its mirrors (so mirrored
//! densities are bit-identical whatever the filter's summation order) → Heaviside projection
//! (optional) → `x̄`; fixed cells take [`Cell::fixed_density`]. Additive studies then run the
//! AM filter (GEN-06, [`crate::am`]): the projected field becomes `x̂` and the printed field is
//! `x̄`. The AM filter's sums are mirror-symmetric in the build plane, so mirrored densities stay
//! bit-identical (symmetry planes across the build axis are refused by `validate`).

use rayon::prelude::*;

use super::filter::{DensityFilter, ETA, heaviside, heaviside_derivative};
use crate::am::AmFilter;
use crate::grid::{Cell, DesignGrid};
use crate::par;

/// The forward map and its adjoint for one grid.
#[derive(Debug)]
pub(crate) struct Chain {
    pub(crate) n_vars: usize,
    /// Element → variable (`u32::MAX` for fixed cells).
    pub(crate) map: Vec<u32>,
    /// Element → orbit representative (itself without symmetry).
    rep: Vec<u32>,
    symmetric: bool,
    pub(crate) cells: Vec<Cell>,
    pub(crate) filter: DensityFilter,
    /// The AM filter of additive studies (GEN-06).
    pub(crate) am: Option<AmFilter>,
}

/// Scratch and results of one forward pass.
#[derive(Clone, Debug)]
pub(crate) struct State {
    /// Element field of the variables.
    pub(crate) xe: Vec<f64>,
    /// Filtered densities (design cells).
    pub(crate) xt: Vec<f64>,
    /// Physical densities (all cells): printed densities with the AM filter.
    pub(crate) xb: Vec<f64>,
    /// Projected densities before the AM filter (empty without it).
    pub(crate) xh: Vec<f64>,
    /// Printed densities of the AM filter before the clamp to 1 (empty without it).
    pub(crate) xp: Vec<f64>,
}

impl State {
    pub(crate) fn new(n: usize) -> State {
        State {
            xe: vec![0.0; n],
            xt: vec![0.0; n],
            xb: vec![0.0; n],
            xh: Vec::new(),
            xp: Vec::new(),
        }
    }
}

impl Chain {
    pub(crate) fn new(g: &DesignGrid, filter: DensityFilter) -> Chain {
        let (map, n_vars) = g.variable_map();
        let rep = (0..g.cells.len())
            .map(|e| g.representative(e) as u32)
            .collect();
        Chain {
            n_vars,
            map,
            rep,
            symmetric: !g.symmetry.is_empty(),
            cells: g.cells.clone(),
            filter,
            am: None,
        }
    }

    /// Adds the AM filter (GEN-06) after the projection.
    pub(crate) fn with_am(mut self, am: AmFilter) -> Chain {
        self.am = Some(am);
        self
    }

    /// `x → x̄` with projection sharpness `beta` (`None`: no projection).
    pub(crate) fn forward(&self, x: &[f64], beta: Option<f64>, st: &mut State) {
        debug_assert_eq!(x.len(), self.n_vars);
        st.xe
            .par_iter_mut()
            .with_min_len(par::CHUNK)
            .zip(&self.map)
            .for_each(|(v, m)| *v = if *m == u32::MAX { 0.0 } else { x[*m as usize] });
        self.filter.apply(&st.xe, &mut st.xt);
        if self.symmetric {
            for e in 0..st.xt.len() {
                let r = self.rep[e] as usize;
                if r != e {
                    st.xt[e] = st.xt[r];
                }
            }
        }
        let projected = if self.am.is_some() {
            st.xh.resize(st.xb.len(), 0.0);
            &mut st.xh
        } else {
            &mut st.xb
        };
        projected
            .par_iter_mut()
            .with_min_len(par::CHUNK)
            .zip(&st.xt)
            .zip(&self.cells)
            .for_each(|((b, t), c)| {
                *b = match c.fixed_density() {
                    Some(f) => f64::from(f),
                    None => match beta {
                        Some(beta) => heaviside(*t, beta, ETA),
                        None => *t,
                    },
                }
            });
        if let Some(am) = &self.am {
            // The smooth minimum can exceed its inputs by up to √ε/2 = 0.005 and the smooth
            // maximum overshoots near 1, so a printed density can reach ≈ 1.004: clamp to 1
            // (zero derivative there; `VoxelFe` takes densities in [0, 1]).
            st.xp.resize(st.xb.len(), 0.0);
            am.apply(&st.xh, &mut st.xp);
            st.xb
                .par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(&st.xp)
                .for_each(|(b, p)| *b = p.min(1.0));
        }
    }

    /// Maps `∂f/∂x̄` (per element; fixed cells ignored) to `∂f/∂x` (per variable), using the
    /// `x̃` of the last [`Chain::forward`].
    pub(crate) fn backward(&self, d_xb: &[f64], st: &State, beta: Option<f64>, out: &mut [f64]) {
        debug_assert_eq!(out.len(), self.n_vars);
        let through_am;
        let d_xb = match &self.am {
            Some(am) => {
                let clamped: Vec<f64> = d_xb
                    .par_iter()
                    .with_min_len(par::CHUNK)
                    .zip(&st.xp)
                    .map(|(d, p)| if *p > 1.0 { 0.0 } else { *d })
                    .collect();
                let mut d = vec![0.0; d_xb.len()];
                am.apply_adjoint(&st.xh, &st.xp, &clamped, &mut d);
                through_am = d;
                &through_am[..]
            }
            None => d_xb,
        };
        let mut g: Vec<f64> = d_xb
            .par_iter()
            .with_min_len(par::CHUNK)
            .zip(&st.xt)
            .zip(&self.cells)
            .map(|((d, t), c)| {
                if *c != Cell::Design {
                    0.0
                } else {
                    match beta {
                        Some(beta) => d * heaviside_derivative(*t, beta, ETA),
                        None => *d,
                    }
                }
            })
            .collect();
        if self.symmetric {
            // x̃_e = x̃_rep(e): fold each orbit onto its representative (fixed element order).
            for e in 0..g.len() {
                let r = self.rep[e] as usize;
                if r != e {
                    g[r] += g[e];
                    g[e] = 0.0;
                }
            }
        }
        let mut d = vec![0.0; g.len()];
        self.filter.apply_adjoint(&g, &mut d);
        out.iter_mut().for_each(|v| *v = 0.0);
        for (e, m) in self.map.iter().enumerate() {
            if *m != u32::MAX {
                out[*m as usize] += d[e];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{GridFrame, NO_OWNER, SymmetryPlane};
    use crate::{Axis, AxisDir};

    /// 8×6×4 cells with two symmetry planes, preserve and void cells.
    fn grid() -> DesignGrid {
        let frame = GridFrame {
            origin: amg_core::Point3::ZERO,
            h: [1.0, 0.9, 1.2],
            dims: [8, 6, 4],
        };
        let n = frame.elem_count();
        let cells: Vec<Cell> = (0..n)
            .map(|e| {
                let [i, j, _] = frame.elem_ijk(e);
                if j == 5 && (i == 0 || i == 7) {
                    Cell::Preserve
                } else if j == 0 && (3..5).contains(&i) {
                    Cell::Void
                } else {
                    Cell::Design
                }
            })
            .collect();
        let initial = cells
            .iter()
            .map(|c| c.fixed_density().unwrap_or(0.5))
            .collect();
        DesignGrid {
            frame,
            cells,
            owner: vec![NO_OWNER; n],
            initial,
            symmetry: vec![
                SymmetryPlane {
                    axis: Axis::X,
                    node_plane: 4,
                },
                SymmetryPlane {
                    axis: Axis::Z,
                    node_plane: 2,
                },
            ],
            warnings: Vec::new(),
        }
    }

    /// Done-when 7 (chain part): variables → symmetric filter → projection, adjoint against
    /// central differences, for the cone and the PDE filter, with and without projection.
    #[test]
    fn chain_sensitivities_match_finite_differences() {
        let g = grid();
        let n = g.cells.len();
        for radius in [1.6, 5.5] {
            let filter = DensityFilter::new(&g.frame, &g.cells, radius).unwrap();
            let chain = Chain::new(&g, filter);
            assert_eq!(chain.n_vars, g.count(Cell::Design) / 4);
            let x: Vec<f64> = (0..chain.n_vars)
                .map(|v| 0.1 + 0.8 * ((v as f64 * 0.754_877_666).fract()))
                .collect();
            let a: Vec<f64> = (0..n)
                .map(|e| ((e as f64 * 0.618_034).fract() - 0.4) * 2.0)
                .collect();
            for beta in [None, Some(4.0), Some(16.0)] {
                // J = Σ a x̄² over all elements.
                let j = |x: &[f64]| {
                    let mut st = State::new(n);
                    chain.forward(x, beta, &mut st);
                    st.xb.iter().zip(&a).map(|(b, a)| a * b * b).sum::<f64>()
                };
                let mut st = State::new(n);
                chain.forward(&x, beta, &mut st);
                let d: Vec<f64> = st.xb.iter().zip(&a).map(|(b, a)| 2.0 * a * b).collect();
                let mut grad = vec![0.0; chain.n_vars];
                chain.backward(&d, &st, beta, &mut grad);
                for v in (0..chain.n_vars).step_by(7) {
                    let h = 1e-5;
                    let mut xp = x.clone();
                    xp[v] += h;
                    let mut xm = x.clone();
                    xm[v] -= h;
                    let fd = (j(&xp) - j(&xm)) / (2.0 * h);
                    let rel = (fd - grad[v]).abs() / grad[v].abs().max(1e-3);
                    assert!(
                        rel < 1e-5,
                        "r {radius} β {beta:?} var {v}: {fd} vs {} ({rel:e})",
                        grad[v]
                    );
                }
                // Mirrored densities are bit-identical.
                let f = &g.frame;
                for e in 0..n {
                    let [i, jj, k] = f.elem_ijk(e);
                    let m = f.elem_index([7 - i, jj, 3 - k]);
                    assert_eq!(st.xb[e].to_bits(), st.xb[m].to_bits());
                }
            }
        }
    }

    /// GEN-06 Done-when 1 (chain part): with the AM filter after the projection (build ±Y,
    /// in the plane of both symmetry planes) the chain's adjoint matches central differences
    /// and mirrored printed densities stay bit-identical.
    #[test]
    fn chain_with_am_filter_matches_finite_differences() {
        let g = grid();
        let n = g.cells.len();
        for build in [AxisDir::ALL[2], AxisDir::ALL[3]] {
            let filter = DensityFilter::new(&g.frame, &g.cells, 1.6).unwrap();
            let am = AmFilter::new(&g.frame, &g.cells, build).unwrap();
            let chain = Chain::new(&g, filter).with_am(am);
            let x: Vec<f64> = (0..chain.n_vars)
                .map(|v| 0.1 + 0.8 * ((v as f64 * 0.754_877_666).fract()))
                .collect();
            let a: Vec<f64> = (0..n)
                .map(|e| ((e as f64 * 0.618_034).fract() - 0.4) * 2.0)
                .collect();
            for beta in [None, Some(8.0)] {
                let j = |x: &[f64]| {
                    let mut st = State::new(n);
                    chain.forward(x, beta, &mut st);
                    st.xb.iter().zip(&a).map(|(b, a)| a * b * b).sum::<f64>()
                };
                let mut st = State::new(n);
                chain.forward(&x, beta, &mut st);
                let d: Vec<f64> = st.xb.iter().zip(&a).map(|(b, a)| 2.0 * a * b).collect();
                let mut grad = vec![0.0; chain.n_vars];
                chain.backward(&d, &st, beta, &mut grad);
                let gmax = grad.iter().fold(0.0f64, |m, v| m.max(v.abs()));
                for v in 0..chain.n_vars {
                    let h = 1e-6;
                    let mut xp = x.clone();
                    xp[v] += h;
                    let mut xm = x.clone();
                    xm[v] -= h;
                    let fd = (j(&xp) - j(&xm)) / (2.0 * h);
                    let rel = (fd - grad[v]).abs() / gmax;
                    assert!(
                        rel < 1e-5,
                        "{} β {beta:?} var {v}: {fd} vs {} ({rel:e})",
                        build.label(),
                        grad[v]
                    );
                }
                let f = &g.frame;
                for e in 0..n {
                    let [i, jj, k] = f.elem_ijk(e);
                    let m = f.elem_index([7 - i, jj, 3 - k]);
                    assert_eq!(st.xb[e].to_bits(), st.xb[m].to_bits());
                }
            }
        }
    }
}
