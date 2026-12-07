//! The CPU setup: near-null space, tentative and smoothed prolongators, Galerkin coarse
//! matrices.

use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::aggregate::{Aggregates, Graph, NONE, aggregate, strength};
use super::bsr::{Accum, Bsr, ColIndex, add_a_b};
use super::{AmgOpts, NearNullSpace};
use crate::iter::{cpu_dot as dot, tridiagonal_max, uniform01};
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// A column whose part orthogonal to the previous ones is below this fraction of its norm is
/// linearly dependent on the aggregate (e.g. rotations on two nodes) and is dropped.
const RANK_TOL: f64 = 1e-8;
/// Lanczos steps of the `λmax(D⁻¹A)` estimate behind the prolongator damping.
const LANCZOS_STEPS: u32 = 10;

/// One coarsening step: the prolongator from the next level and that level's matrix.
#[derive(Debug)]
pub(super) struct Step {
    pub(super) p: Bsr,
    pub(super) index: ColIndex,
    pub(super) a: SymCsr,
}

/// The near-null space as a row-major `n × k` matrix.
pub(super) fn near_null(
    a: &SymCsr,
    bs: usize,
    space: NearNullSpace<'_>,
) -> ComputeResult<(Vec<f64>, usize)> {
    let n = a.n();
    match space {
        NearNullSpace::Constant => {
            let mut b = vec![0.0; n * bs];
            for i in 0..n {
                b[i * bs + i % bs] = 1.0;
            }
            Ok((b, bs))
        }
        NearNullSpace::RigidBody(coords) => {
            if bs != 3 || coords.len() * 3 != n {
                return Err(ComputeError::Shape(format!(
                    "AMG: rigid-body modes need 3 DOFs per node and one position per node; got \
                     {bs} DOFs per node, {} positions, {n} rows",
                    coords.len()
                )));
            }
            if coords.iter().flatten().any(|c| !c.is_finite()) {
                return Err(ComputeError::Shape(
                    "AMG: a node position is not finite".to_owned(),
                ));
            }
            // Positions about the centroid in units of the largest extent: well-scaled modes.
            let count = coords.len().max(1) as f64;
            let mut mid = [0.0; 3];
            for c in coords {
                for k in 0..3 {
                    mid[k] += c[k] / count;
                }
            }
            let extent = coords
                .iter()
                .flat_map(|c| (0..3).map(move |k| (c[k] - mid[k]).abs()))
                .fold(0.0f64, f64::max);
            let s = if extent > 0.0 { 1.0 / extent } else { 1.0 };
            let mut b = Vec::with_capacity(n * 6);
            for c in coords {
                let [x, y, z] = [0, 1, 2].map(|k| (c[k] - mid[k]) * s);
                b.extend_from_slice(&[1.0, 0.0, 0.0, 0.0, z, -y]);
                b.extend_from_slice(&[0.0, 1.0, 0.0, -z, 0.0, x]);
                b.extend_from_slice(&[0.0, 0.0, 1.0, y, -x, 0.0]);
            }
            Ok((b, 6))
        }
        NearNullSpace::Vectors { values, count } => {
            if count == 0 || values.len() != n * count {
                return Err(ComputeError::Shape(format!(
                    "AMG: near-null space of {} values for {count} vectors of {n} rows",
                    values.len()
                )));
            }
            if values.iter().any(|v| !v.is_finite()) {
                return Err(ComputeError::Shape(
                    "AMG: a near-null-space value is not finite".to_owned(),
                ));
            }
            Ok((values.to_vec(), count))
        }
    }
}

/// Clears the near-null space at decoupled rows (fixed DOFs: no non-zero off the diagonal), so
/// the coarse correction leaves them alone.
pub(super) fn mask_decoupled(a: &Bsr, b: &mut [f64], k: usize) {
    let bs = a.br;
    b.par_chunks_mut(bs * k).enumerate().for_each(|(p, rows)| {
        let (cols, vals) = a.row(p);
        for (r, row) in rows.chunks_exact_mut(k).enumerate() {
            let coupled = cols.iter().zip(vals.chunks_exact(bs * bs)).any(|(&q, v)| {
                (0..bs).any(|c| (q as usize != p || c != r) && v[r * bs + c] != 0.0)
            });
            if !coupled {
                row.fill(0.0);
            }
        }
    });
}

/// `λmax(D⁻¹A)` by Lanczos on `D^{-1/2} A D^{-1/2}`, as the GPU `Chebyshev` estimates it.
pub(super) fn lambda_max(
    diag: &[f64],
    steps: u32,
    apply: &dyn Fn(&[f64], &mut [f64]),
    ctx: &JobCtx,
) -> ComputeResult<f64> {
    let n = diag.len();
    let dis: Vec<f64> = diag
        .iter()
        .map(|&d| if d > 0.0 { 1.0 / d.sqrt() } else { 0.0 })
        .collect();
    let mut state = 0x5eed_cafe_f00d_u64;
    let mut v: Vec<f64> = (0..n).map(|_| 0.5 + uniform01(&mut state)).collect();
    let norm = dot(&v, &v).sqrt();
    v.iter_mut().for_each(|x| *x /= norm);
    let mut prev = vec![0.0; n];
    let (mut t, mut w) = (vec![0.0; n], vec![0.0; n]);
    let (mut alpha, mut beta) = (Vec::new(), Vec::<f64>::new());
    for _ in 0..steps {
        ctx.checkpoint()?;
        for ((t, d), v) in t.iter_mut().zip(&dis).zip(&v) {
            *t = d * v;
        }
        apply(&t, &mut w);
        for (w, d) in w.iter_mut().zip(&dis) {
            *w *= d;
        }
        let al = dot(&w, &v);
        alpha.push(al);
        let bp = beta.last().copied().unwrap_or(0.0);
        for ((w, v), p) in w.iter_mut().zip(&v).zip(&prev) {
            *w -= al * v + bp * p;
        }
        let b = dot(&w, &w).sqrt();
        if b.is_nan() || b <= 1e-10 * al.abs() {
            break;
        }
        beta.push(b);
        for (p, w) in prev.iter_mut().zip(&w) {
            *p = w / b;
        }
        std::mem::swap(&mut prev, &mut v);
    }
    beta.truncate(alpha.len().saturating_sub(1));
    let l = tridiagonal_max(&alpha, &beta);
    if l > 0.0 && l.is_finite() {
        Ok(l)
    } else {
        Err(ComputeError::InvalidMatrix(format!(
            "AMG: λmax(D⁻¹A) estimate {l} is not positive"
        )))
    }
}

/// The tentative prolongator: the near-null space `b` restricted to each aggregate and
/// orthonormalised (twice-iterated Gram–Schmidt). Returns `P₀` and the coarse near-null space
/// `R` with `P₀·R = b` (both zero in dropped columns).
fn tentative(bs: usize, k: usize, agg: &Aggregates, b: &[f64]) -> (Bsr, Vec<f64>) {
    let mut ptr = vec![0usize; agg.count + 1];
    for &a in agg.of.iter().filter(|&&a| a != NONE) {
        ptr[a as usize + 1] += 1;
    }
    for j in 0..agg.count {
        ptr[j + 1] += ptr[j];
    }
    let mut next = ptr.clone();
    let mut members = vec![0u32; ptr[agg.count]];
    // Position of each node among the members of its aggregate.
    let mut place = vec![0u32; agg.of.len()];
    for (i, &a) in agg.of.iter().enumerate() {
        if a != NONE {
            let at = &mut next[a as usize];
            members[*at] = i as u32;
            place[i] = (*at - ptr[a as usize]) as u32;
            *at += 1;
        }
    }
    let local: Vec<(Vec<f64>, Vec<f64>)> = (0..agg.count)
        .into_par_iter()
        .with_min_len(64)
        .map(|j| {
            // Column-major copy of the aggregate's rows.
            let nodes = &members[ptr[j]..ptr[j + 1]];
            let m = nodes.len() * bs;
            let mut q = vec![0.0; m * k];
            for (l, &i) in nodes.iter().enumerate() {
                for r in 0..bs {
                    for c in 0..k {
                        q[c * m + l * bs + r] = b[(i as usize * bs + r) * k + c];
                    }
                }
            }
            let mut rr = vec![0.0; k * k];
            for c in 0..k {
                let (done, rest) = q.split_at_mut(c * m);
                let col = &mut rest[..m];
                let norm0 = col.iter().map(|v| v * v).sum::<f64>().sqrt();
                for _ in 0..2 {
                    for (d, prev) in done.chunks_exact(m).enumerate() {
                        let s: f64 = prev.iter().zip(&*col).map(|(x, y)| x * y).sum();
                        rr[d * k + c] += s;
                        for (y, x) in col.iter_mut().zip(prev) {
                            *y -= s * x;
                        }
                    }
                }
                let norm = col.iter().map(|v| v * v).sum::<f64>().sqrt();
                if norm > RANK_TOL * norm0 {
                    rr[c * k + c] = norm;
                    col.iter_mut().for_each(|v| *v /= norm);
                } else {
                    col.fill(0.0);
                }
            }
            (q, rr)
        })
        .collect();
    let p = Bsr::from_rows(
        [agg.of.len(), agg.count],
        [bs, k],
        || (),
        |(), i, cols, vals| {
            let a = agg.of[i];
            if a == NONE {
                return;
            }
            let q = &local[a as usize].0;
            let m = q.len() / k;
            cols.push(a);
            for r in 0..bs {
                vals.extend((0..k).map(|c| q[c * m + place[i] as usize * bs + r]));
            }
        },
    );
    let coarse = local.iter().flat_map(|(_, r)| r.iter().copied()).collect();
    (p, coarse)
}

/// `P = (I − damping · D⁻¹ A_F) P₀`, with `A_F` the matrix without its weak off-diagonal
/// blocks, which are added to the diagonal block (`A_F` and `A` agree on constants).
fn smooth(a: &Bsr, g: &Graph, diag: &[f64], damping: f64, p0: &Bsr) -> Bsr {
    let (bs, k) = (a.br, p0.bc);
    Bsr::from_rows(
        [p0.nrows, p0.ncols],
        [bs, k],
        || Accum::new(p0.ncols, bs * k),
        |acc, i, cols, vals| {
            // A node outside every aggregate is decoupled and keeps its empty row.
            let (own, t) = p0.row(i);
            let Some(&own) = own.first() else {
                return;
            };
            // Strong couplings, then the node's own row: both lists ascend.
            let mut strong = g.of(i).iter().peekable();
            let (ac, av) = a.row(i);
            for (&q, v) in ac.iter().zip(av.chunks_exact(bs * bs)) {
                if strong.next_if_eq(&&q).is_some() {
                    let (j, tq) = p0.row(q as usize);
                    if let Some(&j) = j.first() {
                        add_a_b(acc.block(j), v, tq, bs, k);
                    }
                } else {
                    add_a_b(acc.block(own), v, t, bs, k);
                }
            }
            let first = cols.len();
            let at = vals.len();
            acc.flush(cols, vals);
            for (&j, v) in cols[first..]
                .iter()
                .zip(vals[at..].chunks_exact_mut(bs * k))
            {
                for (r, row) in v.chunks_exact_mut(k).enumerate() {
                    let s = damping / diag[i * bs + r];
                    for (c, x) in row.iter_mut().enumerate() {
                        *x = if j == own { t[r * k + c] } else { 0.0 } - s * *x;
                    }
                }
            }
        },
    )
}

/// One coarsening of `a` with near-null space `b` (`k` columns). `None` when the graph has no
/// strong couplings left or the coarse level would not be smaller.
pub(super) fn coarsen(
    a: &Bsr,
    b: &[f64],
    k: usize,
    level: usize,
    opts: &AmgOpts,
    ctx: &JobCtx,
) -> ComputeResult<Option<(Step, Bsr, Vec<f64>)>> {
    // Vaněk et al.: the threshold halves per level, as the smoothed stencils grow.
    let theta = opts.strength * 0.5f64.powi(level as i32);
    let g = strength(a, theta);
    let agg = aggregate(&g);
    if agg.count == 0 || agg.count * k * 10 > a.nrows * a.br * 8 {
        return Ok(None);
    }
    ctx.checkpoint()?;
    let (p0, bc) = tentative(a.br, k, &agg, b);
    let p = if opts.prolongator_damping > 0.0 {
        let diag = a.diagonal();
        let l = lambda_max(&diag, LANCZOS_STEPS, &|x, y| a.spmv(x, y), ctx)?;
        ctx.checkpoint()?;
        let d = opts.prolongator_damping / l;
        smooth(a, &g, &diag, d, &p0)
    } else {
        p0
    };
    ctx.checkpoint()?;
    let index = p.col_index()?;
    let ap = a.mul(&p);
    ctx.checkpoint()?;
    let mut ac = Bsr::galerkin(&p, &index, &ap)?;
    drop(ap);
    // Dropped columns give zero rows: decouple them with a unit of the matrix's own scale.
    let d = ac.diagonal();
    let scale = d.iter().fold(0.0f64, |m, &v| m.max(v));
    for j in 0..agg.count * k {
        if bc[j * k + j % k] == 0.0 {
            ac.set_diagonal(j, scale);
        }
    }
    let sym = ac.to_sym()?;
    Ok(Some((Step { p, index, a: sym }, ac, bc)))
}
