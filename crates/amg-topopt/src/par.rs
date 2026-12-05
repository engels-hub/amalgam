//! Deterministic parallel reductions (note §6.8): fixed-size chunks summed in order inside a
//! chunk, chunk results combined in chunk order on one thread. The result does not depend on
//! the rayon pool size.

use rayon::prelude::*;

/// Elements per chunk.
pub(crate) const CHUNK: usize = 1 << 13;

/// `Σ_{i < n} f(i)`, deterministic.
pub(crate) fn sum(n: usize, f: impl Fn(usize) -> f64 + Sync) -> f64 {
    let parts: Vec<f64> = (0..n.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let mut s = 0.0;
            for i in c * CHUNK..((c + 1) * CHUNK).min(n) {
                s += f(i);
            }
            s
        })
        .collect();
    parts.iter().sum()
}

/// `Σ_{i < n} f(i)` for `K` sums at once, deterministic.
pub(crate) fn sum_k<const K: usize>(n: usize, f: impl Fn(usize) -> [f64; K] + Sync) -> [f64; K] {
    let parts: Vec<[f64; K]> = (0..n.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let mut s = [0.0; K];
            for i in c * CHUNK..((c + 1) * CHUNK).min(n) {
                let v = f(i);
                for k in 0..K {
                    s[k] += v[k];
                }
            }
            s
        })
        .collect();
    let mut out = [0.0; K];
    for p in &parts {
        for k in 0..K {
            out[k] += p[k];
        }
    }
    out
}

/// `Σ_{i < n} f(i, acc)` into a `width`-vector (`f` adds its terms to `acc`), deterministic.
pub(crate) fn sum_vec(n: usize, width: usize, f: impl Fn(usize, &mut [f64]) + Sync) -> Vec<f64> {
    let parts: Vec<Vec<f64>> = (0..n.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let mut s = vec![0.0; width];
            for i in c * CHUNK..((c + 1) * CHUNK).min(n) {
                f(i, &mut s);
            }
            s
        })
        .collect();
    let mut out = vec![0.0; width];
    for p in &parts {
        for (o, v) in out.iter_mut().zip(p) {
            *o += v;
        }
    }
    out
}

/// Deterministic chunked fold: `f` folds the indices of one chunk (in order) into a fresh
/// `init()`, `combine` merges the chunk results in chunk order.
pub(crate) fn fold<T: Send>(
    n: usize,
    init: impl Fn() -> T + Sync,
    f: impl Fn(usize, &mut T) + Sync,
    combine: impl Fn(&mut T, T),
) -> T {
    let parts: Vec<T> = (0..n.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let mut s = init();
            for i in c * CHUNK..((c + 1) * CHUNK).min(n) {
                f(i, &mut s);
            }
            s
        })
        .collect();
    let mut out = init();
    for p in parts {
        combine(&mut out, p);
    }
    out
}

/// `max_{i < n} f(i)` (`-inf` for `n = 0`; NaN is ignored like `f64::max`).
pub(crate) fn max(n: usize, f: impl Fn(usize) -> f64 + Sync) -> f64 {
    fold(
        n,
        || f64::NEG_INFINITY,
        |i, m| *m = m.max(f(i)),
        |m, p| *m = m.max(p),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[allow(clippy::float_cmp, reason = "bit identity across pools is the point")]
    fn sums_are_pool_independent() {
        let f = |i: usize| ((i as f64) * 0.618_033_988_7).sin() * 1e3;
        let n = 100_003;
        let one = rayon::ThreadPoolBuilder::new()
            .num_threads(1)
            .build()
            .unwrap()
            .install(|| {
                (
                    sum(n, f),
                    sum_k(n, |i| [f(i), 1.0]),
                    sum_vec(n, 2, |i, a| a[1] += f(i)),
                )
            });
        let many = rayon::ThreadPoolBuilder::new()
            .num_threads(7)
            .build()
            .unwrap()
            .install(|| {
                (
                    sum(n, f),
                    sum_k(n, |i| [f(i), 1.0]),
                    sum_vec(n, 2, |i, a| a[1] += f(i)),
                )
            });
        assert_eq!(one.0.to_bits(), many.0.to_bits());
        assert_eq!(one.1, many.1);
        assert_eq!(one.2, many.2);
        assert_eq!(one.1[1], n as f64);
        assert_eq!(one.0, one.2[1]);
        assert_eq!(max(5, |i| i as f64), 4.0);
    }
}
