//! Deterministic tall-skinny kernels of the eigen solver (column-major `n × k` blocks).
//!
//! Every reduction runs over fixed 4096-row chunks whose partial results are summed in chunk
//! order, so results are bit-identical for any rayon thread count.

use rayon::prelude::*;

/// Rows per chunk of every reduction.
const CHUNK: usize = 4096;

/// Below this many rows the kernels run on the calling thread (same arithmetic).
const PAR_MIN: usize = 2 * CHUNK;

fn dot_seq(a: &[f64], b: &[f64]) -> f64 {
    let mut s = [0.0f64; 4];
    let mut ca = a.chunks_exact(4);
    let mut cb = b.chunks_exact(4);
    for (x, y) in (&mut ca).zip(&mut cb) {
        s[0] += x[0] * y[0];
        s[1] += x[1] * y[1];
        s[2] += x[2] * y[2];
        s[3] += x[3] * y[3];
    }
    let mut tail = 0.0;
    for (x, y) in ca.remainder().iter().zip(cb.remainder()) {
        tail += x * y;
    }
    (s[0] + s[1]) + (s[2] + s[3]) + tail
}

/// `aᵀb` for two vectors.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    debug_assert_eq!(a.len(), b.len());
    gram(a.len(), a, 1, b, 1)[0]
}

/// `‖a‖₂`.
pub(crate) fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// `c = aᵀx` with `a` `n × ka` and `x` `n × kx`; `c` is `ka × kx`, column-major.
pub(crate) fn gram(n: usize, a: &[f64], ka: usize, x: &[f64], kx: usize) -> Vec<f64> {
    debug_assert!(a.len() >= n * ka && x.len() >= n * kx);
    if ka == 0 || kx == 0 || n == 0 {
        return vec![0.0; ka * kx];
    }
    let part = |ch: usize| {
        let (r0, r1) = (ch * CHUNK, ((ch + 1) * CHUNK).min(n));
        let mut out = vec![0.0; ka * kx];
        for q in 0..kx {
            let xq = &x[q * n + r0..q * n + r1];
            for i in 0..ka {
                out[i + ka * q] = dot_seq(&a[i * n + r0..i * n + r1], xq);
            }
        }
        out
    };
    let chunks = n.div_ceil(CHUNK);
    let parts: Vec<Vec<f64>> = if n >= PAR_MIN {
        (0..chunks).into_par_iter().map(part).collect()
    } else {
        (0..chunks).map(part).collect()
    };
    let mut c = vec![0.0; ka * kx];
    for p in parts {
        for (ci, pi) in c.iter_mut().zip(p) {
            *ci += pi;
        }
    }
    c
}

/// Splits the `k` columns of the `n × k` block `x` into per-chunk lists of row slices.
fn chunk_rows(x: &mut [f64], n: usize, k: usize) -> Vec<Vec<&mut [f64]>> {
    let chunks = n.div_ceil(CHUNK);
    let mut out: Vec<Vec<&mut [f64]>> = (0..chunks).map(|_| Vec::with_capacity(k)).collect();
    for col in x[..n * k].chunks_mut(n) {
        for (ch, rows) in col.chunks_mut(CHUNK).enumerate() {
            out[ch].push(rows);
        }
    }
    out
}

/// `x −= a·c` with `x` `n × kx`, `a` `n × ka` and `c` `ka × kx` (column-major).
pub(crate) fn sub_mul(n: usize, x: &mut [f64], kx: usize, a: &[f64], ka: usize, c: &[f64]) {
    if ka == 0 || kx == 0 || n == 0 {
        return;
    }
    let work = |(ch, mut cols): (usize, Vec<&mut [f64]>)| {
        let r0 = ch * CHUNK;
        for (q, xs) in cols.iter_mut().enumerate() {
            for i in 0..ka {
                let ci = c[i + ka * q];
                if ci != 0.0 {
                    let ai = &a[i * n + r0..i * n + r0 + xs.len()];
                    for (xv, av) in xs.iter_mut().zip(ai) {
                        *xv -= ci * av;
                    }
                }
            }
        }
    };
    let rows = chunk_rows(x, n, kx);
    if n >= PAR_MIN {
        rows.into_par_iter().enumerate().for_each(work);
    } else {
        rows.into_iter().enumerate().for_each(work);
    }
}

/// `a·y` with `a` `n × ka` and `y` `ka × k` (column-major): a new `n × k` block.
pub(crate) fn mul(n: usize, a: &[f64], ka: usize, y: &[f64], k: usize) -> Vec<f64> {
    let mut out = vec![0.0; n * k];
    if ka == 0 || k == 0 || n == 0 {
        return out;
    }
    let work = |(ch, mut cols): (usize, Vec<&mut [f64]>)| {
        let r0 = ch * CHUNK;
        for (q, os) in cols.iter_mut().enumerate() {
            for i in 0..ka {
                let yi = y[i + ka * q];
                if yi != 0.0 {
                    let ai = &a[i * n + r0..i * n + r0 + os.len()];
                    for (ov, av) in os.iter_mut().zip(ai) {
                        *ov += yi * av;
                    }
                }
            }
        }
    };
    let rows = chunk_rows(&mut out, n, k);
    if n >= PAR_MIN {
        rows.into_par_iter().enumerate().for_each(work);
    } else {
        rows.into_iter().enumerate().for_each(work);
    }
    out
}

/// `x *= s` (in place).
pub(crate) fn scale(x: &mut [f64], s: f64) {
    if x.len() >= PAR_MIN {
        x.par_chunks_mut(CHUNK)
            .for_each(|c| c.iter_mut().for_each(|v| *v *= s));
    } else {
        x.iter_mut().for_each(|v| *v *= s);
    }
}

/// SplitMix64: deterministic start and fill vectors, uniform in `[-1, 1)`.
#[derive(Clone, Debug)]
pub(crate) struct Rng(u64);

impl Rng {
    pub(crate) fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub(crate) fn fill(&mut self, x: &mut [f64]) {
        for v in x {
            // 53 random bits: exactly representable.
            let u = (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
            *v = 2.0 * u - 1.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(n: usize, k: usize, seed: u64) -> Vec<f64> {
        let mut v = vec![0.0; n * k];
        Rng::new(seed).fill(&mut v);
        v
    }

    #[test]
    fn kernels_match_naive_loops() {
        for n in [1, 7, 4096, 4097, 9000] {
            let (ka, kx) = (3, 2);
            let a = block(n, ka, 1);
            let x = block(n, kx, 2);
            let c = gram(n, &a, ka, &x, kx);
            for q in 0..kx {
                for i in 0..ka {
                    let naive: f64 = (0..n).map(|r| a[i * n + r] * x[q * n + r]).sum();
                    assert!((c[i + ka * q] - naive).abs() <= 1e-12 * n as f64);
                }
            }
            let y = [0.5, -1.0, 2.0, 1.5, 0.0, -0.25];
            let m = mul(n, &a, ka, &y, kx);
            let mut s = x.clone();
            sub_mul(n, &mut s, kx, &a, ka, &y);
            for q in 0..kx {
                for r in 0..n {
                    let naive: f64 = (0..ka).map(|i| a[i * n + r] * y[i + ka * q]).sum();
                    assert!((m[q * n + r] - naive).abs() <= 1e-13);
                    assert!((s[q * n + r] - (x[q * n + r] - naive)).abs() <= 1e-13);
                }
            }
        }
    }

    #[test]
    fn reductions_do_not_depend_on_the_thread_count() {
        let n = 50_000;
        let a = block(n, 4, 3);
        let x = block(n, 2, 4);
        let run = |threads| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .unwrap();
            pool.install(|| {
                let c = gram(n, &a, 4, &x, 2);
                let m = mul(n, &a, 4, &c, 2);
                (
                    c.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                    m.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                )
            })
        };
        let one = run(1);
        assert_eq!(one, run(4));
        assert_eq!(one, run(16));
    }

    #[test]
    fn rng_is_deterministic_and_in_range() {
        let a = block(1000, 1, 9);
        assert_eq!(a, block(1000, 1, 9));
        assert!(a.iter().all(|v| (-1.0..1.0).contains(v)));
        assert_ne!(a, block(1000, 1, 10));
    }
}
