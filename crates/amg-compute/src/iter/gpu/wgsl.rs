//! WGSL of the iterative solvers, written once over `real` (f32 or f64, bound by the prelude).
//! Constants are `real(…)` conversions. Every kernel has its parameters in a uniform at
//! binding 0. Workgroups of 256 threads; 1-D launches find their element with
//! `amg_linear_id`, and kernels with workgroup memory find their workgroup as
//! `wid.x + wid.y * nwg.x`.

/// Rows per workgroup = 256 / `LANES`; `LANES` threads (an override, a power of two ≤ 256) sum
/// one row in a fixed order, then a fixed tree combines the lanes. Parameters `[n]`.
pub(super) const SPMV: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> row_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> cols: array<u32>;
@group(0) @binding(3) var<storage, read> vals: array<real>;
@group(0) @binding(4) var<storage, read> x: array<real>;
@group(0) @binding(5) var<storage, read_write> y: array<real>;
override LANES: u32 = 16u;
var<workgroup> sh: array<real, 256>;

@compute @workgroup_size(256)
fn main(@builtin(local_invocation_id) lid: vec3<u32>,
        @builtin(workgroup_id) wid: vec3<u32>,
        @builtin(num_workgroups) nwg: vec3<u32>) {
    let t = lid.x;
    let g = wid.x + wid.y * nwg.x;
    let lane = t % LANES;
    let row = g * (256u / LANES) + t / LANES;
    var acc = real(0);
    if (row < prm.n) {
        let e = row_ptr[row + 1u];
        for (var k = row_ptr[row] + lane; k < e; k += LANES) {
            acc += vals[k] * x[cols[k]];
        }
    }
    sh[t] = acc;
    workgroupBarrier();
    for (var s = LANES / 2u; s > 0u; s = s >> 1u) {
        if (lane < s) {
            sh[t] = sh[t] + sh[t + s];
        }
        workgroupBarrier();
    }
    if (lane == 0u && row < prm.n) {
        y[row] = sh[t];
    }
}
";

/// `out[i] = a_ii` (0 when not stored). With `prm.p0 == 1`, the 3×3 node blocks instead:
/// thread `i` writes row `i % 3` of the block of node `i / 3`, `out[9·node + 3·(i % 3) + c]`.
pub(super) const CSR_DIAGONAL: &str = r"
struct Params { n: u32, blocks: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> row_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> cols: array<u32>;
@group(0) @binding(3) var<storage, read> vals: array<real>;
@group(0) @binding(4) var<storage, read_write> out: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    if (prm.blocks == 0u) {
        var d = real(0);
        for (var k = row_ptr[i]; k < row_ptr[i + 1u]; k++) {
            if (cols[k] == i) {
                d = vals[k];
            }
        }
        out[i] = d;
        return;
    }
    let node = i / 3u;
    let base = 9u * node + 3u * (i % 3u);
    var b = array<real, 3>(real(0), real(0), real(0));
    for (var k = row_ptr[i]; k < row_ptr[i + 1u]; k++) {
        let c = cols[k];
        if (c / 3u == node) {
            b[c % 3u] = vals[k];
        }
    }
    out[base] = b[0];
    out[base + 1u] = b[1];
    out[base + 2u] = b[2];
}
";

/// `out = 1 / d` (mode 0) or `1 / sqrt(d)` (mode 1) where `d > 0` (mode 1) or `d != 0`
/// (mode 0); 0 elsewhere. Parameters `[n, mode]`.
pub(super) const DIAG_INVERSE: &str = r"
struct Params { n: u32, mode: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> d: array<real>;
@group(0) @binding(2) var<storage, read_write> out: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let v = d[i];
    var r = real(0);
    if (prm.mode == 0u) {
        if (v != real(0)) {
            r = real(1) / v;
        }
    } else if (v > real(0)) {
        r = real(1) / sqrt(v);
    }
    out[i] = r;
}
";

/// Inverts the 3×3 block of each node (row-major, `9·node + 3·r + c`); a numerically singular
/// block gets the inverse of its diagonal (0 for a zero entry), as
/// `iter::cpu::invert3_or_diagonal`. The block is scaled by its largest entry first, so f32
/// does not overflow. `EPS` (substituted per precision) is the singularity threshold on the
/// scaled determinant. Parameters `[nodes]`.
pub(super) fn block_invert(eps: &str) -> String {
    format!(
        r"
const EPS = real({eps});
struct Params {{ nodes: u32, p0: u32, p1: u32, p2: u32 }}
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> blocks: array<real>;
@group(0) @binding(2) var<storage, read_write> inv: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let p = amg_linear_id(gid, nwg);
    if (p >= prm.nodes) {{
        return;
    }}
    let o = 9u * p;
    var s = real(0);
    for (var i = 0u; i < 9u; i++) {{
        s = max(s, abs(blocks[o + i]));
    }}
    var r = array<real, 9>(real(0), real(0), real(0), real(0), real(0), real(0), real(0), real(0), real(0));
    if (s > real(0)) {{
        var m: array<real, 9>;
        for (var i = 0u; i < 9u; i++) {{
            m[i] = blocks[o + i] / s;
        }}
        let c0 = m[4] * m[8] - m[5] * m[7];
        let c1 = m[5] * m[6] - m[3] * m[8];
        let c2 = m[3] * m[7] - m[4] * m[6];
        let det = m[0] * c0 + m[1] * c1 + m[2] * c2;
        if (abs(det) > EPS) {{
            let f = real(1) / (det * s);
            r[0] = c0 * f;
            r[1] = (m[2] * m[7] - m[1] * m[8]) * f;
            r[2] = (m[1] * m[5] - m[2] * m[4]) * f;
            r[3] = c1 * f;
            r[4] = (m[0] * m[8] - m[2] * m[6]) * f;
            r[5] = (m[2] * m[3] - m[0] * m[5]) * f;
            r[6] = c2 * f;
            r[7] = (m[1] * m[6] - m[0] * m[7]) * f;
            r[8] = (m[0] * m[4] - m[1] * m[3]) * f;
        }} else {{
            for (var c = 0u; c < 3u; c++) {{
                let d = blocks[o + 4u * c];
                if (d != real(0)) {{
                    r[4u * c] = real(1) / d;
                }}
            }}
        }}
    }}
    for (var i = 0u; i < 9u; i++) {{
        inv[o + i] = r[i];
    }}
}}
"
    )
}

/// `z[3p + c] = Σ_d inv[9p + 3c + d] · r[3p + d]`. Parameters `[n]`.
pub(super) const BLOCK_APPLY: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> inv: array<real>;
@group(0) @binding(2) var<storage, read> r: array<real>;
@group(0) @binding(3) var<storage, read_write> z: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let p = i / 3u;
    let m = 9u * p + 3u * (i % 3u);
    let v = 3u * p;
    z[i] = inv[m] * r[v] + inv[m + 1u] * r[v + 1u] + inv[m + 2u] * r[v + 2u];
}
";

/// `out = a ⊙ b`. Parameters `[n]`.
pub(super) const MUL: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> a: array<real>;
@group(0) @binding(2) var<storage, read> b: array<real>;
@group(0) @binding(3) var<storage, read_write> out: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        out[i] = a[i] * b[i];
    }
}
";

/// `out = c[0]·a + c[1]·b + c[2]·d` with `c` from a storage vector (Lanczos). Parameters `[n]`.
pub(super) const LINCOMB: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> a: array<real>;
@group(0) @binding(2) var<storage, read> b: array<real>;
@group(0) @binding(3) var<storage, read> d: array<real>;
@group(0) @binding(4) var<storage, read> c: array<real>;
@group(0) @binding(5) var<storage, read_write> out: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        out[i] = c[0] * a[i] + c[1] * b[i] + c[2] * d[i];
    }
}
";

/// One Chebyshev step (Saad, Alg. 12.1; Adams et al. 2003) on `x` for `A x = rhs`:
/// `res = rhs − q` (`q = A x`, or 0 when `use_q == 0`), `d = c1_k·d + c2_k·inv ⊙ res` (`c1`
/// ignored at `k == 0`), then `x = d` (`assign`) or `x += d`. `coef[2k]`, `coef[2k + 1]` are
/// `c1_k`, `c2_k`. Parameters `[n, k, use_q, assign]`.
pub(super) const CHEB_STEP: &str = r"
struct Params { n: u32, k: u32, use_q: u32, assign: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> rhs: array<real>;
@group(0) @binding(2) var<storage, read> q: array<real>;
@group(0) @binding(3) var<storage, read> inv: array<real>;
@group(0) @binding(4) var<storage, read> coef: array<real>;
@group(0) @binding(5) var<storage, read_write> d: array<real>;
@group(0) @binding(6) var<storage, read_write> x: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    var res = rhs[i];
    if (prm.use_q != 0u) {
        res = res - q[i];
    }
    var dn = coef[2u * prm.k + 1u] * inv[i] * res;
    if (prm.k > 0u) {
        dn = dn + coef[2u * prm.k] * d[i];
    }
    d[i] = dn;
    if (prm.assign != 0u) {
        x[i] = dn;
    } else {
        x[i] = x[i] + dn;
    }
}
";

/// `out = a − b`. Parameters `[n]`.
pub(super) const SUB: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> a: array<real>;
@group(0) @binding(2) var<storage, read> b: array<real>;
@group(0) @binding(3) var<storage, read_write> out: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        out[i] = a[i] - b[i];
    }
}
";

/// `y = y + s·x` with `s = scal[idx]`, negated when `neg != 0`. Parameters `[n, idx, neg]`.
pub(super) const AXPY: &str = r"
struct Params { n: u32, idx: u32, neg: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> x: array<real>;
@group(0) @binding(2) var<storage, read> scal: array<real>;
@group(0) @binding(3) var<storage, read_write> y: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        var s = scal[prm.idx];
        if (prm.neg != 0u) {
            s = -s;
        }
        y[i] = y[i] + s * x[i];
    }
}
";

/// `y = x + scal[idx]·y`. Parameters `[n, idx]`.
pub(super) const XPBY: &str = r"
struct Params { n: u32, idx: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> x: array<real>;
@group(0) @binding(2) var<storage, read> scal: array<real>;
@group(0) @binding(3) var<storage, read_write> y: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        y[i] = x[i] + scal[prm.idx] * y[i];
    }
}
";

/// First pass of `pairs` (1 to 3) dots: workgroup `g` sums the products of its chunk
/// `[g·chunk, (g + 1)·chunk)`, thread `t` the elements `t + 256·j` in order, then a fixed tree;
/// `part[p·groups + g]`. Parameters `[n, groups, chunk, 0]`. The pairs are unrolled: FXC
/// rejects a barrier inside a loop that contains a loop over thread-dependent bounds.
pub(super) fn dot_partials(pairs: usize) -> String {
    let mut body = String::new();
    for p in 0..pairs {
        body.push_str(&format!(
            r"
    {{
        var acc = real(0);
        for (var i = start + t; i < end; i += 256u) {{
            acc += a{p}[i] * b{p}[i];
        }}
        sh[t] = acc;
        workgroupBarrier();
        for (var s = 128u; s > 0u; s = s >> 1u) {{
            if (t < s) {{
                sh[t] = sh[t] + sh[t + s];
            }}
            workgroupBarrier();
        }}
        if (t == 0u) {{
            part[{p}u * prm.groups + g] = sh[0];
        }}
        workgroupBarrier();
    }}"
        ));
    }
    let mut decl = String::new();
    for p in 0..pairs {
        decl.push_str(&format!(
            "@group(0) @binding({}) var<storage, read> a{p}: array<real>;\n\
             @group(0) @binding({}) var<storage, read> b{p}: array<real>;\n",
            1 + 2 * p,
            2 + 2 * p
        ));
    }
    format!(
        r"
struct Params {{ n: u32, groups: u32, chunk: u32, p0: u32 }}
@group(0) @binding(0) var<uniform> prm: Params;
{decl}@group(0) @binding({out}) var<storage, read_write> part: array<real>;
var<workgroup> sh: array<real, 256>;

@compute @workgroup_size(256)
fn main(@builtin(local_invocation_id) lid: vec3<u32>,
        @builtin(workgroup_id) wid: vec3<u32>,
        @builtin(num_workgroups) nwg: vec3<u32>) {{
    let t = lid.x;
    let g = wid.x + wid.y * nwg.x;
    let start = g * prm.chunk;
    let end = min(start + prm.chunk, prm.n);{body}
}}
",
        out = 1 + 2 * pairs
    )
}

/// One workgroup: reduces the partials of each of the `pairs` dots (fixed tree) and applies the
/// scalar step of `iter::backend::ScalarState::step` (mode 0 = Init, 1 = Alpha, 2 = Beta).
/// Scalar slots as `iter::backend::slot`; `stat = [status, iterations]`. Parameters
/// `[groups, mode, 0, hist_len]`. Pairs unrolled as in [`dot_partials`].
pub(super) fn dot_final(pairs: usize) -> String {
    let mut body = String::new();
    for p in 0..pairs {
        body.push_str(&format!(
            r"
    {{
        var acc = real(0);
        for (var i = t; i < prm.groups; i += 256u) {{
            acc += part[{p}u * prm.groups + i];
        }}
        sh[t] = acc;
        workgroupBarrier();
        for (var s = 128u; s > 0u; s = s >> 1u) {{
            if (t < s) {{
                sh[t] = sh[t] + sh[t + s];
            }}
            workgroupBarrier();
        }}
        if (t == 0u) {{
            dots[{p}] = sh[0];
        }}
        workgroupBarrier();
    }}"
        ));
    }
    format!(
        r"
const BB = 0u;
const RZ = 1u;
const RR = 2u;
const ALPHA = 3u;
const BETA = 4u;
const TOL2 = 5u;
const THRESHOLD = 6u;
const PQ = 7u;
struct Params {{ groups: u32, mode: u32, p0: u32, hist_len: u32 }}
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> part: array<real>;
@group(0) @binding(2) var<storage, read_write> scal: array<real>;
@group(0) @binding(3) var<storage, read_write> stat: array<u32>;
@group(0) @binding(4) var<storage, read_write> hist: array<real>;
var<workgroup> sh: array<real, 256>;
var<workgroup> dots: array<real, 3>;

@compute @workgroup_size(256)
fn main(@builtin(local_invocation_id) lid: vec3<u32>) {{
    let t = lid.x;
    if (t < 3u) {{
        dots[t] = real(0);
    }}
    workgroupBarrier();{body}
    if (t != 0u) {{
        return;
    }}
    let d0 = dots[0];
    let d1 = dots[1];
    let d2 = dots[2];
    var status = stat[0];
    if (prm.mode == 0u) {{
        scal[RZ] = d0;
        scal[RR] = d1;
        scal[BB] = d2;
        let th = scal[TOL2] * d2;
        scal[THRESHOLD] = th;
        scal[ALPHA] = real(0);
        scal[BETA] = real(0);
        stat[1] = 0u;
        hist[0] = d1;
        if (d1 <= th) {{
            status = 1u;
        }} else if (d0 > real(0)) {{
            status = 0u;
        }} else {{
            status = 2u;
        }}
    }} else if (prm.mode == 1u) {{
        scal[PQ] = d0;
        var alpha = real(0);
        if (status == 0u) {{
            if (d0 > real(0)) {{
                alpha = scal[RZ] / d0;
            }} else {{
                status = 2u;
            }}
        }}
        scal[ALPHA] = alpha;
    }} else {{
        var beta = real(0);
        if (status == 0u) {{
            let k = stat[1] + 1u;
            stat[1] = k;
            scal[RR] = d0;
            if (k < prm.hist_len) {{
                hist[k] = d0;
            }}
            if (d0 <= scal[THRESHOLD]) {{
                status = 1u;
            }} else if (d1 > real(0)) {{
                beta = d1 / scal[RZ];
                scal[RZ] = d1;
            }} else {{
                status = 2u;
            }}
        }}
        scal[BETA] = beta;
    }}
    stat[0] = status;
}}
"
    )
}

/// Second pass of one dot ([`dot_partials`]`(1)`) without the PCG step: one workgroup sums
/// `part[0..groups]` (thread `t` the entries `t + 256·j` in order, then a fixed tree) into
/// `out[0]`. Parameters `[groups]`. Used by the Chebyshev λmax estimate (CMP-05).
pub(super) const DOT_FINAL_PLAIN: &str = r"
struct Params { groups: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> part: array<real>;
@group(0) @binding(2) var<storage, read_write> out: array<real>;
var<workgroup> sh: array<real, 256>;

@compute @workgroup_size(256)
fn main(@builtin(local_invocation_id) lid: vec3<u32>) {
    let t = lid.x;
    var acc = real(0);
    for (var i = t; i < prm.groups; i += 256u) {
        acc += part[i];
    }
    sh[t] = acc;
    workgroupBarrier();
    for (var s = 128u; s > 0u; s = s >> 1u) {
        if (t < s) {
            sh[t] = sh[t] + sh[t + s];
        }
        workgroupBarrier();
    }
    if (t == 0u) {
        out[0] = sh[0];
    }
}
";
