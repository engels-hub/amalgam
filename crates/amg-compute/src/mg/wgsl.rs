//! WGSL of the structured-grid multigrid (CMP-05), written once over `real` (f32 or f64).
//! Every kernel has its parameters in a uniform at binding 0 and runs one thread per element
//! (`amg_linear_id`); sums are in a fixed order, so results are bit-identical over runs.
//!
//! Grid convention: node `(i, j, k)` of an `nx × ny × nz` grid is `i + nx·(j + ny·k)`, cell
//! `(i, j, k)` of the `(nx − 1) × (ny − 1) × (nz − 1)` cells likewise; DOF `c` of node `p` is
//! `dpn·p + c`.

/// Shared parameter block of the Q1 kernels: nodes per axis and the node count.
const Q1_PARAMS: &str = r"
struct Params { nx: u32, ny: u32, nz: u32, n: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
";

/// The matrix-free Q1 Poisson operator `y = A x` (see `mg::q1_poisson_csr` for the matrix):
/// for a free node, `y = (h/3)·Σ_c k_c·x_i − (h/12)·Σ_c k_c·(the four nodes of cell c at a
/// face or body diagonal from i)`, with fixed neighbours read as 0; for a fixed node,
/// `y = (h/3)·Σ_c k_c·x_i`. `consts = [h/3, h/12]`. The 26 neighbour loads and 8 cell terms are
/// unrolled (no dynamically indexed local arrays).
pub(super) fn q1_apply() -> String {
    let mut s = String::from(Q1_PARAMS);
    s.push_str(
        r"@group(0) @binding(1) var<storage, read> coeff: array<real>;
@group(0) @binding(2) var<storage, read> fixed: array<u32>;
@group(0) @binding(3) var<storage, read> consts: array<real>;
@group(0) @binding(4) var<storage, read> x: array<real>;
@group(0) @binding(5) var<storage, read_write> y: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let nx = prm.nx;
    let nxy = prm.nx * prm.ny;
    let a = i % nx;
    let b = (i / nx) % prm.ny;
    let c = i / nxy;
    let cx = nx - 1u;
    let cxy = (nx - 1u) * (prm.ny - 1u);
    // Axis validity: m = the −1 side exists, p = the +1 side exists.
    let xm = a > 0u;
    let xp = a + 1u < nx;
    let ym = b > 0u;
    let yp = b + 1u < prm.ny;
    let zm = c > 0u;
    let zp = c + 1u < prm.nz;
    // Cell (a, b, c) index; the cells around the node are this minus 0/1, 0/cx, 0/cxy.
    let cb = a + cx * (b + (prm.ny - 1u) * c);
",
    );
    // Cell coefficients k_{sx sy sz} for s ∈ {m, p} (m = the cell on the −1 side).
    let side = |s: i32| if s < 0 { 'm' } else { 'p' };
    for sz in [-1, 1] {
        for sy in [-1, 1] {
            for sx in [-1, 1] {
                let name = format!("k{}{}{}", side(sx), side(sy), side(sz));
                let cond = format!(
                    "{}{} && {}{} && {}{}",
                    'x',
                    side(sx),
                    'y',
                    side(sy),
                    'z',
                    side(sz)
                );
                let mut idx = String::from("cb");
                if sx < 0 {
                    idx.push_str(" - 1u");
                }
                if sy < 0 {
                    idx.push_str(" - cx");
                }
                if sz < 0 {
                    idx.push_str(" - cxy");
                }
                s.push_str(&format!(
                    "    var {name} = real(0);\n    if ({cond}) {{ {name} = coeff[{idx}]; }}\n"
                ));
            }
        }
    }
    s.push_str(
        "    let ksum = ((kmmm + kpmm) + (kmpm + kppm)) + ((kmmp + kpmp) + (kmpp + kppp));\n\
         \x20   if (fixed[i] != 0u) {\n\
         \x20       y[i] = consts[0] * ksum * x[i];\n\
         \x20       return;\n\
         \x20   }\n",
    );
    // Neighbour values v_{dx dy dz} (n = −1, o = 0, p = +1), 0 outside or when fixed.
    let tag = |d: i32| match d {
        -1 => 'n',
        0 => 'o',
        _ => 'p',
    };
    for dz in -1..=1i32 {
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                if dx.abs() + dy.abs() + dz.abs() < 2 {
                    continue; // only face and body diagonals carry weight
                }
                let name = format!("v{}{}{}", tag(dx), tag(dy), tag(dz));
                let mut conds = Vec::new();
                let mut plus = Vec::new();
                let mut minus = Vec::new();
                for (d, axis, stride) in [(dx, 'x', "1u"), (dy, 'y', "nx"), (dz, 'z', "nxy")] {
                    match d {
                        -1 => {
                            conds.push(format!("{axis}m"));
                            minus.push(stride);
                        }
                        1 => {
                            conds.push(format!("{axis}p"));
                            plus.push(stride);
                        }
                        _ => {}
                    }
                }
                let mut idx = String::from("i");
                for p in &plus {
                    idx.push_str(&format!(" + {p}"));
                }
                for m in &minus {
                    idx.push_str(&format!(" - {m}"));
                }
                s.push_str(&format!(
                    "    var {name} = real(0);\n    if ({}) {{ let j = {idx}; if (fixed[j] == 0u) {{ {name} = x[j]; }} }}\n",
                    conds.join(" && ")
                ));
            }
        }
    }
    // Per cell on side (sx, sy, sz): the face diagonals (sx, sy, 0), (sx, 0, sz), (0, sy, sz)
    // and the body diagonal (sx, sy, sz).
    s.push_str("    var acc = real(0);\n");
    let t = |d: i32| if d < 0 { 'n' } else { 'p' };
    for sz in [-1, 1] {
        for sy in [-1, 1] {
            for sx in [-1, 1] {
                let k = format!("k{}{}{}", side(sx), side(sy), side(sz));
                s.push_str(&format!(
                    "    acc += {k} * ((v{x}{y}o + v{x}o{z}) + (vo{y}{z} + v{x}{y}{z}));\n",
                    x = t(sx),
                    y = t(sy),
                    z = t(sz)
                ));
            }
        }
    }
    s.push_str("    y[i] = consts[0] * ksum * x[i] - consts[1] * acc;\n}\n");
    s
}

/// The diagonal of the Q1 operator: `out = (h/3)·Σ_c k_c` (fixed nodes included), the cell
/// sum in the order of [`q1_apply`].
pub(super) const Q1_DIAGONAL: &str = r"
struct Params { nx: u32, ny: u32, nz: u32, n: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> coeff: array<real>;
@group(0) @binding(2) var<storage, read> consts: array<real>;
@group(0) @binding(3) var<storage, read_write> out: array<real>;

fn cell(ok: bool, idx: u32) -> real {
    if (ok) {
        return coeff[idx];
    }
    return real(0);
}

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let nx = prm.nx;
    let a = i % nx;
    let b = (i / nx) % prm.ny;
    let c = i / (nx * prm.ny);
    let cx = nx - 1u;
    let cxy = (nx - 1u) * (prm.ny - 1u);
    let xm = a > 0u;
    let xp = a + 1u < nx;
    let ym = b > 0u;
    let yp = b + 1u < prm.ny;
    let zm = c > 0u;
    let zp = c + 1u < prm.nz;
    let cb = a + cx * (b + (prm.ny - 1u) * c);
    let kmmm = cell(xm && ym && zm, cb - 1u - cx - cxy);
    let kpmm = cell(xp && ym && zm, cb - cx - cxy);
    let kmpm = cell(xm && yp && zm, cb - 1u - cxy);
    let kppm = cell(xp && yp && zm, cb - cxy);
    let kmmp = cell(xm && ym && zp, cb - 1u - cx);
    let kpmp = cell(xp && ym && zp, cb - cx);
    let kmpp = cell(xm && yp && zp, cb - 1u);
    let kppp = cell(xp && yp && zp, cb);
    let ksum = ((kmmm + kpmm) + (kmpm + kppm)) + ((kmmp + kpmp) + (kmpp + kppp));
    out[i] = consts[0] * ksum;
}
";

/// Coarse cell coefficients: the mean of the 8 children `(2I + a, 2J + b, 2K + c)`, a missing
/// child (padding past the fine grid) counting as 0. Parameters `[cx, cy, cz, count, fx, fy, fz,
/// 0]`: coarse cells, their count, fine cells.
pub(super) const COARSEN_CELLS: &str = r"
struct Params { cx: u32, cy: u32, cz: u32, n: u32, fx: u32, fy: u32, fz: u32, p0: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> fine: array<real>;
@group(0) @binding(2) var<storage, read_write> coarse: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let a = 2u * (i % prm.cx);
    let b = 2u * ((i / prm.cx) % prm.cy);
    let c = 2u * (i / (prm.cx * prm.cy));
    var acc = real(0);
    for (var dz = 0u; dz < 2u; dz++) {
        for (var dy = 0u; dy < 2u; dy++) {
            for (var dx = 0u; dx < 2u; dx++) {
                if (a + dx < prm.fx && b + dy < prm.fy && c + dz < prm.fz) {
                    acc += fine[(a + dx) + prm.fx * ((b + dy) + prm.fy * (c + dz))];
                }
            }
        }
    }
    coarse[i] = acc * real(0.125);
}
";

/// Coarse fixed mask (one DOF per node): coarse node `c` takes the flag of fine node
/// `min(2c, n_f − 1)` per axis, so a Dirichlet face on the last fine node of an odd-cell axis
/// stays fixed on the padded coarse grid. Parameters `[cx, cy, cz, count, fx, fy, fz, 0]`:
/// coarse nodes, their count, fine nodes.
pub(super) const COARSEN_FIXED: &str = r"
struct Params { cx: u32, cy: u32, cz: u32, n: u32, fx: u32, fy: u32, fz: u32, p0: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> fine: array<u32>;
@group(0) @binding(2) var<storage, read_write> coarse: array<u32>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let a = min(2u * (i % prm.cx), prm.fx - 1u);
    let b = min(2u * ((i / prm.cx) % prm.cy), prm.fy - 1u);
    let c = min(2u * (i / (prm.cx * prm.cy)), prm.fz - 1u);
    coarse[i] = fine[a + prm.fx * (b + prm.fy * c)];
}
";

/// Shared parameters of the transfers: fine nodes, coarse nodes, DOFs per node, thread count.
const TRANSFER_PARAMS: &str = r"
struct Params { fx: u32, fy: u32, fz: u32, dpn: u32, cx: u32, cy: u32, cz: u32, n: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
";

/// Restriction `b_c = (I − F_c) Pᵀ (I − F_f) (rhs − ax)`, `P` trilinear: coarse DOF `q` of node
/// `c` sums the fine DOFs `q` of nodes `2c + d`, `d ∈ {−1, 0, 1}³` inside the fine grid, with
/// weight `Π (d == 0 ? 1 : ½)`; fixed fine DOFs are skipped and fixed coarse DOFs get 0.
/// `n` = coarse DOFs.
pub(super) fn restrict() -> String {
    format!(
        r"{TRANSFER_PARAMS}@group(0) @binding(1) var<storage, read> rhs: array<real>;
@group(0) @binding(2) var<storage, read> ax: array<real>;
@group(0) @binding(3) var<storage, read> ffixed: array<u32>;
@group(0) @binding(4) var<storage, read> cfixed: array<u32>;
@group(0) @binding(5) var<storage, read_write> b: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {{
        return;
    }}
    if (cfixed[i] != 0u) {{
        b[i] = real(0);
        return;
    }}
    let q = i % prm.dpn;
    let node = i / prm.dpn;
    let ci = node % prm.cx;
    let cj = (node / prm.cx) % prm.cy;
    let ck = node / (prm.cx * prm.cy);
    var acc = real(0);
    for (var dz = 0u; dz < 3u; dz++) {{
        let fk = 2u * ck + dz;
        if (fk < 1u || fk > prm.fz) {{
            continue;
        }}
        var wz = real(1);
        if (dz != 1u) {{
            wz = real(0.5);
        }}
        for (var dy = 0u; dy < 3u; dy++) {{
            let fj = 2u * cj + dy;
            if (fj < 1u || fj > prm.fy) {{
                continue;
            }}
            var wy = wz;
            if (dy != 1u) {{
                wy = wz * real(0.5);
            }}
            for (var dx = 0u; dx < 3u; dx++) {{
                let fi = 2u * ci + dx;
                if (fi < 1u || fi > prm.fx) {{
                    continue;
                }}
                var w = wy;
                if (dx != 1u) {{
                    w = wy * real(0.5);
                }}
                let f = prm.dpn * ((fi - 1u) + prm.fx * ((fj - 1u) + prm.fy * (fk - 1u))) + q;
                if (ffixed[f] == 0u) {{
                    acc += w * (rhs[f] - ax[f]);
                }}
            }}
        }}
    }}
    b[i] = acc;
}}
"
    )
}

/// Prolongation `x_f += (I − F_f) P (I − F_c) x_c`, `P` trilinear: fine node `f` takes coarse
/// node `f/2` (even `f`) or `½` of `(f − 1)/2` and `(f + 1)/2` (odd `f`) per axis. `n` = fine
/// DOFs.
pub(super) fn prolong() -> String {
    format!(
        r"{TRANSFER_PARAMS}@group(0) @binding(1) var<storage, read> xc: array<real>;
@group(0) @binding(2) var<storage, read> ffixed: array<u32>;
@group(0) @binding(3) var<storage, read> cfixed: array<u32>;
@group(0) @binding(4) var<storage, read_write> x: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n || ffixed[i] != 0u) {{
        return;
    }}
    let q = i % prm.dpn;
    let node = i / prm.dpn;
    let fi = node % prm.fx;
    let fj = (node / prm.fx) % prm.fy;
    let fk = node / (prm.fx * prm.fy);
    // Odd positions interpolate two coarse nodes with weight 1/2, even ones copy one.
    let ni = 1u + (fi & 1u);
    let nj = 1u + (fj & 1u);
    let nk = 1u + (fk & 1u);
    var wi = real(1);
    if (ni == 2u) {{
        wi = real(0.5);
    }}
    var wj = real(1);
    if (nj == 2u) {{
        wj = real(0.5);
    }}
    var wk = real(1);
    if (nk == 2u) {{
        wk = real(0.5);
    }}
    let w = wi * wj * wk;
    var acc = real(0);
    for (var c = 0u; c < nk; c++) {{
        let ck = (fk >> 1u) + c;
        for (var b = 0u; b < nj; b++) {{
            let cj = (fj >> 1u) + b;
            for (var a = 0u; a < ni; a++) {{
                let ci = (fi >> 1u) + a;
                let k = prm.dpn * (ci + prm.cx * (cj + prm.cy * ck)) + q;
                if (cfixed[k] == 0u) {{
                    acc += xc[k];
                }}
            }}
        }}
    }}
    x[i] = x[i] + w * acc;
}}
"
    )
}

/// `x = 0`. Parameters `[n]`.
pub(super) const ZERO: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read_write> x: array<real>;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i < prm.n) {
        x[i] = real(0);
    }
}
";

/// CMP-11: `x += P·xc` for a prolongator in `BR × K` blocks (block CSR by fine node), one thread
/// per fine DOF. Parameters `[fine DOFs]`.
pub(super) const AMG_PROLONG: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> row_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> cols: array<u32>;
@group(0) @binding(3) var<storage, read> vals: array<real>;
@group(0) @binding(4) var<storage, read> xc: array<real>;
@group(0) @binding(5) var<storage, read_write> x: array<real>;
override BR: u32 = 3u;
override K: u32 = 6u;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let node = i / BR;
    let r = i % BR;
    var acc = real(0);
    let e = row_ptr[node + 1u];
    for (var b = row_ptr[node]; b < e; b++) {
        let v = (b * BR + r) * K;
        let c = cols[b] * K;
        for (var j = 0u; j < K; j++) {
            acc += vals[v + j] * xc[c + j];
        }
    }
    x[i] = x[i] + acc;
}
";

/// CMP-11: `bc = Pᵀ·(rhs − ax)` with the blocks of [`AMG_PROLONG`], found by coarse node through
/// `blocks` (pairs: fine node, block index); one thread per coarse DOF, a fixed summation order.
/// Parameters `[coarse DOFs]`.
pub(super) const AMG_RESTRICT: &str = r"
struct Params { n: u32, p0: u32, p1: u32, p2: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> coarse_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> blocks: array<u32>;
@group(0) @binding(3) var<storage, read> vals: array<real>;
@group(0) @binding(4) var<storage, read> rhs: array<real>;
@group(0) @binding(5) var<storage, read> ax: array<real>;
@group(0) @binding(6) var<storage, read_write> bc: array<real>;
override BR: u32 = 3u;
override K: u32 = 6u;

@compute @workgroup_size(256)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let agg = i / K;
    let c = i % K;
    var acc = real(0);
    let e = coarse_ptr[agg + 1u];
    for (var s = coarse_ptr[agg]; s < e; s++) {
        let f = blocks[2u * s] * BR;
        let v = blocks[2u * s + 1u] * BR * K + c;
        for (var r = 0u; r < BR; r++) {
            acc += vals[v + r * K] * (rhs[f + r] - ax[f + r]);
        }
    }
    bc[i] = acc;
}
";
