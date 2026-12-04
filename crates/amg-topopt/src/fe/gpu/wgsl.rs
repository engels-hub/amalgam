//! WGSL of the matrix-free H8 elasticity operator (GEN-03, note §5.2), written once over `real`
//! (f32 or f64, `amg_compute`'s prelude). One thread per grid node gathers from its ≤ 8
//! adjacent cells; nothing is scattered and every sum runs in a fixed order, so the result is
//! bit-identical over runs.
//!
//! Grid convention (as the CPU reference and CMP-05): node `(i, j, k)` of an `nx × ny × nz`
//! grid is `i + nx·(j + ny·k)`, cell `(i, j, k)` of the `(nx − 1) × (ny − 1) × (nz − 1)` cells
//! likewise, DOF `c` of node `p` is `3p + c`. Element node order (000, 100, 110, 010, 001, 101,
//! 111, 011); local node `lb` sits at offset `(((lb + 1) >> 1) & 1, (lb >> 1) & 1, lb >> 2)`,
//! and offset `o = ox + 2·oy + 4·oz` is local node `o ^ ((o >> 1) & 1)`.
//!
//! Bindings of both kernels: 0 parameters (`nx, ny, nz, nodes`), 1 cell moduli, 2 projector
//! index per node (0 free, 1 zero, ≥ 2 a row-major 3×3 in `ptab`), 3 `ptab`, 4 `ke` (the
//! unit-modulus 24×24 element matrix of the level, row-major, then the mean diagonal entry
//! `kd` of a node block at index 576).

/// Shared declarations.
const COMMON: &str = r"
struct Params { nx: u32, ny: u32, nz: u32, n: u32 }
@group(0) @binding(0) var<uniform> prm: Params;
@group(0) @binding(1) var<storage, read> moduli: array<real>;
@group(0) @binding(2) var<storage, read> proj: array<u32>;
@group(0) @binding(3) var<storage, read> ptab: array<real>;
@group(0) @binding(4) var<storage, read> ke: array<real>;

// P v for projector table entry `p` (≥ 2).
fn table_mul(p: u32, v: vec3<real>) -> vec3<real> {
    let t = 9u * p;
    return vec3<real>(
        ptab[t] * v.x + ptab[t + 1u] * v.y + ptab[t + 2u] * v.z,
        ptab[t + 3u] * v.x + ptab[t + 4u] * v.y + ptab[t + 5u] * v.z,
        ptab[t + 6u] * v.x + ptab[t + 7u] * v.y + ptab[t + 8u] * v.z,
    );
}

// `d` of a node: the mean diagonal entry of its stiffness block (1 where that is not positive).
fn node_scale(msum: real) -> real {
    let d = msum * ke[576u];
    if (d > real(0)) {
        return d;
    }
    return real(1);
}
";

/// `y = A x`, `A = P K P + d (I − P)` per node (the CPU reference's `Level::apply`):
/// neighbour values are projected on the fly, a free node takes `K P x`, a zero node `d x`, a
/// general one `P (K P x) + d (x − P x)`.
pub(super) fn h8_apply() -> String {
    let mut s = String::from(COMMON);
    s.push_str(
        r"@group(0) @binding(5) var<storage, read> x: array<real>;
@group(0) @binding(6) var<storage, read_write> y: array<real>;

// P_q x_q.
fn load_projected(q: u32) -> vec3<real> {
    let p = proj[q];
    if (p == 1u) {
        return vec3<real>(real(0), real(0), real(0));
    }
    let v = vec3<real>(x[3u * q], x[3u * q + 1u], x[3u * q + 2u]);
    if (p == 0u) {
        return v;
    }
    return table_mul(p, v);
}

@compute @workgroup_size(WG)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let nx = prm.nx;
    let ny = prm.ny;
    let a = i % nx;
    let b = (i / nx) % ny;
    let c = i / (nx * ny);
    let cx = nx - 1u;
    let cy = ny - 1u;
    let cz = prm.nz - 1u;
    let p = proj[i];
    var acc = vec3<real>(real(0), real(0), real(0));
    var msum = real(0);
    for (var ez = 0u; ez < 2u; ez = ez + 1u) {
        if (c + ez == 0u || c + ez > cz) {
            continue;
        }
        let ek = c + ez - 1u;
        for (var ey = 0u; ey < 2u; ey = ey + 1u) {
            if (b + ey == 0u || b + ey > cy) {
                continue;
            }
            let ej = b + ey - 1u;
            for (var ex = 0u; ex < 2u; ex = ex + 1u) {
                if (a + ex == 0u || a + ex > cx) {
                    continue;
                }
                let ei = a + ex - 1u;
                let m = moduli[ei + cx * (ej + cy * ek)];
                msum = msum + m;
                if (m == real(0) || p == 1u) {
                    continue;
                }
                let o = (1u - ex) + 2u * (1u - ey) + 4u * (1u - ez);
                let la = o ^ ((o >> 1u) & 1u);
                let base = ei + nx * (ej + ny * ek);
                var sx = real(0);
                var sy = real(0);
                var sz = real(0);
                for (var lb = 0u; lb < 8u; lb = lb + 1u) {
                    let q = base + (((lb + 1u) >> 1u) & 1u) + nx * (((lb >> 1u) & 1u) + ny * (lb >> 2u));
                    let v = load_projected(q);
                    let r = 72u * la + 3u * lb;
                    sx = sx + (ke[r] * v.x + ke[r + 1u] * v.y + ke[r + 2u] * v.z);
                    sy = sy + (ke[r + 24u] * v.x + ke[r + 25u] * v.y + ke[r + 26u] * v.z);
                    sz = sz + (ke[r + 48u] * v.x + ke[r + 49u] * v.y + ke[r + 50u] * v.z);
                }
                acc = acc + m * vec3<real>(sx, sy, sz);
            }
        }
    }
    var out = acc;
    if (p != 0u) {
        let xi = vec3<real>(x[3u * i], x[3u * i + 1u], x[3u * i + 2u]);
        let d = node_scale(msum);
        if (p == 1u) {
            out = d * xi;
        } else {
            out = table_mul(p, acc) + d * (xi - table_mul(p, xi));
        }
    }
    y[3u * i] = out.x;
    y[3u * i + 1u] = out.y;
    y[3u * i + 2u] = out.z;
}
",
    );
    s
}

/// The diagonal of `A` (the CPU reference's `Level::diagonal`): the node block
/// `B = Σ m_e Ke_aa`; a free node takes `diag B`, a zero node `d`, a general one
/// `diag(P B P) + d (1 − P_rr)`.
pub(super) fn h8_diagonal() -> String {
    let mut s = String::from(COMMON);
    s.push_str(
        r"@group(0) @binding(5) var<storage, read_write> out: array<real>;

@compute @workgroup_size(WG)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.n) {
        return;
    }
    let nx = prm.nx;
    let ny = prm.ny;
    let a = i % nx;
    let b = (i / nx) % ny;
    let c = i / (nx * ny);
    let cx = nx - 1u;
    let cy = ny - 1u;
    let cz = prm.nz - 1u;
    // Row-major node block.
    var b0 = vec3<real>(real(0), real(0), real(0));
    var b1 = vec3<real>(real(0), real(0), real(0));
    var b2 = vec3<real>(real(0), real(0), real(0));
    var msum = real(0);
    for (var ez = 0u; ez < 2u; ez = ez + 1u) {
        if (c + ez == 0u || c + ez > cz) {
            continue;
        }
        let ek = c + ez - 1u;
        for (var ey = 0u; ey < 2u; ey = ey + 1u) {
            if (b + ey == 0u || b + ey > cy) {
                continue;
            }
            let ej = b + ey - 1u;
            for (var ex = 0u; ex < 2u; ex = ex + 1u) {
                if (a + ex == 0u || a + ex > cx) {
                    continue;
                }
                let ei = a + ex - 1u;
                let m = moduli[ei + cx * (ej + cy * ek)];
                msum = msum + m;
                let o = (1u - ex) + 2u * (1u - ey) + 4u * (1u - ez);
                let la = o ^ ((o >> 1u) & 1u);
                let r = 75u * la;
                b0 = b0 + m * vec3<real>(ke[r], ke[r + 1u], ke[r + 2u]);
                b1 = b1 + m * vec3<real>(ke[r + 24u], ke[r + 25u], ke[r + 26u]);
                b2 = b2 + m * vec3<real>(ke[r + 48u], ke[r + 49u], ke[r + 50u]);
            }
        }
    }
    let p = proj[i];
    var dg = vec3<real>(b0.x, b1.y, b2.z);
    if (p == 1u) {
        let d = node_scale(msum);
        dg = vec3<real>(d, d, d);
    } else if (p >= 2u) {
        let d = node_scale(msum);
        let t = 9u * p;
        // (P B P)_rr = Σ_jk P_rj B_jk P_kr (P symmetric): row r of P times B times row r.
        for (var r = 0u; r < 3u; r = r + 1u) {
            let pr = vec3<real>(ptab[t + 3u * r], ptab[t + 3u * r + 1u], ptab[t + 3u * r + 2u]);
            let bp = vec3<real>(
                b0.x * pr.x + b0.y * pr.y + b0.z * pr.z,
                b1.x * pr.x + b1.y * pr.y + b1.z * pr.z,
                b2.x * pr.x + b2.y * pr.y + b2.z * pr.z,
            );
            dg[r] = (pr.x * bp.x + pr.y * bp.y + pr.z * bp.z) + d * (real(1) - pr[r]);
        }
    }
    out[3u * i] = dg.x;
    out[3u * i + 1u] = dg.y;
    out[3u * i + 2u] = dg.z;
}
",
    );
    s
}
