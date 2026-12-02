// amg-implicit IMP-02: the SDF tape interpreter (S08 design note §4), in f32.
//
// One shader for every graph: the tape (`ops`) and its parameters (`kp`) are buffers, so a new
// graph or a parameter edit never compiles a pipeline. Coordinates are rebased to a centre `c`
// chosen on the CPU (f64): the query point register holds `p - c`, and the tape was rewritten
// so that transforms and primitives reading the query point still see world coordinates
// (`eval::gpu::GpuTape`).
//
// Entry points (one pipeline each):
// - `classify`: interval (ball) evaluation of boxes given as cell ranges; writes 0 = outside
//   the band, 1 = inside the band, 2 = keep.
// - `sample_bricks`: corner samples of 8³-cell bricks (9³ per brick), `d / h` clamped to
//   `±clamp_v`, two f16 per word (even sample in the low half, CMP-02 `F16Packed`).
// - `eval_points`: raw f32 values at (rebased) points.
//
// Sampled grids (IMP-12) live in `gd` (`grid::SampledGrid::gpu_words`): a grid op has its header
// word offset in `op.z` and 15 parameters at `kp[op.w..]`: origin (rebased), 1/h, cells (3),
// scale, offset, kind (0 distance, 1 scalar), h, Lipschitz bound, value range (lo, hi), and the
// smallest value on the box faces (base of the distance extension outside the box).
//
// The prelude of `amg_compute::gpu::Kernel` (`WG`, `amg_linear_id`) is prepended.

struct Params {
    // Rebased position of sample (0, 0, 0) (`classify`, `sample_bricks`).
    origin: vec3<f32>,
    // Cell size, mm.
    h: f32,
    n_ops: u32,
    out_reg: u32,
    // Number of boxes / words / points.
    count: u32,
    // Classification half-width (band plus the f32 margin), mm.
    band: f32,
    inv_h: f32,
    clamp_v: f32,
    pad0: u32,
    pad1: u32,
}

@group(0) @binding(0) var<uniform> prm: Params;
// Per op: (code, dst | a << 16, b, param offset).
@group(0) @binding(1) var<storage, read> ops: array<vec4<u32>>;
@group(0) @binding(2) var<storage, read> kp: array<f32>;
@group(0) @binding(3) var<storage, read> inp: array<vec4<u32>>;
@group(0) @binding(4) var<storage, read_write> outp: array<u32>;
@group(0) @binding(5) var<storage, read> gd: array<u32>;

const OP_XFORM: u32 = 0u;
const OP_SPHERE: u32 = 1u;
const OP_BOX: u32 = 2u;
const OP_CYLINDER: u32 = 3u;
const OP_CAPSULE: u32 = 4u;
const OP_CONE: u32 = 5u;
const OP_TORUS: u32 = 6u;
const OP_HALF_SPACE: u32 = 7u;
const OP_SCALE: u32 = 8u;
const OP_MIN: u32 = 9u;
const OP_MAX: u32 = 10u;
const OP_SMIN: u32 = 11u;
const OP_SMAX: u32 = 12u;
const OP_NEG: u32 = 13u;
const OP_SUBC: u32 = 14u;
const OP_SUB: u32 = 15u;
const OP_SHELLC: u32 = 16u;
const OP_SHELL: u32 = 17u;
const OP_RAMP: u32 = 18u;
const OP_GRID: u32 = 19u;

// Grid slot code of a Fill1 brick (Fill0 is 0xffffffff); brick indices are below it.
const G_FILL1: u32 = 0xfffffffeu;
// Words per stored grid brick (729 f16 samples, two per word).
const G_BRICK_WORDS: u32 = 365u;

// Register files (`eval::gpu::GPU_SCALAR_REGS`, `GPU_POINT_REGS`).
var<private> rs: array<f32, 32>;
var<private> rp: array<vec3<f32>, 16>;
var<private> ri: array<vec2<f32>, 32>;
var<private> rb: array<vec4<f32>, 16>;

// Relative slack of one f32 operation chain in interval evaluation (about 32 ulp).
const EPS: f32 = 4e-6;
// "Unknown" interval bound.
const BIG: f32 = 1e30;

fn smin(a: f32, b: f32, k: f32) -> f32 {
    let h = max(k - abs(a - b), 0.0) / k;
    return min(a, b) - h * h * (0.25 * k);
}

fn ramp(o: u32, x: f32) -> f32 {
    var u = clamp((x - kp[o]) / (kp[o + 1u] - kp[o]), 0.0, 1.0);
    if (kp[o + 4u] != 0.0) {
        u = u * u * (3.0 - u - u);
    }
    return kp[o + 2u] + u * (kp[o + 3u] - kp[o + 2u]);
}

// Exact primitive SDFs (`graph::prim`), parameters at `kp[o..]`, local point `p`.
fn prim_value(code: u32, o: u32, p: vec3<f32>) -> f32 {
    switch code {
        case OP_SPHERE: {
            return length(p) - kp[o];
        }
        case OP_BOX: {
            let cr = kp[o + 3u];
            let q = abs(p) - vec3<f32>(kp[o] - cr, kp[o + 1u] - cr, kp[o + 2u] - cr);
            return length(max(q, vec3<f32>(0.0))) + min(max(q.x, max(q.y, q.z)), 0.0) - cr;
        }
        case OP_CYLINDER: {
            let dx = length(p.xy) - kp[o];
            let dy = abs(p.z) - kp[o + 1u];
            return min(max(dx, dy), 0.0) + length(max(vec2<f32>(dx, dy), vec2<f32>(0.0)));
        }
        case OP_CAPSULE: {
            let a = vec3<f32>(kp[o], kp[o + 1u], kp[o + 2u]);
            let ba = vec3<f32>(kp[o + 3u], kp[o + 4u], kp[o + 5u]) - a;
            let pa = p - a;
            let bb = dot(ba, ba);
            var t = 0.0;
            if (bb > 0.0) {
                t = clamp(dot(pa, ba) / bb, 0.0, 1.0);
            }
            return length(pa - ba * t) - kp[o + 6u];
        }
        case OP_CONE: {
            let r1 = kp[o];
            let r2 = kp[o + 1u];
            let hh = 0.5 * kp[o + 2u];
            let qx = length(p.xy);
            let qy = p.z - hh;
            let k2 = vec2<f32>(r2 - r1, 2.0 * hh);
            let rr = select(r2, r1, qy < 0.0);
            let ca = vec2<f32>(qx - min(qx, rr), abs(qy) - hh);
            let t = clamp(dot(vec2<f32>(r2 - qx, hh - qy), k2) / dot(k2, k2), 0.0, 1.0);
            let cb = vec2<f32>(qx - r2 + k2.x * t, qy - hh + k2.y * t);
            let d = sqrt(min(dot(ca, ca), dot(cb, cb)));
            return select(d, -d, cb.x < 0.0 && ca.y < 0.0);
        }
        case OP_TORUS: {
            let qx = length(p.xy) - kp[o];
            return length(vec2<f32>(qx, p.z)) - kp[o + 1u];
        }
        case OP_HALF_SPACE: {
            return dot(p, vec3<f32>(kp[o], kp[o + 1u], kp[o + 2u])) - kp[o + 3u];
        }
        default: {
            return 0.0;
        }
    }
}

fn prim_params(code: u32) -> u32 {
    switch code {
        case OP_SPHERE: { return 1u; }
        case OP_BOX: { return 4u; }
        case OP_CYLINDER, OP_TORUS: { return 2u; }
        case OP_CAPSULE: { return 7u; }
        case OP_CONE: { return 3u; }
        case OP_HALF_SPACE: { return 4u; }
        default: { return 0u; }
    }
}

fn xform(o: u32, x: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(
        x.x * kp[o] + x.y * kp[o + 3u] + x.z * kp[o + 6u] + kp[o + 9u],
        x.x * kp[o + 1u] + x.y * kp[o + 4u] + x.z * kp[o + 7u] + kp[o + 10u],
        x.x * kp[o + 2u] + x.y * kp[o + 5u] + x.z * kp[o + 8u] + kp[o + 11u],
    );
}

// ── sampled grids (IMP-12, `grid` module docs) ─────────────────────────────────────────

fn g_load(base: u32, s: u32) -> f32 {
    let v = unpack2x16float(gd[base + (s >> 1u)]);
    return select(v.x, v.y, (s & 1u) == 1u);
}

fn g_lerp8(c0: f32, c1: f32, c2: f32, c3: f32, c4: f32, c5: f32, c6: f32, c7: f32,
           t: vec3<f32>) -> f32 {
    let x00 = c0 * (1.0 - t.x) + c1 * t.x;
    let x10 = c2 * (1.0 - t.x) + c3 * t.x;
    let x01 = c4 * (1.0 - t.x) + c5 * t.x;
    let x11 = c6 * (1.0 - t.x) + c7 * t.x;
    let y0 = x00 * (1.0 - t.y) + x10 * t.y;
    let y1 = x01 * (1.0 - t.y) + x11 * t.y;
    return y0 * (1.0 - t.z) + y1 * t.z;
}

fn g_dims(o: u32) -> vec3<f32> {
    return vec3<f32>(kp[o + 4u], kp[o + 5u], kp[o + 6u]);
}

// The cell holding the clamped sample-unit point `qc`.
fn g_cell(qc: vec3<f32>, dims: vec3<f32>) -> vec3<i32> {
    return clamp(vec3<i32>(floor(qc)), vec3<i32>(0), vec3<i32>(dims) - vec3<i32>(1));
}

// Index of brick `b` in the grid's dense brick table.
fn g_brick(hdr: u32, b: vec3<u32>) -> u32 {
    return hdr + gd[hdr + 3u] + 2u * ((b.z * gd[hdr + 1u] + b.y) * gd[hdr] + b.x);
}

// Trilinear value in stored units at the clamped point `qc`.
fn g_inner(hdr: u32, qc: vec3<f32>, dims: vec3<f32>) -> f32 {
    let i = g_cell(qc, dims);
    let t = qc - vec3<f32>(i);
    let slot = gd[g_brick(hdr, vec3<u32>(i >> vec3<u32>(3u)))];
    if (slot >= G_FILL1) {
        return bitcast<f32>(gd[hdr + select(5u, 6u, slot == G_FILL1)]);
    }
    let base = hdr + gd[hdr + 4u] + slot * G_BRICK_WORDS;
    let l = vec3<u32>(i & vec3<i32>(7));
    let s = l.x + 9u * (l.y + 9u * l.z);
    return g_lerp8(
        g_load(base, s), g_load(base, s + 1u), g_load(base, s + 9u), g_load(base, s + 10u),
        g_load(base, s + 81u), g_load(base, s + 82u), g_load(base, s + 90u),
        g_load(base, s + 91u), t);
}

fn grid_value(hdr: u32, o: u32, p: vec3<f32>) -> f32 {
    let dims = g_dims(o);
    let q = (p - vec3<f32>(kp[o], kp[o + 1u], kp[o + 2u])) * kp[o + 3u];
    let qc = clamp(q, vec3<f32>(0.0), dims);
    var v = kp[o + 8u] + kp[o + 7u] * g_inner(hdr, qc, dims);
    if (kp[o + 9u] == 0.0 && any(q != qc)) {
        v = max(v, kp[o + 14u] + length(q - qc) * kp[o + 10u]);
    }
    return v;
}

// Interval over the ball (centre `b.xyz`, radius `b.w`): the ranges of the bricks it touches
// (at most 512, else the global range), the distance extension outside the box, intersected
// with value(centre) ± L·r, widened for f32 rounding.
fn grid_interval(hdr: u32, o: u32, b: vec4<f32>) -> vec2<f32> {
    let c = b.xyz;
    let r = b.w;
    let dims = g_dims(o);
    let org = vec3<f32>(kp[o], kp[o + 1u], kp[o + 2u]);
    let inv_h = kp[o + 3u];
    let reach = r * (1.0 + EPS) + EPS * (1.0 + vmax(c) + vmax(org));
    let q0 = clamp((c - vec3<f32>(reach) - org) * inv_h - vec3<f32>(1e-3), vec3<f32>(0.0), dims);
    let q1 = clamp((c + vec3<f32>(reach) - org) * inv_h + vec3<f32>(1e-3), vec3<f32>(0.0), dims);
    let b0 = vec3<u32>(g_cell(q0, dims) >> vec3<u32>(3u));
    let b1 = vec3<u32>(g_cell(q1, dims) >> vec3<u32>(3u));
    let n = b1 - b0 + vec3<u32>(1u);
    var lo = kp[o + 12u];
    var hi = kp[o + 13u];
    if (n.x * n.y * n.z <= 512u) {
        var smin = BIG;
        var smax = -BIG;
        for (var z = b0.z; z <= b1.z; z = z + 1u) {
            for (var y = b0.y; y <= b1.y; y = y + 1u) {
                for (var x = b0.x; x <= b1.x; x = x + 1u) {
                    let rg = unpack2x16float(gd[g_brick(hdr, vec3<u32>(x, y, z)) + 1u]);
                    smin = min(smin, rg.x);
                    smax = max(smax, rg.y);
                }
            }
        }
        lo = kp[o + 8u] + kp[o + 7u] * smin;
        hi = kp[o + 8u] + kp[o + 7u] * smax;
    }
    let v = grid_value(hdr, o, c);
    var dc = 0.0;
    if (kp[o + 9u] == 0.0) {
        let q = (c - org) * inv_h;
        dc = length(q - clamp(q, vec3<f32>(0.0), dims)) * kp[o + 10u];
        // Inside the box the value is the interpolant alone: the lower bound only rises when
        // the ball misses the box.
        if (dc > reach * (1.0 + 4.0 * EPS) + EPS * kp[o + 10u]) {
            lo = max(lo, kp[o + 14u] + dc - r);
        }
        hi = max(hi, kp[o + 14u] + dc + r);
    }
    let lr = kp[o + 11u] * r;
    lo = max(lo, v - lr);
    hi = min(hi, v + lr);
    // Position rounding (about EPS of the coordinates) moves the value by at most L times it.
    return wid(vec2<f32>(lo, hi), 1.0 + abs(v) + lr + dc + max(abs(lo), abs(hi))
        + kp[o + 11u] * (vmax(c) + vmax(org)));
}

// Value of the tape at the rebased point `q`.
fn run_value(q: vec3<f32>) -> f32 {
    rp[0] = q;
    for (var i = 0u; i < prm.n_ops; i = i + 1u) {
        let op = ops[i];
        let code = op.x;
        let d = op.y & 0xffffu;
        let a = op.y >> 16u;
        let o = op.w;
        if (code == OP_XFORM) {
            rp[d] = xform(o, rp[a]);
        } else if (code == OP_GRID) {
            rs[d] = grid_value(op.z, o, rp[a]);
        } else if (code <= OP_HALF_SPACE) {
            rs[d] = prim_value(code, o, rp[a]);
        } else {
            let x = rs[a];
            let y = rs[op.z];
            var r = 0.0;
            switch code {
                case OP_SCALE: { r = x * kp[o]; }
                case OP_MIN: { r = min(x, y); }
                case OP_MAX: { r = max(x, y); }
                case OP_SMIN: { r = smin(x, y, kp[o]); }
                case OP_SMAX: { r = -smin(-x, -y, kp[o]); }
                case OP_NEG: { r = -x; }
                case OP_SUBC: { r = x - kp[o]; }
                case OP_SUB: { r = x - y; }
                case OP_SHELLC: { r = abs(x + kp[o]) - kp[o + 1u]; }
                case OP_SHELL: { r = abs(x + y * kp[o]) - y * 0.5; }
                case OP_RAMP: { r = ramp(o, x); }
                default: {}
            }
            rs[d] = r;
        }
    }
    return rs[prm.out_reg];
}

// ── interval (ball) evaluation ─────────────────────────────────────────────────────────

fn wid(v: vec2<f32>, mag: f32) -> vec2<f32> {
    let e = EPS * mag;
    return vec2<f32>(v.x - e, v.y + e);
}

fn amax(v: vec2<f32>) -> f32 {
    return max(abs(v.x), abs(v.y));
}

fn vmax(v: vec3<f32>) -> f32 {
    let a = abs(v);
    return max(a.x, max(a.y, a.z));
}

fn iabs(v: vec2<f32>) -> vec2<f32> {
    if (v.x >= 0.0) {
        return v;
    }
    if (v.y <= 0.0) {
        return vec2<f32>(-v.y, -v.x);
    }
    return vec2<f32>(0.0, max(-v.x, v.y));
}

fn iscale(v: vec2<f32>, c: f32) -> vec2<f32> {
    let s = select(vec2<f32>(v.y * c, v.x * c), v * c, c >= 0.0);
    return wid(s, amax(s));
}

// smin is non-decreasing in both arguments: the corners span the result.
fn ismin(a: vec2<f32>, b: vec2<f32>, k: f32) -> vec2<f32> {
    let lo = smin(a.x, b.x, k);
    let hi = smin(a.y, b.y, k);
    return wid(vec2<f32>(lo, hi), k + max(amax(a), amax(b)));
}

// Interval of the tape over the ball (centre `c`, rebased; radius `r`). Point registers hold
// balls (similarities map balls to balls), scalar registers intervals.
fn run_interval(c: vec3<f32>, r: f32) -> vec2<f32> {
    rb[0] = vec4<f32>(c, r);
    for (var i = 0u; i < prm.n_ops; i = i + 1u) {
        let op = ops[i];
        let code = op.x;
        let d = op.y & 0xffffu;
        let a = op.y >> 16u;
        let o = op.w;
        if (code == OP_XFORM) {
            let x = rb[a];
            let nc = xform(o, x.xyz);
            let s = kp[o + 12u];
            let t = vec3<f32>(kp[o + 9u], kp[o + 10u], kp[o + 11u]);
            let slack = EPS * (vmax(nc) + vmax(x.xyz) * s + vmax(t));
            rb[d] = vec4<f32>(nc, x.w * s * (1.0 + EPS) + slack);
        } else if (code == OP_GRID) {
            var v = grid_interval(op.z, o, rb[a]);
            if (!(v.x <= v.y)) {
                v = vec2<f32>(-BIG, BIG);
            }
            ri[d] = v;
        } else if (code <= OP_HALF_SPACE) {
            // Exact SDFs are 1-Lipschitz: f(c) ± r, widened for the f32 rounding.
            let x = rb[a];
            let v = prim_value(code, o, x.xyz);
            var ps = 0.0;
            for (var j = 0u; j < prim_params(code); j = j + 1u) {
                ps = ps + abs(kp[o + j]);
            }
            ri[d] = wid(vec2<f32>(v - x.w, v + x.w), 1.0 + vmax(x.xyz) + x.w + abs(v) + ps);
        } else {
            let x = ri[a];
            let y = ri[op.z];
            var v = vec2<f32>(-BIG, BIG);
            switch code {
                case OP_SCALE: { v = iscale(x, kp[o]); }
                case OP_MIN: { v = min(x, y); }
                case OP_MAX: { v = max(x, y); }
                case OP_SMIN: { v = ismin(x, y, kp[o]); }
                case OP_SMAX: {
                    let m = ismin(-x.yx, -y.yx, kp[o]);
                    v = -m.yx;
                }
                case OP_NEG: { v = -x.yx; }
                case OP_SUBC: { v = wid(x - vec2<f32>(kp[o]), amax(x) + abs(kp[o])); }
                case OP_SUB: { v = wid(vec2<f32>(x.x - y.y, x.y - y.x), amax(x) + amax(y)); }
                case OP_SHELLC: {
                    let s = wid(x + vec2<f32>(kp[o]), amax(x) + abs(kp[o]));
                    let ab = iabs(s);
                    v = wid(ab - vec2<f32>(kp[o + 1u]), amax(ab) + abs(kp[o + 1u]));
                }
                case OP_SHELL: {
                    let ts = iscale(y, kp[o]);
                    let s = wid(x + ts, amax(x) + amax(ts));
                    let ab = iabs(s);
                    let half = iscale(y, 0.5);
                    v = wid(vec2<f32>(ab.x - half.y, ab.y - half.x), amax(ab) + amax(half));
                }
                case OP_RAMP: {
                    let y0 = ramp(o, x.x);
                    let y1 = ramp(o, x.y);
                    v = wid(vec2<f32>(min(y0, y1), max(y0, y1)), abs(kp[o + 2u]) + abs(kp[o + 3u]));
                }
                default: {}
            }
            // NaN or reversed: unknown.
            if (!(v.x <= v.y)) {
                v = vec2<f32>(-BIG, BIG);
            }
            ri[d] = v;
        }
    }
    return ri[prm.out_reg];
}

// ── entry points ───────────────────────────────────────────────────────────────────────

// Box `i`: cells `inp[2i].xyz .. inp[2i + 1].xyz` (i32, inclusive-exclusive).
@compute @workgroup_size(WG)
fn classify(@builtin(global_invocation_id) gid: vec3<u32>,
            @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.count) {
        return;
    }
    let lo = vec3<f32>(bitcast<vec3<i32>>(inp[2u * i].xyz));
    let hi = vec3<f32>(bitcast<vec3<i32>>(inp[2u * i + 1u].xyz));
    let c = prm.origin + (0.5 * prm.h) * (lo + hi);
    // The f32 centre is off by a few ulp of the coordinates: grow the radius by that.
    let r = 0.5 * prm.h * length(hi - lo) * (1.0 + EPS)
        + EPS * (1.0 + vmax(c) + vmax(prm.origin) + prm.h * vmax(hi));
    let iv = run_interval(c, r);
    var cls = 2u;
    if (iv.x > prm.band) {
        cls = 0u;
    } else if (iv.y < -prm.band) {
        cls = 1u;
    }
    outp[i] = cls;
}

// Word `t` of the output: brick `t / 365` (min cell `inp[brick].xyz`), samples `2w`, `2w + 1`
// with `w = t % 365` (sample `s` at local `(s % 9, s / 9 % 9, s / 81)`).
@compute @workgroup_size(WG)
fn sample_bricks(@builtin(global_invocation_id) gid: vec3<u32>,
                 @builtin(num_workgroups) nwg: vec3<u32>) {
    let t = amg_linear_id(gid, nwg);
    if (t >= prm.count) {
        return;
    }
    let brick = t / 365u;
    let w = t - brick * 365u;
    let base = bitcast<vec3<i32>>(inp[brick].xyz);
    var v = vec2<f32>(0.0);
    for (var j = 0u; j < 2u; j = j + 1u) {
        let s = 2u * w + j;
        if (s < 729u) {
            let l = vec3<u32>(s % 9u, (s / 9u) % 9u, s / 81u);
            let p = prm.origin + vec3<f32>(base + vec3<i32>(l)) * prm.h;
            v[j] = clamp(run_value(p) * prm.inv_h, -prm.clamp_v, prm.clamp_v);
        }
    }
    outp[t] = pack2x16float(v);
}

// Point `i`: `inp[i].xyz` as f32 bits (rebased).
@compute @workgroup_size(WG)
fn eval_points(@builtin(global_invocation_id) gid: vec3<u32>,
               @builtin(num_workgroups) nwg: vec3<u32>) {
    let i = amg_linear_id(gid, nwg);
    if (i >= prm.count) {
        return;
    }
    outp[i] = bitcast<u32>(run_value(bitcast<vec3<f32>>(inp[i].xyz)));
}
