// IMP-05 viewport ray-march preview (S08 design note §8; S10 note §14 external layer).
//
// One thread per pixel and one dispatch per volume. The brick grid of `brick_grid_wgsl` is
// prepended (group 0, bindings 4..7: meta, root, tiles, data; F16Packed, values d / h in cells).
//
// Per pixel: the ray of the view (`inv_view_proj_rte`, relative to the eye) goes into the
// volume's index space (`A · p + t`, built in f64 on the CPU every frame), clips to the grid
// box, and walks the 8³-cell bricks with a 3D DDA (Amanatides–Woo). Pruned outside bricks are
// skipped, a pruned inside brick is a hit at its entry, and a stored brick is sphere traced on
// the trilinear samples with the brick's own Lipschitz bound (`brick_l`, from the data), then
// bisected and refined by one secant step. Normals are central differences of the grid; the
// shading copies S10's lights (constants in `amg_implicit::preview`, checked against
// `amg_render::shade_reference` by an amg-ui test). The output is the reversed-Z NDC depth of
// this view's projection and premultiplied linear colour; a later volume only writes where it
// is nearer.

struct Camera {
    view_rte: mat4x4<f32>,
    proj: mat4x4<f32>,
    inv_view_proj_rte: mat4x4<f32>,
    eye_hi: vec4<f32>,
    eye_lo: vec4<f32>,
    size_px: vec2<f32>,
    pixel_size_at_1mm: f32,
    ortho: u32,
}

struct Vol {
    // Columns of the linear part of index_from_rte (xyz; w unused).
    a0: vec4<f32>,
    a1: vec4<f32>,
    a2: vec4<f32>,
    // xyz: translation of index_from_rte; w: unused.
    t: vec4<f32>,
    // xyz: cells per axis; w: stored clamp (cells).
    dims: vec4<f32>,
    // Linear base colour and opacity.
    color: vec4<f32>,
    // metallic, roughness, smallest step (cells), unused.
    mat: vec4<f32>,
    // size_px.x, size_px.y, lighting (0 studio, 1 matcap, 2 flat), first volume (1: overwrite).
    misc: vec4<u32>,
}

@group(0) @binding(0) var<uniform> cam: Camera;
@group(0) @binding(1) var<uniform> vol: Vol;
@group(0) @binding(2) var<storage, read_write> out_depth: array<f32>;
@group(0) @binding(3) var<storage, read_write> out_color: array<vec2<u32>>;
@group(0) @binding(8) var<storage, read> brick_l: array<f32>;

const PI: f32 = 3.14159265358979;
const MAX_BRICKS: u32 = 1024u;
const MAX_STEPS: u32 = 1024u;
const BISECT: u32 = 6u;

fn to_index(p: vec3<f32>) -> vec3<f32> {
    return vol.a0.xyz * p.x + vol.a1.xyz * p.y + vol.a2.xyz * p.z + vol.t.xyz;
}

fn to_index_dir(d: vec3<f32>) -> vec3<f32> {
    return vol.a0.xyz * d.x + vol.a1.xyz * d.y + vol.a2.xyz * d.z;
}

fn field(p: vec3<f32>) -> f32 {
    return bg_trilinear(p);
}

struct Hit {
    t: f32,
    // Index-space gradient direction (not normalised); zero = use `face`.
    g: vec3<f32>,
    face: vec3<f32>,
    hit: bool,
}

fn grid_gradient(p: vec3<f32>) -> vec3<f32> {
    let e = 0.5;
    return vec3<f32>(
        field(p + vec3<f32>(e, 0.0, 0.0)) - field(p - vec3<f32>(e, 0.0, 0.0)),
        field(p + vec3<f32>(0.0, e, 0.0)) - field(p - vec3<f32>(0.0, e, 0.0)),
        field(p + vec3<f32>(0.0, 0.0, e)) - field(p - vec3<f32>(0.0, 0.0, e)));
}

fn safe_inv(d: vec3<f32>) -> vec3<f32> {
    let tiny = vec3<f32>(1e-20);
    let s = select(vec3<f32>(-1.0), vec3<f32>(1.0), d >= vec3<f32>(0.0));
    let dd = select(d, s * tiny, abs(d) < tiny);
    return 1.0 / dd;
}

// Root between t_lo (f > 0) and t_hi (f <= 0): bisection, then one secant step.
fn refine(o: vec3<f32>, d: vec3<f32>, t_lo_in: f32, t_hi_in: f32, f_lo_in: f32, f_hi_in: f32) -> f32 {
    var t_lo = t_lo_in;
    var t_hi = t_hi_in;
    var f_lo = f_lo_in;
    var f_hi = f_hi_in;
    for (var i = 0u; i < BISECT; i++) {
        let tm = 0.5 * (t_lo + t_hi);
        let fm = field(o + d * tm);
        if (fm > 0.0) {
            t_lo = tm;
            f_lo = fm;
        } else {
            t_hi = tm;
            f_hi = fm;
        }
    }
    let den = f_lo - f_hi;
    if (den > 1e-12) {
        return t_lo + (t_hi - t_lo) * (f_lo / den);
    }
    return t_hi;
}

// Ray `o + t d` (index space; t in mm along the unit RTE ray) against the volume.
fn trace(o: vec3<f32>, d: vec3<f32>) -> Hit {
    var h: Hit;
    h.hit = false;
    h.g = vec3<f32>(0.0);
    h.face = vec3<f32>(0.0);
    let dims = vol.dims.xyz;
    let inv = safe_inv(d);
    let ta = (vec3<f32>(0.0) - o) * inv;
    let tb = (dims - o) * inv;
    let tmin3 = min(ta, tb);
    let tmax3 = max(ta, tb);
    var t = max(max(max(tmin3.x, tmin3.y), tmin3.z), 0.0);
    let t1 = min(min(tmax3.x, tmax3.y), tmax3.z);
    if (!(t < t1)) {
        return h;
    }
    // Entry face of the box (for a hit on a pruned inside brick at the boundary).
    var face = vec3<f32>(0.0);
    if (t > 0.0) {
        if (tmin3.x >= tmin3.y && tmin3.x >= tmin3.z) {
            face = vec3<f32>(-sign(d.x), 0.0, 0.0);
        } else if (tmin3.y >= tmin3.z) {
            face = vec3<f32>(0.0, -sign(d.y), 0.0);
        } else {
            face = vec3<f32>(0.0, 0.0, -sign(d.z));
        }
    }
    let dlen = length(d);
    let min_dt = vol.mat.z / dlen;
    let p0 = clamp(o + d * t, vec3<f32>(0.0), dims - vec3<f32>(1e-3));
    let nb = vec3<i32>(dims) / 8;
    var brick = clamp(vec3<i32>(floor(p0 / 8.0)), vec3<i32>(0), nb - vec3<i32>(1));
    let pos = d >= vec3<f32>(0.0);
    let stepv = select(vec3<i32>(-1), vec3<i32>(1), pos);
    let tdelta = abs(8.0 * inv);
    var tmax = (vec3<f32>(brick + select(vec3<i32>(0), vec3<i32>(1), pos)) * 8.0 - o) * inv;
    var steps = 0u;
    for (var b = 0u; b < MAX_BRICKS; b++) {
        let t_exit = min(min(min(tmax.x, tmax.y), tmax.z), t1);
        let code = bg_slot(brick);
        if (code == BG_FILL1) {
            h.hit = true;
            h.t = t;
            h.face = face;
            return h;
        }
        if (code != BG_FILL0) {
            let l = max(brick_l[code], 1e-3);
            var f0 = field(o + d * t);
            if (f0 <= 0.0) {
                h.hit = true;
                h.t = t;
                h.face = face;
                h.g = grid_gradient(o + d * t);
                return h;
            }
            loop {
                if (t >= t_exit || steps >= MAX_STEPS) {
                    break;
                }
                steps += 1u;
                let dt = max(f0 / (l * dlen), min_dt);
                let tn = min(t + dt, t_exit);
                let f1 = field(o + d * tn);
                if (f1 <= 0.0) {
                    let th = refine(o, d, t, tn, f0, f1);
                    h.hit = true;
                    h.t = th;
                    h.g = grid_gradient(o + d * th);
                    h.face = face;
                    return h;
                }
                t = tn;
                f0 = f1;
            }
        }
        if (t_exit >= t1 || steps >= MAX_STEPS) {
            break;
        }
        t = t_exit;
        if (tmax.x <= tmax.y && tmax.x <= tmax.z) {
            brick.x += stepv.x;
            tmax.x += tdelta.x;
            face = vec3<f32>(-f32(stepv.x), 0.0, 0.0);
        } else if (tmax.y <= tmax.z) {
            brick.y += stepv.y;
            tmax.y += tdelta.y;
            face = vec3<f32>(0.0, -f32(stepv.y), 0.0);
        } else {
            brick.z += stepv.z;
            tmax.z += tdelta.z;
            face = vec3<f32>(0.0, 0.0, -f32(stepv.z));
        }
        if (any(brick < vec3<i32>(0)) || any(brick >= nb)) {
            break;
        }
    }
    return h;
}

fn pow5(x: f32) -> f32 {
    let x2 = x * x;
    return x2 * x2 * x;
}

// S10 PBR-lite studio lighting (amg-render `shading.wgsl`, same formulas and constants).
fn shade_studio(n: vec3<f32>, v: vec3<f32>, up: vec3<f32>, base: vec3<f32>, mr: vec2<f32>) -> vec3<f32> {
    let metallic = clamp(mr.x, 0.0, 1.0);
    let r = clamp(mr.y, MIN_ROUGHNESS, 1.0);
    let a = r * r;
    let a2 = a * a;
    let diffuse = base * (1.0 - metallic);
    let f0 = mix(vec3<f32>(0.04), base, metallic);
    let nv = max(dot(n, v), 1e-4);
    let k = a * 0.5;
    let gv = nv / (nv * (1.0 - k) + k);
    var out = vec3<f32>(0.0);
    for (var i = 0u; i < 2u; i++) {
        var l = KEY_DIR;
        var rgb = KEY_RGB;
        if (i == 1u) {
            l = FILL_DIR;
            rgb = FILL_RGB;
        }
        let nl = max(dot(n, l), 0.0);
        let hv = normalize(l + v);
        let nh = max(dot(n, hv), 0.0);
        let vh = max(dot(v, hv), 0.0);
        let fresnel = f0 + (vec3<f32>(1.0) - f0) * pow5(1.0 - vh);
        let dd = nh * nh * (a2 - 1.0) + 1.0;
        let ggx = a2 / (PI * dd * dd);
        let g = gv * (nl / (nl * (1.0 - k) + k));
        let spec = fresnel * (ggx * g / max(4.0 * nl * nv, 1e-4));
        let brdf = diffuse * (vec3<f32>(1.0) - fresnel) / PI + spec;
        out += brdf * rgb * nl;
    }
    let t = 0.5 + 0.5 * dot(n, up);
    let hemi = mix(GROUND_RGB, SKY_RGB, t);
    return out + hemi * (diffuse + f0 * AMBIENT_SPECULAR);
}

fn shade_matcap(n: vec3<f32>, base: vec3<f32>) -> vec3<f32> {
    let wrap = clamp((dot(n, MATCAP_DIR) + 0.35) / 1.35, 0.0, 1.0);
    let h = normalize(MATCAP_DIR + vec3<f32>(0.0, 0.0, 1.0));
    let s = max(dot(n, h), 0.0);
    let s2 = s * s;
    let s4 = s2 * s2;
    let s8 = s4 * s4;
    let s16 = s8 * s8;
    let spec = s16 * s16 * s16 * 0.35;
    let e = 1.0 - clamp(n.z, 0.0, 1.0);
    let rim = e * e * e * 0.18;
    return base * (0.10 + 0.85 * wrap * wrap) + vec3<f32>(spec + rim);
}

fn shade(lighting: u32, n: vec3<f32>, v: vec3<f32>, up: vec3<f32>, base: vec3<f32>, mr: vec2<f32>) -> vec3<f32> {
    if (lighting == 1u) {
        return shade_matcap(n, base);
    }
    if (lighting == 2u) {
        return base * (0.12 + 0.88 * max(dot(n, v), 0.0));
    }
    return shade_studio(n, v, up, base, mr);
}

@compute @workgroup_size(8, 8, 1)
fn march(@builtin(global_invocation_id) gid: vec3<u32>) {
    let size = vol.misc.xy;
    if (gid.x >= size.x || gid.y >= size.y) {
        return;
    }
    let pix = gid.y * size.x + gid.x;
    let first = vol.misc.w != 0u;
    var best = 0.0;
    if (!first) {
        best = out_depth[pix];
    }
    let ndc = vec2<f32>(
        (f32(gid.x) + 0.5) / f32(size.x) * 2.0 - 1.0,
        1.0 - (f32(gid.y) + 0.5) / f32(size.y) * 2.0);
    let pa = cam.inv_view_proj_rte * vec4<f32>(ndc, 1.0, 1.0);
    let pb = cam.inv_view_proj_rte * vec4<f32>(ndc, 0.5, 1.0);
    let ro = pa.xyz / pa.w;
    let rd = normalize(pb.xyz / pb.w - ro);
    let o = to_index(ro);
    let d = to_index_dir(rd);
    let h = trace(o, d);
    var depth = 0.0;
    var color = vec4<f32>(0.0);
    if (h.hit) {
        let p = ro + rd * h.t;
        let clip = cam.proj * (cam.view_rte * vec4<f32>(p, 1.0));
        depth = clip.z / clip.w;
        // Normal: A^T g (index-space gradient to world), then into view space.
        var g = h.g;
        if (dot(g, g) < 1e-12) {
            g = h.face;
        }
        var n_rte = vec3<f32>(dot(vol.a0.xyz, g), dot(vol.a1.xyz, g), dot(vol.a2.xyz, g));
        if (dot(n_rte, n_rte) < 1e-24) {
            n_rte = -rd;
        }
        var n = normalize((cam.view_rte * vec4<f32>(n_rte, 0.0)).xyz);
        let pv = (cam.view_rte * vec4<f32>(p, 1.0)).xyz;
        var v = vec3<f32>(0.0, 0.0, 1.0);
        if (cam.ortho == 0u) {
            v = normalize(-pv);
        }
        if (dot(n, v) < 0.0) {
            n = -n;
        }
        let up = normalize((cam.view_rte * vec4<f32>(0.0, 0.0, 1.0, 0.0)).xyz);
        let rgb = shade(vol.misc.z, n, v, up, vol.color.rgb, vol.mat.xy);
        let a = vol.color.a;
        color = vec4<f32>(rgb * a, a);
    }
    if (first || (h.hit && depth > best)) {
        out_depth[pix] = depth;
        out_color[pix] = vec2<u32>(pack2x16float(color.rg), pack2x16float(color.ba));
    }
}
