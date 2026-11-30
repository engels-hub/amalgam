// MESH-11 wall thickness: per vertex, a cone of inward rays through the MESH-03 BVH.
// The CPU twin is `thickness::cpu_vertex` (same rays, same filters); positions are rebased to
// the mesh bounds centre so f32 keeps sub-micrometre resolution on parts of usual size.

struct Node {
    mn: vec3<f32>,
    // Inner node: index of the right child (the left child is the next node).
    // Leaf: first slot in `prims`.
    a: u32,
    mx: vec3<f32>,
    // 0 for an inner node, else the number of primitives of the leaf.
    count: u32,
};

struct Params {
    first: u32,
    count: u32,
    rays: u32,
    _pad0: u32,
    // +1 for outward faces, -1 for an inverted mesh.
    orient: f32,
    t_min: f32,
    t_max: f32,
    cos_a: f32,
    sin_a: f32,
    _pad1: f32,
    _pad2: f32,
    _pad3: f32,
};

@group(0) @binding(0) var<storage, read> nodes: array<Node>;
@group(0) @binding(1) var<storage, read> prims: array<u32>;
@group(0) @binding(2) var<storage, read> verts: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> tris: array<u32>;
@group(0) @binding(4) var<storage, read> normals: array<vec4<f32>>;
@group(0) @binding(5) var<storage, read_write> out_t: array<f32>;
@group(0) @binding(6) var<uniform> P: Params;

const STACK: u32 = 64u;
const TAU: f32 = 6.283185307179586;
// The Ize (2013) slab padding for f32.
const SLAB_PAD: f32 = 1.0000004;

fn inv_comp(x: f32) -> f32 {
    return select(1.0 / x, 3.0e38, x == 0.0);
}

// Entry distance of the ray into the box within [0, t_max], or -1.
fn slab(mn: vec3<f32>, mx: vec3<f32>, o: vec3<f32>, inv: vec3<f32>, t_max: f32) -> f32 {
    let ta = (mn - o) * inv;
    let tb = (mx - o) * inv;
    let near = min(ta, tb);
    let far = max(ta, tb) * SLAB_PAD;
    let t0 = max(max(near.x, near.y), max(near.z, 0.0));
    let t1 = min(min(far.x, far.y), min(far.z, t_max));
    return select(-1.0, t0, t0 <= t1);
}

struct RayPre {
    o: vec3<f32>,
    kx: u32,
    ky: u32,
    kz: u32,
    s: vec3<f32>,
};

// Woop, Benthin & Wald (2013) watertight ray/triangle set-up (as `spatial::tri::RayPre`).
fn ray_pre(o: vec3<f32>, d: vec3<f32>) -> RayPre {
    let a = abs(d);
    var kz = 2u;
    if (a.x >= a.y && a.x >= a.z) {
        kz = 0u;
    } else if (a.y >= a.z) {
        kz = 1u;
    }
    var kx = (kz + 1u) % 3u;
    var ky = (kx + 1u) % 3u;
    if (d[kz] < 0.0) {
        let t = kx;
        kx = ky;
        ky = t;
    }
    let sz = 1.0 / d[kz];
    return RayPre(o, kx, ky, kz, vec3<f32>(d[kx] * sz, d[ky] * sz, sz));
}

// t of the hit, or -1.
fn hit(r: RayPre, a: vec3<f32>, b: vec3<f32>, c: vec3<f32>) -> f32 {
    let pa = a - r.o;
    let pb = b - r.o;
    let pc = c - r.o;
    let ax = pa[r.kx] - r.s.x * pa[r.kz];
    let ay = pa[r.ky] - r.s.y * pa[r.kz];
    let bx = pb[r.kx] - r.s.x * pb[r.kz];
    let by = pb[r.ky] - r.s.y * pb[r.kz];
    let cx = pc[r.kx] - r.s.x * pc[r.kz];
    let cy = pc[r.ky] - r.s.y * pc[r.kz];
    let u = cx * by - cy * bx;
    let v = ax * cy - ay * cx;
    let w = bx * ay - by * ax;
    if ((u < 0.0 || v < 0.0 || w < 0.0) && (u > 0.0 || v > 0.0 || w > 0.0)) {
        return -1.0;
    }
    let det = u + v + w;
    if (det == 0.0) {
        return -1.0;
    }
    let t = (u * r.s.z * pa[r.kz] + v * r.s.z * pb[r.kz] + w * r.s.z * pc[r.kz]) / det;
    return select(-1.0, t, t >= 0.0);
}

// Nearest accepted hit with t_min < t <= t_max, or -1. Accepted: the face does not use vertex
// `v` (1-ring) and is seen from inside the solid (`orient · n_face · d > 0`).
fn trace(o: vec3<f32>, d: vec3<f32>, v: u32, t_max: f32) -> f32 {
    let r = ray_pre(o, d);
    let inv = vec3<f32>(inv_comp(d.x), inv_comp(d.y), inv_comp(d.z));
    var best = t_max;
    var found = false;
    var stack: array<u32, 64>;
    var sp = 1u;
    stack[0] = 0u;
    while (sp > 0u) {
        sp = sp - 1u;
        let i = stack[sp];
        let n = nodes[i];
        if (slab(n.mn, n.mx, o, inv, best) < 0.0) {
            continue;
        }
        if (n.count != 0u) {
            for (var k = 0u; k < n.count; k = k + 1u) {
                let f = prims[n.a + k];
                let i0 = tris[3u * f];
                let i1 = tris[3u * f + 1u];
                let i2 = tris[3u * f + 2u];
                if (i0 == v || i1 == v || i2 == v) {
                    continue;
                }
                let a = verts[i0].xyz;
                let b = verts[i1].xyz;
                let c = verts[i2].xyz;
                let t = hit(r, a, b, c);
                if (t > P.t_min && t < best) {
                    let fnorm = cross(b - a, c - a);
                    if (P.orient * dot(fnorm, d) > 0.0) {
                        best = t;
                        found = true;
                    }
                }
            }
        } else {
            let l = i + 1u;
            let rr = n.a;
            let nl = nodes[l];
            let nr = nodes[rr];
            let tl = slab(nl.mn, nl.mx, o, inv, best);
            let tr = slab(nr.mn, nr.mx, o, inv, best);
            if (tl >= 0.0 && tr >= 0.0) {
                if (sp + 2u <= STACK) {
                    // The farther child first, so the nearer pops first.
                    if (tl <= tr) {
                        stack[sp] = rr;
                        stack[sp + 1u] = l;
                    } else {
                        stack[sp] = l;
                        stack[sp + 1u] = rr;
                    }
                    sp = sp + 2u;
                }
            } else if (tl >= 0.0) {
                if (sp < STACK) {
                    stack[sp] = l;
                    sp = sp + 1u;
                }
            } else if (tr >= 0.0) {
                if (sp < STACK) {
                    stack[sp] = rr;
                    sp = sp + 1u;
                }
            }
        }
    }
    return select(-1.0, best, found);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let j = gid.x;
    if (j >= P.count) {
        return;
    }
    let v = P.first + j;
    let n = normals[v].xyz;
    if (dot(n, n) < 0.25) {
        out_t[j] = -1.0;
        return;
    }
    let o = verts[v].xyz;
    let d0 = -n;
    // Duff et al. (2017) branchless orthonormal basis around d0.
    let sgn = select(-1.0, 1.0, d0.z >= 0.0);
    let ea = -1.0 / (sgn + d0.z);
    let eb = d0.x * d0.y * ea;
    let u = vec3<f32>(1.0 + sgn * d0.x * d0.x * ea, sgn * eb, -sgn * d0.x);
    let w = vec3<f32>(eb, sgn + d0.y * d0.y * ea, -d0.y);
    var best = P.t_max;
    var found = false;
    let ring = max(P.rays, 1u) - 1u;
    for (var k = 0u; k <= ring; k = k + 1u) {
        var d = d0;
        if (k > 0u) {
            let phi = TAU * f32(k - 1u) / f32(ring);
            d = normalize(P.cos_a * d0 + P.sin_a * (cos(phi) * u + sin(phi) * w));
        }
        let t = trace(o, d, v, best);
        if (t >= 0.0) {
            best = t;
            found = true;
        }
    }
    out_t[j] = select(-1.0, best, found);
}
