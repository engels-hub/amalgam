// Ground grid (RND-17, `ground_grid.rs`): a full-screen pass into the final image after the
// final copy and before the overlays. Each pixel's ray is intersected with the plane z = 0 and
// tested against the scene depth target (`SCENE_DEPTH_TEXTURE`: `texture_depth_2d` or
// `texture_depth_multisampled_2d`, sample 0). No pick stage: the grid is never picked.

struct GroundGrid {
    // The eye in plane coordinates (u, v relative to a snapped offset, height); w = 1 if ortho.
    eye: vec4<f32>,
    // Half view width / height along the camera right / up (at depth 1 in perspective).
    right: vec4<f32>,
    up: vec4<f32>,
    forward: vec4<f32>,
    // Linear RGB; a = strength of the major lines.
    color: vec4<f32>,
    // x = minor spacing mm, y = level blend, z / w = distance fade start and end mm.
    levels: vec4<f32>,
    // xy = middle of the fade, zw = view size px.
    center_size: vec4<f32>,
    // x = near, y = far (orthographic).
    depth: vec4<f32>,
}

@group(0) @binding(0) var<uniform> grid: GroundGrid;
@group(1) @binding(0) var scene_depth: SCENE_DEPTH_TEXTURE;

// Strength of the minor lines relative to the major ones.
const MINOR_ALPHA: f32 = 0.45;
// Part of a level (`levels.y` from 0) over which the lines change to the next level.
const LEVEL_FADE: f32 = 0.3;
// Lines closer than this on screen are gone; from FULL on they have their level's strength.
const DENSE_GONE_PX: f32 = 2.0;
const DENSE_FULL_PX: f32 = 5.0;
// Cosine of the angle between the view ray and the plane normal: fade from gone to full.
const GRAZING_GONE: f32 = 0.02;
const GRAZING_FULL: f32 = 0.25;

@vertex
fn vs_ground_grid(@builtin(vertex_index) vertex: u32) -> @builtin(position) vec4<f32> {
    let uv = vec2<f32>(f32((vertex << 1u) & 2u), f32(vertex & 2u));
    return vec4<f32>(uv * 2.0 - 1.0, 0.0, 1.0);
}

// Coverage of the lines `spacing` apart (both families) at plane point `p`, where one pixel
// spans `g` mm across the u lines and the v lines.
fn line_coverage(p: vec2<f32>, g: vec2<f32>, spacing: f32) -> f32 {
    // Distance in pixels to the nearest line of each family.
    let d = abs(fract(p / spacing + vec2<f32>(0.5)) - vec2<f32>(0.5)) * spacing / g;
    let line = clamp(vec2<f32>(1.0) - d, vec2<f32>(0.0), vec2<f32>(1.0));
    let sparse = smoothstep(vec2<f32>(DENSE_GONE_PX), vec2<f32>(DENSE_FULL_PX), vec2<f32>(spacing) / g);
    let c = line * sparse;
    return max(c.x, c.y);
}

@fragment
fn fs_ground_grid(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    let size = grid.center_size.zw;
    let ndc = vec2<f32>(frag.x / size.x * 2.0 - 1.0, 1.0 - frag.y / size.y * 2.0);
    let across = ndc.x * grid.right.xyz + ndc.y * grid.up.xyz;
    let ortho = grid.eye.w > 0.5;
    var origin = grid.eye.xyz;
    var dir = grid.forward.xyz;
    if ortho {
        origin += across;
    } else {
        dir += across;
    }
    // View distance of the hit (`dir` advances 1 mm along the view axis per unit).
    let t = -origin.z / dir.z;
    let p = origin.xy + t * dir.xy;
    // Derivatives in uniform control flow, before any discard.
    let dx = dpdx(p);
    let dy = dpdy(p);
    let dt = fwidth(t);
    // Parallel to the plane, or (perspective) behind the eye.
    if !(abs(dir.z) > 1e-7) || (!ortho && !(t > 0.0)) {
        discard;
    }

    let d = textureLoad(scene_depth, vec2<i32>(frag.xy), 0);
    if d > 0.0 {
        var scene: f32;
        var step = 0.0;
        if ortho {
            let span = grid.depth.y - grid.depth.x;
            scene = grid.depth.y - d * span;
            step = abs(span) * 2.5e-7;
        } else {
            scene = grid.depth.x / d;
        }
        // Geometry in front of the plane, or on it (one pixel of depth slope), hides the grid.
        if scene <= t + dt + 1e-5 * abs(t) + step {
            discard;
        }
    }

    // Plane mm per pixel across the u lines and across the v lines.
    let g = max(vec2<f32>(length(vec2<f32>(dx.x, dy.x)), length(vec2<f32>(dx.y, dy.y))), vec2<f32>(1e-30));
    // Three line sets: the minor ones leave as the view zooms out, the next turn from major
    // into minor, the coarsest are major.
    let s = grid.levels.x;
    let blend = smoothstep(0.0, LEVEL_FADE, grid.levels.y);
    var coverage = line_coverage(p, g, s) * MINOR_ALPHA * blend;
    coverage = max(coverage, line_coverage(p, g, 10.0 * s) * mix(MINOR_ALPHA, 1.0, blend));
    coverage = max(coverage, line_coverage(p, g, 100.0 * s));

    let far = 1.0 - smoothstep(grid.levels.z, grid.levels.w, distance(p, grid.center_size.xy));
    let facing = smoothstep(GRAZING_GONE, GRAZING_FULL, abs(dir.z) / length(dir));
    let alpha = grid.color.a * coverage * far * facing;
    if !(alpha > 0.002) {
        discard;
    }
    return vec4<f32>(grid.color.rgb, alpha);
}
