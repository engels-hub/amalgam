// IMP-05: copies the ray-march buffers into the S10 external layer textures (Rgba16Float
// premultiplied colour, R32Float reversed-Z depth, 0 = empty).

struct Size {
    size: vec4<u32>,
}

@group(0) @binding(0) var<uniform> sz: Size;
@group(0) @binding(1) var<storage, read> in_depth: array<f32>;
@group(0) @binding(2) var<storage, read> in_color: array<vec2<u32>>;
@group(0) @binding(3) var out_color: texture_storage_2d<rgba16float, write>;
@group(0) @binding(4) var out_depth: texture_storage_2d<r32float, write>;

@compute @workgroup_size(8, 8, 1)
fn resolve(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= sz.size.x || gid.y >= sz.size.y) {
        return;
    }
    let pix = gid.y * sz.size.x + gid.x;
    var depth = in_depth[pix];
    var color = vec4<f32>(0.0);
    if (depth > 0.0) {
        let c = in_color[pix];
        color = vec4<f32>(unpack2x16float(c.x), unpack2x16float(c.y));
    } else {
        depth = 0.0;
    }
    let px = vec2<i32>(gid.xy);
    textureStore(out_color, px, color);
    textureStore(out_depth, px, vec4<f32>(depth, 0.0, 0.0, 0.0));
}
