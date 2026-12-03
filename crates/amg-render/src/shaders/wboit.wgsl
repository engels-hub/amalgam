// WBOIT composite (RND-05, design note §9; McGuire & Bavoil, JCGT 2013).
//
// A fullscreen triangle over the colour target before the MSAA resolve, shaded per sample
// (`sample_index`), so every sample gets the average colour of its own translucent layers:
//   rgb = accum.rgb / accum.a      (the weighted average of the layers' colours)
//   α   = 1 − reveal               (the product of their transparencies, exact)
// blended `rgb·α + dst·(1 − α)`. Samples no translucent fragment touched keep `reveal` = 1 and
// are discarded, so they stay bit-identical. The pipeline declares the normal target (write
// mask empty) and a depth attachment (test Always, no write) so the edges of translucent
// instances can be drawn in the same pass.
//
// ACCUM_TEXTURE / REVEAL_TEXTURE are replaced by `texture_2d<f32>` or
// `texture_multisampled_2d<f32>`; at one sample `sample_index` is 0 and loads mip level 0.

@group(0) @binding(0) var accum_tex: ACCUM_TEXTURE;
@group(0) @binding(1) var reveal_tex: REVEAL_TEXTURE;

@vertex
fn vs_composite(@builtin(vertex_index) index: u32) -> @builtin(position) vec4<f32> {
    let uv = vec2<f32>(f32((index << 1u) & 2u), f32(index & 2u));
    return vec4<f32>(uv * 2.0 - 1.0, 0.0, 1.0);
}

struct CompositeOut {
    @location(0) color: vec4<f32>,
    @location(1) normal: vec2<f32>,
}

@fragment
fn fs_composite(
    @builtin(position) pos: vec4<f32>,
    @builtin(sample_index) sample: u32,
) -> CompositeOut {
    let p = vec2<i32>(pos.xy);
    let reveal = textureLoad(reveal_tex, p, sample).r;
    if reveal >= 1.0 {
        discard;
    }
    let accum = textureLoad(accum_tex, p, sample);
    // Half-float overflow (thousands of layers) would give inf / inf: keep the colour finite.
    let sum = clamp(accum, vec4<f32>(0.0), vec4<f32>(65000.0));
    var out: CompositeOut;
    out.color = vec4<f32>(sum.rgb / max(sum.a, 1e-5), 1.0 - reveal);
    out.normal = vec2<f32>(0.0);
    return out;
}
