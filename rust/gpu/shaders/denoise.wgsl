// One pass of the edge-avoiding à-trous filter of chrono_rs::camera::Denoiser.
// The weight of a neighbour is the B3 spline in each direction times
// exp(-|Δcolor|² c - |Δalbedo|² a - |Δnormal|² n), with c, a and n the inverse
// squares of the sigmas of the pass.

struct Step {
    width: u32,
    height: u32,
    step: u32,
    unused: u32,
    // The inverse squares of the color, albedo and normal sigmas.
    inverse: vec4f,
}

@group(0) @binding(0) var<storage, read> step_of: Step;
// Albedo then normal of each pixel, rows from the bottom.
@group(0) @binding(1) var<storage, read> guide: array<vec4f>;
@group(0) @binding(2) var<storage, read> input: array<vec4f>;
@group(0) @binding(3) var<storage, read_write> output: array<vec4f>;

const TAPS = array<f32, 5>(0.0625, 0.25, 0.375, 0.25, 0.0625);

// A term with an infinite sigma, a factor of 0, is off whatever the difference:
// a difference that overflows f32 would otherwise give 0 * inf.
fn term(v: vec3f, factor: f32) -> f32 {
    if factor == 0.0 { return 0.0; }
    return dot(v, v) * factor;
}

@compute @workgroup_size(64)
fn atrous(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i >= step_of.width * step_of.height { return; }
    let x = i32(i % step_of.width);
    let y = i32(i / step_of.width);
    let step = i32(step_of.step);
    let color = input[i].xyz;
    let albedo = guide[2u * i].xyz;
    let normal = guide[2u * i + 1u].xyz;
    var taps = TAPS;
    var sum = vec3f(0.0);
    var total = 0.0;
    for (var dy = 0; dy < 5; dy++) {
        let qy = y + (dy - 2) * step;
        if qy < 0 || qy >= i32(step_of.height) { continue; }
        for (var dx = 0; dx < 5; dx++) {
            let qx = x + (dx - 2) * step;
            if qx < 0 || qx >= i32(step_of.width) { continue; }
            let q = u32(qy) * step_of.width + u32(qx);
            let other = input[q].xyz;
            let distance = term(other - color, step_of.inverse.x)
                + term(guide[2u * q].xyz - albedo, step_of.inverse.y)
                + term(guide[2u * q + 1u].xyz - normal, step_of.inverse.z);
            let weight = taps[dx] * taps[dy] * exp(-distance);
            sum += other * weight;
            total += weight;
        }
    }
    output[i] = vec4f(sum / total, 0.0);
}
