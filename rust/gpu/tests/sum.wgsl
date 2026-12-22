struct Parameters {
    count: f32,
    scale: f32,
}

@group(0) @binding(0) var<storage, read> values: array<f32>;
@group(0) @binding(1) var<storage, read_write> sums: array<f32>;
@group(0) @binding(2) var<uniform> params: Parameters;

// One invocation adds each block of 256 values.
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    if (id.x >= arrayLength(&sums)) {
        return;
    }
    let end = min(256u * (id.x + 1u), u32(params.count));
    var sum = 0.0;
    for (var i = 256u * id.x; i < end; i++) {
        sum += params.scale * values[i];
    }
    sums[id.x] = sum;
}
