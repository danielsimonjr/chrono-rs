// Generated from rust/gpu/shaders/matrix.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// Products of compact Chrono Mat32 records. Use arrays of scalars, since an
// array of vec3 would introduce a fourth lane. Each entry point handles one
// record per invocation: a holds 6 floats, b holds 2 or 6 and out 3 or 6.
@group(0) @binding(0) var<storage, read> a: array<f32>;
@group(0) @binding(1) var<storage, read> b: array<f32>;
@group(0) @binding(2) var<storage, read_write> out: array<f32>;

// Two columns of a 3 by 2 matrix, or the entries 11, 21, 31 and 22, 32, 33
// of a symmetric 3 by 3 matrix.
struct Pair {
    first: vec3f,
    second: vec3f,
}

fn left(i: u32) -> Pair {
    let j = 6 * i;
    return Pair(vec3f(a[j], a[j + 1], a[j + 2]), vec3f(a[j + 3], a[j + 4], a[j + 5]));
}

fn right(i: u32) -> Pair {
    let j = 6 * i;
    return Pair(vec3f(b[j], b[j + 1], b[j + 2]), vec3f(b[j + 3], b[j + 4], b[j + 5]));
}

fn symmetric(p: Pair) -> mat3x3f {
    return mat3x3f(p.first, vec3f(p.first.y, p.second.xy), vec3f(p.first.z, p.second.yz));
}

fn store3(j: u32, v: vec3f) {
    out[j] = v.x;
    out[j + 1] = v.y;
    out[j + 2] = v.z;
}

// The lower triangle 11, 21, 22 of the 2 by 2 product of two pairs of columns.
fn lower(i: u32, p: Pair, q: Pair) {
    store3(3 * i, vec3f(dot(p.first, q.first), dot(p.second, q.first), dot(p.second, q.second)));
}

@compute @workgroup_size(64)
fn multiplyVector(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if (6 * i >= arrayLength(&a)) { return; }
    let m = left(i);
    store3(3 * i, m.first * b[2 * i] + m.second * b[2 * i + 1]);
}

@compute @workgroup_size(64)
fn symmetricMultiply(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if (6 * i >= arrayLength(&a)) { return; }
    let s = symmetric(left(i));
    let m = right(i);
    store3(6 * i, s * m.first);
    store3(6 * i + 3, s * m.second);
}

@compute @workgroup_size(64)
fn transposeProduct(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if (6 * i >= arrayLength(&a)) { return; }
    lower(i, left(i), right(i));
}

@compute @workgroup_size(64)
fn conjugate(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if (6 * i >= arrayLength(&a)) { return; }
    let m = left(i);
    let s = symmetric(right(i));
    lower(i, Pair(s * m.first, s * m.second), m);
}
`;
