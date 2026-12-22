// Generated from rust/gpu/shaders/rays.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// Ray-traced sensors. The f64 form of every function is in rust/src/rays,
// and rust/src/rays/device.rs packs the buffers.
// Reference: src/chrono_sensor/optix/shaders. The hierarchies replace OptiX.

const NONE = 0xffffffffu;
// Larger than the far limit of every ray.
const MISS = 3e38;

struct Params {
    // Rays of the whole image, first ray of this submission, width, samples per beam or pixel.
    rays: u32,
    first: u32,
    width: u32,
    samples: u32,
    height: u32,
    unused: u32,
    // The ignored body plus one, or zero.
    ignore: u32,
    reserved: u32,
    near: f32,
    far: f32,
    // Fraction between the object keys at the start of the exposure, and its change.
    key: vec2f,
    // Path of the sensor from the start, which is the origin of all positions.
    travel: vec4f,
    // Rotations at the start and the end, scalar first.
    rotation: array<vec4f, 2>,
}

// Depth-first order. An inner node has no items. Its children are the next
// node and \`link\`. A leaf holds \`count\` items from \`link\`.
struct Node {
    low: vec3f,
    link: u32,
    high: vec3f,
    count: u32,
}

struct Object {
    // Rows of the local-to-world transform at the two motion keys.
    start: array<vec4f, 3>,
    end: array<vec4f, 3>,
    // Half extents of a box, radius and half height, or the scale of a mesh.
    size: vec4f,
    velocity: vec4f,
    spin: vec4f,
    center: array<vec4f, 2>,
    // 0 sphere, 1 box, 2 cylinder, 3 capsule, 4 mesh
    kind: u32,
    root: u32,
    material: u32,
    body: u32,
}

// Unit normal and texture coordinate u of each vertex, then v of the three vertices.
// The last word holds the material offset, bit 30 for coordinates and bit 31 for normals.
struct Corners {
    normals: array<vec4f, 3>,
    v: vec3f,
    material: u32,
}

struct Material {
    lidar: f32,
    radar: f32,
    label: vec2f,
}

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> nodes: array<Node>;
@group(0) @binding(2) var<storage, read> objects: array<Object>;
@group(0) @binding(3) var<storage, read> triangles: array<array<vec4f, 3>>;
@group(0) @binding(4) var<storage, read> corners: array<Corners>;
@group(0) @binding(5) var<storage, read> materials: array<Material>;
@group(0) @binding(6) var<storage, read> table: array<vec4f>;
@group(0) @binding(7) var<storage, read_write> image: array<f32>;

struct Ray {
    origin: vec3f,
    direction: vec3f,
    // Fraction between the object keys.
    key: f32,
    near: f32,
    far: f32,
}

struct Hit {
    range: f32,
    object: u32,
    face: u32,
    // Weights of the vertices of a face, or the local normal of a primitive.
    data: vec3f,
}

// A ray in the frame of an object. The direction has unit length. \`scale\` is
// its length before the normalization.
struct Local {
    inverse: mat3x3f,
    origin: vec3f,
    direction: vec3f,
    scale: f32,
}

struct Slabs {
    low: vec3f,
    high: vec3f,
    inverse: vec3f,
    near: f32,
}

fn to_local(o: u32, ray: Ray) -> Local {
    let start = objects[o].start;
    let end = objects[o].end;
    let a = start[0] + (end[0] - start[0]) * ray.key;
    let b = start[1] + (end[1] - start[1]) * ray.key;
    let c = start[2] + (end[2] - start[2]) * ray.key;
    let x = vec3f(a.x, b.x, c.x);
    let y = vec3f(a.y, b.y, c.y);
    let z = vec3f(a.z, b.z, c.z);
    let yz = cross(y, z);
    let determinant = dot(x, yz);
    // The columns are the rows of the inverse.
    let inverse = mat3x3f(yz / determinant, cross(z, x) / determinant, cross(x, y) / determinant);
    let direction = ray.direction * inverse;
    let scale = length(direction);
    let origin = (ray.origin - vec3f(a.w, b.w, c.w)) * inverse;
    return Local(inverse, origin, direction / scale, scale);
}

// The margin covers the rounding of the ray and of the two divisions.
fn slabs(origin: vec3f, direction: vec3f, near: f32, root: u32) -> Slabs {
    let reach = max(abs(nodes[root].low), abs(nodes[root].high));
    let margin = 1e-6 * (abs(origin) + max(reach.x, max(reach.y, reach.z)));
    let parallel = abs(direction) < vec3f(1e-20);
    let inverse = select(1.0 / select(direction, vec3f(1.0), parallel), vec3f(1e20), parallel);
    return Slabs(origin - margin, origin + margin, inverse, near);
}

fn entry(s: Slabs, node: u32, far: f32) -> f32 {
    let a = (nodes[node].low - s.high) * s.inverse;
    let b = (nodes[node].high - s.low) * s.inverse;
    // For a negative direction the padded planes are the far ones of each other.
    let c = (nodes[node].low - s.low) * s.inverse;
    let d = (nodes[node].high - s.high) * s.inverse;
    let first = min(min(a, b), min(c, d));
    let last = max(max(a, b), max(c, d));
    let begin = max(max(first.x, first.y), max(first.z, s.near));
    let end = min(min(last.x, last.y), min(last.z, far));
    return select(MISS, begin, begin <= end);
}

// Project onto the unit ray instead of subtracting large squares. Returns the
// distance to the closest point and half of the chord, or a negative half.
fn chord(center: vec3f, radius: f32, direction: vec3f) -> vec2f {
    let offset = cross(center, direction);
    let half = radius * radius - dot(offset, offset);
    return vec2f(dot(direction, center), select(-1.0, sqrt(max(half, 0.0)), half > 0.0));
}

fn radial(axis: vec3f, center: vec3f, offset: f32) -> vec3f {
    return normalize(axis * offset - cross(axis, cross(center, axis)));
}

// Every shape returns its outward normal and the range, or MISS.
fn sphere(o: vec3f, d: vec3f, radius: f32, near: f32) -> vec4f {
    let c = chord(-o, radius, d);
    if (c.y < 0.0) { return vec4f(0.0, 0.0, 0.0, MISS); }
    let offset = select(c.y, -c.y, c.x - c.y > near);
    return vec4f(radial(d, -o, offset), c.x + offset);
}

fn box(o: vec3f, d: vec3f, half: vec3f, near: f32) -> vec4f {
    var begin = -MISS;
    var end = MISS;
    var enter = vec3f(0.0);
    var leave = vec3f(0.0);
    for (var i = 0u; i < 3u; i++) {
        let v = d[i];
        if (v == 0.0) {
            if (abs(o[i]) > half[i]) { return vec4f(0.0, 0.0, 0.0, MISS); }
            continue;
        }
        let axis = vec3f(vec3u(i) == vec3u(0u, 1u, 2u)) * sign(v);
        let a = (-half[i] - o[i]) / v;
        let b = (half[i] - o[i]) / v;
        if (min(a, b) > begin) {
            begin = min(a, b);
            enter = -axis;
        }
        if (max(a, b) < end) {
            end = max(a, b);
            leave = axis;
        }
    }
    if (begin > end) { return vec4f(0.0, 0.0, 0.0, MISS); }
    if (begin > near) { return vec4f(enter, begin); }
    return vec4f(leave, end);
}

// The wall, then two disks or two hemispheres.
fn cylinder(o: vec3f, d: vec3f, radius: f32, half: f32, round: bool, near: f32) -> vec4f {
    var best = vec4f(0.0, 0.0, 0.0, MISS);
    let speed = length(d.xy);
    if (speed > 0.0) {
        let axis = vec3f(d.xy / speed, 0.0);
        let center = vec3f(-o.xy, 0.0);
        let c = chord(center, radius, axis);
        if (c.y >= 0.0) {
            for (var side = -1.0; side < 2.0; side += 2.0) {
                let range = (c.x + side * c.y) / speed;
                if (range > near && range < best.w && abs(o.z + d.z * range) <= half) {
                    best = vec4f(radial(axis, center, side * c.y), range);
                }
            }
        }
    }
    for (var side = -1.0; side < 2.0; side += 2.0) {
        if (round) {
            let center = vec3f(0.0, 0.0, side * half) - o;
            let c = chord(center, radius, d);
            if (c.y < 0.0) { continue; }
            for (var root = -1.0; root < 2.0; root += 2.0) {
                let range = c.x + root * c.y;
                if (range > near && range < best.w && side * (o.z + d.z * range) >= half) {
                    best = vec4f(radial(d, center, root * c.y), range);
                }
            }
        } else if (d.z != 0.0) {
            let range = (side * half - o.z) / d.z;
            if (range > near && range < best.w && length(o.xy + d.xy * range) <= radius) {
                best = vec4f(0.0, 0.0, side, range);
            }
        }
    }
    return best;
}

fn cyclic(v: vec3f, axis: u32) -> vec3f {
    if (axis == 0u) { return v.yzx; }
    if (axis == 1u) { return v.zxy; }
    return v;
}

// One edge function, and zero inside its rounding error. A ray through an edge
// thus hits at least one of the two faces, whatever the compiler fuses.
fn edge(p: vec2f, q: vec2f) -> f32 {
    let a = p.x * q.y;
    let b = p.y * q.x;
    let value = a - b;
    return select(value, 0.0, abs(value) <= 3e-7 * (abs(a) + abs(b)));
}

// The weights of the vertices and the range, or MISS.
fn triangle(face: u32, o: vec3f, d: vec3f, axis: u32, shear: vec2f) -> vec4f {
    let a = triangles[face][0].xyz;
    let b = triangles[face][1].xyz;
    let c = triangles[face][2].xyz;
    let p = cyclic(a - o, axis);
    let q = cyclic(b - o, axis);
    let r = cyclic(c - o, axis);
    let i = p.xy - shear * p.z;
    let j = q.xy - shear * q.z;
    let k = r.xy - shear * r.z;
    let weights = vec3f(edge(j, k), edge(k, i), edge(i, j));
    let miss = vec4f(0.0, 0.0, 0.0, MISS);
    if (any(weights < vec3f(0.0)) && any(weights > vec3f(0.0))) { return miss; }
    let sum = weights.x + weights.y + weights.z;
    let normal = cross(b - a, c - a);
    let speed = dot(normal, d);
    if (sum == 0.0 || speed == 0.0) { return miss; }
    return vec4f(weights / sum, dot(normal, a - o) / speed);
}

// The nearest face of a mesh.
fn mesh(o: u32, local: Local, far: f32, near: f32) -> Hit {
    let size = objects[o].size.xyz;
    let scaled = local.direction / size;
    let stretch = length(scaled);
    let d = scaled / stretch;
    let origin = local.origin / size;
    let begin = near * stretch;
    let limit = far * stretch;
    var hit = Hit(limit, NONE, 0u, vec3f(0.0));
    let m = abs(d);
    let axis = select(select(2u, 1u, m.y >= m.z), 0u, m.x >= m.y && m.x >= m.z);
    let along = cyclic(d, axis);
    let shear = along.xy / along.z;
    let root = objects[o].root;
    let s = slabs(origin, d, begin, root);
    var stack: array<u32, 24>;
    var ranges: array<f32, 24>;
    var top = 0u;
    var node = root;
    if (entry(s, root, limit) == MISS) { return Hit(MISS, NONE, 0u, vec3f(0.0)); }
    loop {
        let count = nodes[node].count;
        let link = nodes[node].link;
        var next = NONE;
        if (count > 0u) {
            for (var i = 0u; i < count; i++) {
                let found = triangle(link + i, origin, d, axis, shear);
                if (found.w > begin && found.w < hit.range) {
                    hit = Hit(found.w, o, link + i, found.xyz);
                }
            }
        } else {
            let a = entry(s, node + 1u, hit.range);
            let b = entry(s, link, hit.range);
            if (a != MISS || b != MISS) {
                let swap = b < a;
                next = select(node + 1u, link, swap);
                if (max(a, b) != MISS) {
                    stack[top] = select(link, node + 1u, swap);
                    ranges[top] = max(a, b);
                    top++;
                }
            }
        }
        while (next == NONE && top > 0u) {
            top--;
            if (ranges[top] <= hit.range) { next = stack[top]; }
        }
        if (next == NONE) { break; }
        node = next;
    }
    hit.range = select(hit.range / stretch, MISS, hit.object == NONE);
    return hit;
}

// The nearest hit, or any hit when \`first\` is true.
fn search(ray: Ray, first: bool) -> Hit {
    var hit = Hit(ray.far, NONE, 0u, vec3f(0.0));
    let s = slabs(ray.origin, ray.direction, ray.near, 0u);
    var stack: array<u32, 24>;
    var ranges: array<f32, 24>;
    var top = 0u;
    var node = 0u;
    if (entry(s, 0u, ray.far) == MISS) { return hit; }
    loop {
        let count = nodes[node].count;
        let link = nodes[node].link;
        var next = NONE;
        for (var i = 0u; i < count; i++) {
            let o = link + i;
            if (params.ignore != 0u && objects[o].body == params.ignore) { continue; }
            let local = to_local(o, ray);
            let near = ray.near * local.scale;
            let size = objects[o].size;
            var found = Hit(MISS, o, 0u, vec3f(0.0));
            let kind = objects[o].kind;
            if (kind == 4u) {
                found = mesh(o, local, hit.range * local.scale, near);
            } else {
                var shape: vec4f;
                if (kind == 0u) {
                    shape = sphere(local.origin, local.direction, size.x, near);
                } else if (kind == 1u) {
                    shape = box(local.origin, local.direction, size.xyz, near);
                } else {
                    shape = cylinder(local.origin, local.direction, size.x, size.y, kind == 3u, near);
                }
                found.range = shape.w;
                found.data = shape.xyz;
            }
            if (found.range == MISS) { continue; }
            found.range /= local.scale;
            if (found.range > ray.near && found.range < hit.range) {
                hit = found;
                if (first) { return hit; }
            }
        }
        // An empty scene has one leaf without items and without a link.
        if (count == 0u && link != 0u) {
            let a = entry(s, node + 1u, hit.range);
            let b = entry(s, link, hit.range);
            if (a != MISS || b != MISS) {
                let swap = b < a;
                next = select(node + 1u, link, swap);
                if (max(a, b) != MISS) {
                    stack[top] = select(link, node + 1u, swap);
                    ranges[top] = max(a, b);
                    top++;
                }
            }
        }
        while (next == NONE && top > 0u) {
            top--;
            if (ranges[top] <= hit.range) { next = stack[top]; }
        }
        if (next == NONE) { break; }
        node = next;
    }
    return hit;
}

struct Surface {
    normal: vec3f,
    material: u32,
}

fn surface(ray: Ray, hit: Hit) -> Surface {
    let o = hit.object;
    let local = to_local(o, ray);
    var normal = hit.data;
    var material = objects[o].material;
    if (objects[o].kind == 4u) {
        let word = corners[hit.face].material;
        let a = triangles[hit.face][0].xyz;
        normal = cross(triangles[hit.face][1].xyz - a, triangles[hit.face][2].xyz - a);
        if ((word >> 31u) == 1u) {
            let n = corners[hit.face].normals;
            let smooth_normal = n[0].xyz * hit.data.x + n[1].xyz * hit.data.y + n[2].xyz * hit.data.z;
            if (length(smooth_normal) > 1e-6) { normal = smooth_normal; }
        }
        // Scale first: the cross product of a small face can underflow.
        normal = normal / max(abs(normal.x), max(abs(normal.y), abs(normal.z)));
        normal = normal / objects[o].size.xyz;
        material += word & 0x3fffffffu;
    }
    return Surface(normalize(local.inverse * normal), material);
}

fn rotate(q: vec4f, v: vec3f) -> vec3f {
    let t = 2.0 * cross(q.yzw, v);
    return v + q.x * t + cross(q.yzw, t);
}

// The ray of a direction in the sensor frame at a fraction of the exposure.
fn emit(u: f32, direction: vec3f) -> Ray {
    let q = normalize(params.rotation[0] + (params.rotation[1] - params.rotation[0]) * u);
    let key = clamp(params.key.x + u * params.key.y, 0.0, 1.0);
    return Ray(params.travel.xyz * u, normalize(rotate(q, direction)), key, params.near, params.far);
}

// The table holds the cosine and sine of the azimuth of each column, the same
// for the elevation of each row, then both for each sample of a beam.
fn beam(column: u32, row: u32, sample: u32) -> vec3f {
    let a = table[column].xy;
    let e = table[params.width + row].xy;
    let s = table[params.width + params.height + sample];
    let azimuth = vec2f(a.x * s.x - a.y * s.y, a.y * s.x + a.x * s.y);
    let elevation = vec2f(e.x * s.z - e.y * s.w, e.y * s.z + e.x * s.w);
    return vec3f(elevation.x * azimuth, elevation.y);
}

// Range, intensity and body plus one of each beam sample.
@compute @workgroup_size(64)
fn lidar(@builtin(global_invocation_id) id: vec3u) {
    let i = params.first + id.x;
    if (i >= params.rays) { return; }
    let index = i / params.samples;
    let column = index % params.width;
    let direction = beam(column, index / params.width, i % params.samples);
    // One column fires after the other.
    let ray = emit(f32(column) / f32(params.width), direction);
    let hit = search(ray, false);
    var result = vec3f(0.0);
    if (hit.object != NONE) {
        let s = surface(ray, hit);
        let cosine = min(abs(dot(s.normal, ray.direction)), 1.0);
        result = vec3f(hit.range, materials[s.material].lidar * cosine, f32(objects[hit.object].body));
    }
    image[3u * i] = result.x;
    image[3u * i + 1u] = result.y;
    image[3u * i + 2u] = result.z;
}

// Range, object plus one, material and normal for the radar and the cameras
// without color. The table holds the direction in the sensor frame and the
// fraction of the exposure of each ray.
@compute @workgroup_size(64)
fn surfaces(@builtin(global_invocation_id) id: vec3u) {
    let i = params.first + id.x;
    if (i >= params.rays) { return; }
    // Every entry point uses all bindings, so one bind group fits both.
    _ = materials[0].lidar;
    let ray = emit(table[i].w, table[i].xyz);
    let hit = search(ray, false);
    var head = vec3f(0.0);
    var normal = vec3f(0.0);
    if (hit.object != NONE) {
        let s = surface(ray, hit);
        head = vec3f(hit.range, f32(hit.object + 1u), f32(s.material));
        normal = s.normal;
    }
    for (var k = 0u; k < 3u; k++) {
        image[6u * i + k] = head[k];
        image[6u * i + 3u + k] = normal[k];
    }
}
`;
