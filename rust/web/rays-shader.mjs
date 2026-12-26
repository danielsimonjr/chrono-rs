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
    seed: u32,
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
    roughness: f32,
    metallic: f32,
    opacity: f32,
    diffuse: vec3f,
    // Bits 0 and 1: 0 principled, 1 diffuse, 2 specular, 3 Hapke. Bit 2: reflectance from \`specular\`.
    // Bit 3: a volume, dark and without a normal.
    kind: u32,
    specular: vec3f,
    power: f32,
    emissive: vec3f,
    scale: vec2f,
    // Header of each image plus one, or zero.
    maps: array<u32, 7>,
    hapke: array<f32, 7>,
}

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> nodes: array<Node>;
@group(0) @binding(2) var<storage, read> objects: array<Object>;
@group(0) @binding(3) var<storage, read> triangles: array<array<vec4f, 3>>;
@group(0) @binding(4) var<storage, read> corners: array<Corners>;
@group(0) @binding(5) var<storage, read> materials: array<Material>;
@group(0) @binding(6) var<storage, read> table: array<vec4u>;
@group(0) @binding(7) var<storage, read_write> image: array<f32>;
// Four words for each image (offset, width, height, 0), then their RGBA8 texels.
@group(0) @binding(8) var<storage, read> texels: array<u32>;
@group(0) @binding(9) var<storage, read_write> walks: Walks;

struct Ray {
    origin: vec3f,
    direction: vec3f,
    // Fraction between the object keys.
    key: f32,
    near: f32,
    far: f32,
    // The ignored body plus one, or zero.
    ignore: u32,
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
            if (ray.ignore != 0u && objects[o].body == ray.ignore) { continue; }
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
    uv: vec2f,
}

// The size and the image of a primitive at a point of its surface, and the direction
// of the image coordinate u.
struct Chart {
    size: vec3f,
    uv: vec2f,
    tangent: vec3f,
}

fn chart(kind: u32, size: vec3f, point: vec3f, normal: vec3f) -> Chart {
    if (kind == 0u) {
        let p = point / size.x;
        return Chart(size.xxx, vec2f(angle(p.x, p.y) / 6.2831853 + 0.5, p.z * 0.5 + 0.5), vec3f(p.y, -p.x, 0.0));
    }
    if (kind == 1u) {
        let p = point / (2.0 * size) + 0.5;
        if (normal.x != 0.0) { return Chart(2.0 * size, vec2f(p.y, p.z * normal.x), vec3f(0.0, 1.0, 0.0)); }
        if (normal.y != 0.0) { return Chart(2.0 * size, vec2f(p.x, -p.z * normal.y), vec3f(1.0, 0.0, 0.0)); }
        return Chart(2.0 * size, vec2f(p.x, p.y * normal.z), vec3f(1.0, 0.0, 0.0));
    }
    // A capsule can have an axis without length.
    let full = vec3f(size.xx, 2.0 * select(max(size.y, 0.5 * size.x), size.y, kind == 2u));
    let p = point / full;
    if (kind == 2u && normal.z != 0.0) {
        return Chart(full, -normal.z * p.xy * 0.5 + 0.5, vec3f(-normal.z, 0.0, 0.0));
    }
    return Chart(full, vec2f(angle(p.y, p.x) / 6.2831853, p.z * 0.5 + 0.5), vec3f(-p.y, p.x, 0.0));
}

fn surface(ray: Ray, hit: Hit) -> Surface {
    let o = hit.object;
    let local = to_local(o, ray);
    let kind = objects[o].kind;
    var normal = hit.data;
    var material = objects[o].material;
    var place = Chart(objects[o].size.xyz, vec2f(0.0), vec3f(0.0));
    var scaled = kind == 4u;
    if (scaled) {
        let word = corners[hit.face].material;
        let n = corners[hit.face].normals;
        let a = triangles[hit.face][0].xyz;
        let e = triangles[hit.face][1].xyz - a;
        let f = triangles[hit.face][2].xyz - a;
        normal = cross(e, f);
        if ((word >> 31u) == 1u) {
            let smooth_normal = n[0].xyz * hit.data.x + n[1].xyz * hit.data.y + n[2].xyz * hit.data.z;
            if (length(smooth_normal) > 1e-6) { normal = smooth_normal; }
        }
        // Scale first: the cross product of a small face can underflow.
        normal = normalize(normal / max(abs(normal.x), max(abs(normal.y), abs(normal.z))));
        material += word & 0x3fffffffu;
        if ((word & 0x40000000u) != 0u) {
            let u = vec3f(n[0].w, n[1].w, n[2].w);
            let v = corners[hit.face].v;
            place.uv = vec2f(dot(u, hit.data), dot(v, hit.data));
            let along = vec2f(u.y - u.x, v.y - v.x);
            let across = vec2f(u.z - u.x, v.z - v.x);
            let area = along.x * across.y - across.x * along.y;
            // No tangent for a face without area in the image.
            if (abs(area) >= 1e-12) { place.tangent = normalize((across.y * e - along.y * f) / area); }
        }
    } else {
        place = chart(kind, objects[o].size.xyz, local.origin + local.direction * (hit.range * local.scale), normal);
    }
    if (materials[material].maps[2] != 0u) {
        let side = cross(normal, place.tangent);
        if (length(side) > 1e-9) {
            let d = 2.0 * mapped(material, 2u, place.uv * materials[material].scale).xyz - 1.0;
            normal = normalize(d.x * place.tangent + d.y * normalize(side) + d.z * normal);
            scaled = true;
        }
    }
    if (scaled) { normal /= place.size; }
    return Surface(normalize(local.inverse * normal), material, place.uv);
}

fn rotate(q: vec4f, v: vec3f) -> vec3f {
    let t = 2.0 * cross(q.yzw, v);
    return v + q.x * t + cross(q.yzw, t);
}

// The ray of a direction in the sensor frame at a fraction of the exposure.
fn emit(u: f32, direction: vec3f) -> Ray {
    return emit_from(u, vec3f(0.0), direction);
}

// The same from a point near the sensor, in its frame.
fn emit_from(u: f32, offset: vec3f, direction: vec3f) -> Ray {
    let q = normalize(params.rotation[0] + (params.rotation[1] - params.rotation[0]) * u);
    let key = clamp(params.key.x + u * params.key.y, 0.0, 1.0);
    return Ray(params.travel.xyz * u + rotate(q, offset), normalize(rotate(q, direction)), key, params.near, params.far, params.ignore);
}

// The table holds the cosine and sine of the azimuth of each column, the same
// for the elevation of each row, then both for each sample of a beam.
fn beam(column: u32, row: u32, sample: u32) -> vec3f {
    let a = float_row(column).xy;
    let e = float_row(params.width + row).xy;
    let s = float_row(params.width + params.height + sample);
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
    let source = float_row(i);
    let ray = emit(source.w, source.xyz);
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

// ---- The color camera, rust/src/rays/camera.rs ----

const PI = 3.1415927;
const FAR = 1e16;
// Rows of the table before the lights, and rows of a light.
const HEAD = 11u;
const LIGHT = 7u;

var<private> state: u32;

fn random() -> f32 {
    state = state * 747796405u + 2891336453u;
    let x = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return f32((((x >> 22u) ^ x) >> 8u) + 1u) / 16777216.0;
}

// Cosine and sine of an angle below 100. WGSL permits an error of 2^-11 for its
// own functions. The polynomials are the ones of the Cephes library.
fn turn(angle: f32) -> vec2f {
    let n = round(angle * 0.63661977);
    let r = (angle - n * 1.5707964) + n * 4.371139e-8;
    let z = r * r;
    let s = r + r * z * (-0.16666655 + z * (0.0083321609 - z * 0.00019515296));
    let c = 1.0 - 0.5 * z + z * z * (0.041666646 + z * (-0.0013887316 + z * 0.000024433157));
    switch (u32(i32(n)) & 3u) {
        case 0u: { return vec2f(c, s); }
        case 1u: { return vec2f(-s, c); }
        case 2u: { return vec2f(-c, -s); }
        default: { return vec2f(s, -c); }
    }
}

// The angle of the point (x, y), like atan2(y, x).
fn angle(y: f32, x: f32) -> f32 {
    let high = max(abs(x), abs(y));
    if (high == 0.0) { return 0.0; }
    var a = min(abs(x), abs(y)) / high;
    var base = 0.0;
    if (a > 0.41421357) {
        a = (a - 1.0) / (a + 1.0);
        base = 0.78539816;
    }
    let z = a * a;
    var t = base + a + a * z * (((0.080537446 * z - 0.13877685) * z + 0.19977711) * z - 0.3333295);
    if (abs(y) > abs(x)) { t = 1.5707963 - t; }
    if (x < 0.0) { t = PI - t; }
    return select(t, -t, y < 0.0);
}

fn power(v: vec3f, e: f32) -> vec3f {
    return select(vec3f(0.0), pow(max(v, vec3f(1e-30)), vec3f(e)), v > vec3f(0.0));
}

fn saturated(v: vec3f) -> vec3f { return clamp(v, vec3f(0.0), vec3f(1.0)); }
fn luminance(v: vec3f) -> f32 { return dot(v, vec3f(0.3, 0.59, 0.11)); }
fn largest(v: vec3f) -> f32 { return max(v.x, max(v.y, v.z)); }

// Offset, width and height of an image, then 1 for an image in the table.
fn texel(map: vec4u, i: u32) -> vec4f {
    let k = map.x + i;
    if (map.w == 1u) { return unpack4x8unorm(table[k / 4u][k % 4u]); }
    return unpack4x8unorm(texels[k]);
}

fn axis_texels(t: f32, n: u32) -> vec3f {
    let x = fract(t) * f32(n) - 0.5;
    let i = floor(x);
    let low = select(i, f32(n) - 1.0, i < 0.0);
    return vec3f(low, select(low + 1.0, 0.0, low + 1.0 >= f32(n)), x - i);
}

fn sampled(map: vec4u, uv: vec2f) -> vec4f {
    let a = axis_texels(uv.x, map.y);
    let b = axis_texels(uv.y, map.z);
    let r = vec2u(b.xy) * map.y;
    let i = vec2u(a.xy);
    let low = mix(texel(map, r.x + i.x), texel(map, r.x + i.y), a.z);
    let high = mix(texel(map, r.y + i.x), texel(map, r.y + i.y), a.z);
    return mix(low, high, b.z);
}

// The image \`k\` of a material: diffuse, specular, normal, metallic, roughness, opacity, weight.
fn mapped(material: u32, k: u32, uv: vec2f) -> vec4f {
    let id = 4u * (materials[material].maps[k] - 1u);
    return sampled(vec4u(texels[id], texels[id + 1u], texels[id + 2u], 0u), uv);
}

fn has(material: u32, k: u32) -> bool { return materials[material].maps[k] != 0u; }

struct Values {
    albedo: vec3f,
    specular: vec3f,
    roughness: f32,
    metallic: f32,
    opacity: f32,
    weight: f32,
    from_specular: bool,
}

fn values(m: u32, blended: f32, raw: vec2f, linear: bool, scaled: bool) -> Values {
    let uv = raw * materials[m].scale;
    var v = Values(materials[m].diffuse, materials[m].specular, materials[m].roughness, materials[m].metallic,
        materials[m].opacity, 1.0 / blended, (materials[m].kind & 4u) != 0u);
    for (var k = 0u; k < 7u; k++) {
        if (k == 2u || !has(m, k)) { continue; }
        let t = mapped(m, k, select(uv, raw, k == 6u || (k == 0u && !scaled)));
        switch (k) {
            case 0u: { v.albedo = select(power(t.xyz, 2.2), t.xyz, linear); }
            case 1u: { v.specular = t.xyz; }
            case 3u: { v.metallic = t.x; }
            case 4u: { v.roughness = t.x; }
            case 5u: { v.opacity = t.x; }
            default: { v.weight = t.x; }
        }
    }
    return v;
}

fn opacity_at(m: u32, raw: vec2f) -> f32 {
    let k = select(0u, 5u, has(m, 5u));
    if (has(m, k)) {
        let t = mapped(m, k, raw * materials[m].scale);
        if (k == 5u) { return t.x; }
        if (t.w < 1e-6) { return 0.0; }
    }
    return materials[m].opacity;
}

struct Angles {
    normal_view: f32,
    normal_light: f32,
    // Square of the sine between the normal and the half vector. Near the center of a
    // highlight, f32 keeps more digits of the sine than of the cosine.
    half_sine: f32,
    view_half: f32,
}

fn angles(normal: vec3f, ray: vec3f, light: vec3f) -> Angles {
    let h = normalize(light - ray);
    let side = cross(normal, h);
    return Angles(-dot(normal, ray), dot(normal, light), dot(side, side), -dot(ray, h));
}

fn fresnel(v: Values, a: Angles) -> vec3f {
    if (v.from_specular) {
        let low = v.specular * 0.08;
        let x = max(1.0 - a.view_half, 0.0);
        return low + (vec3f(1.0) - low) * (x * x * x * x * x);
    }
    return v.metallic * v.albedo + vec3f(0.04 * (1.0 - v.metallic));
}

// The specular lobe without the Fresnel term.
fn lobe(v: Values, a: Angles) -> f32 {
    let square = v.roughness * v.roughness;
    if (square == 0.0) { return 0.0; }
    let d = square + (1.0 - square) * a.half_sine;
    let e = abs(a.normal_view);
    let l = abs(a.normal_light);
    return square / (d * d) * 0.5 / (2.0 * e * l + v.roughness * (l + e - 2.0 * e * l));
}

fn body_color(v: Values) -> vec3f {
    return select(v.albedo * (1.0 - v.metallic), v.albedo, v.from_specular);
}

fn principled(v: Values, a: Angles) -> vec3f {
    let f = fresnel(v, a);
    let diffuse = (vec3f(1.0) - f) * v.albedo * (1.0 - v.metallic);
    return saturated((diffuse + f * lobe(v, a)) * a.normal_light);
}

fn mirrored(ray: vec3f, normal: vec3f) -> vec3f {
    return normalize(ray - 2.0 * dot(normal, ray) * normal);
}

// Two unit vectors that complete a basis with the third column.
fn basis(normal: vec3f) -> mat3x3f {
    let y = normalize(select(vec3f(0.0, -normal.z, normal.y), vec3f(-normal.y, normal.x, 0.0), abs(normal.x) > abs(normal.z)));
    return mat3x3f(cross(normal, y), y, normal);
}

// The direction and its cosine. The product of the direction and the normal has a large
// relative error at a grazing angle, and the integrator divides by the cosine.
fn hemisphere(a: f32, b: f32, normal: vec3f) -> vec4f {
    let p = sqrt(a) * turn(2.0 * PI * b);
    // The random number is a multiple of 2^-24, so the difference is exact.
    let cosine = sqrt(1.0 - a);
    return vec4f(basis(normal) * vec3f(p, cosine), cosine);
}

fn float_row(i: u32) -> vec4f { return bitcast<vec4f>(table[i]); }

struct Light {
    kind: u32,
    constant: bool,
    scale: f32,
    rate: f32,
    position: vec3f,
    area: f32,
    color: vec3f,
    // Full angle of a spot, radius of a disk, or scale of a sky.
    extent: f32,
    normal: vec3f,
    // Table word of the cumulated luminance of a sky.
    rows: u32,
    edges: array<vec3f, 2>,
    map: vec4u,
}

fn light_at(i: u32) -> Light {
    let k = HEAD + LIGHT * i;
    let a = float_row(k);
    let b = float_row(k + 1u);
    let c = float_row(k + 2u);
    let d = float_row(k + 3u);
    return Light(table[k].x, table[k].y == 1u, a.z, a.w, b.xyz, b.w, c.xyz, c.w, d.xyz, table[k + 3u].w,
        array<vec3f, 2>(float_row(k + 4u).xyz, float_row(k + 5u).xyz), table[k + 6u]);
}

struct Sample {
    direction: vec3f,
    // Negative for no light.
    cosine: f32,
    color: vec3f,
    density: f32,
    range: f32,
}

const DARK = Sample(vec3f(0.0), -1.0, vec3f(0.0), 0.0, 0.0);

fn attenuation(l: Light, range: f32) -> f32 {
    return select(l.scale / (range * range), 1.0, l.constant);
}

fn cone(l: Light, direction: vec3f) -> f32 {
    let full = 2.0 * angle(length(cross(direction, l.normal)), -dot(direction, l.normal));
    if (full > l.extent) { return -1.0; }
    if (l.rate < 0.0 || l.constant) { return 1.0; }
    let x = clamp(l.rate * (l.extent - full), 0.0, 1.0);
    return x * x;
}

// Range along a ray to a rectangle or a disk, or MISS.
fn face_range(l: Light, origin: vec3f, direction: vec3f) -> f32 {
    let speed = dot(direction, l.normal);
    if (abs(speed) < 1e-8) { return MISS; }
    let range = dot(l.position - origin, l.normal) / speed;
    let offset = origin + direction * range - l.position;
    var inside = dot(offset, offset) <= l.extent * l.extent;
    if (l.kind == 3u) {
        let a = l.edges[0];
        let b = l.edges[1];
        inside = abs(dot(offset, a) / dot(a, a)) <= 0.5 && abs(dot(offset, b) / dot(b, b)) <= 0.5;
    }
    return select(MISS, range, range > 0.0 && inside);
}

fn table_word(i: u32) -> u32 { return table[i / 4u][i % 4u]; }

// The first entry that reaches a value, and its step from the entry before.
fn find(first: u32, count: u32, value: u32) -> vec2f {
    var low = 0u;
    var high = count - 1u;
    while (low < high) {
        let middle = (low + high) / 2u;
        if (table_word(first + middle) < value) { low = middle + 1u; } else { high = middle; }
    }
    return vec2f(f32(low), f32(table_word(first + low)));
}

fn threshold() -> u32 { return u32(random() * 65535.0); }

// The ray to a light, before the test for a surface in between. Grains receive light
// only from points, spots and directions.
fn aim(l: Light, at: vec3f, normal: vec3f, grains: bool) -> Sample {
    var direction: vec3f;
    var range = FAR;
    var color = l.color;
    var density = 1.0;
    if (l.kind < 2u) {
        let to = l.position - at;
        range = length(to);
        direction = to / range;
        if (l.kind == 0u && grains) {
            let square = l.extent * l.extent;
            color *= square / (dot(to, to) + square);
        } else {
            color *= attenuation(l, range);
        }
        if (l.kind == 1u) {
            let part = cone(l, direction);
            if (part < 0.0) { return DARK; }
            color *= part;
        }
    } else if (l.kind == 2u) {
        direction = l.normal;
    } else if (grains) {
        return DARK;
    } else if (l.kind < 5u) {
        let to = l.position - at;
        let square = dot(to, to);
        let solid = l.area * max(-dot(l.normal, to / sqrt(square)), 0.0) / square;
        let share = clamp(solid / (solid + 1.0), 0.1, 0.9);
        let choose = random() < share;
        let a = random();
        let b = random();
        if (choose) {
            var aim = to + (a - 0.5) * l.edges[0] + (b - 0.5) * l.edges[1];
            if (l.kind == 4u) {
                let p = sqrt(a) * l.extent * turn(2.0 * PI * b);
                aim = to + basis(l.normal) * vec3f(p, 0.0);
            }
            range = length(aim);
            direction = aim / range;
        } else {
            direction = hemisphere(a, b, normal).xyz;
            range = face_range(l, at, direction);
            if (range == MISS) { return DARK; }
        }
        let cosine = dot(normal, direction);
        let facing = -dot(l.normal, direction);
        if (cosine < 0.0 || facing < 0.0) { return DARK; }
        density = share * (range * range / (facing * l.area)) + (1.0 - share) * cosine / PI;
        color *= facing * attenuation(l, range);
    } else {
        let w = l.map.y;
        let h = l.map.z;
        let row = find(l.rows, h, threshold());
        let r = u32(row.x);
        let line = l.rows + h + r * w;
        let column = find(line, w, threshold());
        let c = u32(column.x);
        var above = 0.0;
        if (r > 0u) { above = f32(table_word(l.rows + r - 1u)); }
        // The table continues over the lines, so the first texel of a line has a negative step.
        var before = 0.0;
        if (r + c > 0u) { before = f32(table_word(line + c - 1u)); }
        let a = random();
        let b = random();
        let uv = vec2f((column.x + a) / f32(w), (row.x + b) / f32(h));
        let azimuth = turn(2.0 * PI * (uv.x - 0.5));
        let elevation = turn(PI * (uv.y - 0.5));
        direction = vec3f(elevation.x * azimuth, elevation.y);
        density = (row.y - above) / 65535.0 * ((column.y - before) / 65535.0) * f32(w * h);
        color = sampled(l.map, uv).xyz * l.extent;
        if (dot(normal, direction) <= 0.0 || density <= 0.0) { return DARK; }
    }
    let cosine = dot(normal, direction);
    if (cosine <= 0.0) { return DARK; }
    return Sample(direction, cosine, color * cosine, density, range);
}

fn background(direction: vec3f) -> vec3f {
    let kind = table[0].w;
    if (kind == 0u) { return float_row(0u).xyz; }
    if (kind == 1u) { return mix(float_row(1u).xyz, float_row(0u).xyz, max(direction.z, 0.0)); }
    let uv = vec2f(angle(direction.y, direction.x) / (2.0 * PI), angle(direction.z, length(direction.xy)) / PI) + 0.5;
    return power(sampled(table[4], uv).xyz, 2.2);
}

// The part of the light that passes the fog.
fn clear(range: f32) -> f32 { return exp(-float_row(1u).w * range); }

// Bidirectional reflectance of Hapke, \`Hapke::reflectance\`.
fn hapke(m: u32, normal: vec3f, view: vec3f, light: vec3f) -> f32 {
    let p = materials[m].hapke;
    let cos_i = dot(normal, light);
    let cos_e = dot(normal, view);
    let cos_g = dot(light, view);
    // The cross products keep the digits near an angle of zero.
    let sin_i = length(cross(normal, light));
    let sin_e = length(cross(normal, view));
    let sin_g = length(cross(light, view));
    let cot_i = cos_i / sin_i;
    let cot_e = cos_e / sin_e;
    let side_i = normalize(light - cos_i * normal);
    let side_e = normalize(view - cos_e * normal);
    let cos_psi = clamp(dot(side_i, side_e), -1.0, 1.0);
    let psi = angle(length(cross(side_i, side_e)), cos_psi);
    let quarter = turn(0.5 * psi);
    let f = exp(-2.0 * quarter.y / quarter.x);
    let half_square = quarter.y * quarter.y;
    let part = psi / PI;
    let slope = turn(p[6]);
    let tangent = slope.y / slope.x;
    let chi = 1.0 / sqrt(1.0 + PI * tangent * tangent);
    let e1 = exp(-2.0 / PI * vec2f(cot_i, cot_e) / tangent);
    let q = vec2f(cot_i, cot_e) / tangent;
    let e2 = exp(-q * q / PI);
    let eta = chi * (vec2f(cos_i, cos_e) + vec2f(sin_i, sin_e) * tangent * e2 / (2.0 - e1));
    var mu: vec2f;
    var hidden: f32;
    if (cos_i >= cos_g) {
        let d = 2.0 - e1.y - part * e1.x;
        mu = vec2f(cos_i + sin_i * tangent * (cos_psi * e2.y + half_square * e2.x) / d,
            cos_e + sin_e * tangent * (e2.y - half_square * e2.x) / d);
        hidden = cos_i / eta.x;
    } else {
        let d = 2.0 - e1.x - part * e1.y;
        mu = vec2f(cos_i + sin_i * tangent * (e2.x - half_square * e2.y) / d,
            cos_e + sin_e * tangent * (cos_psi * e2.x + half_square * e2.y) / d);
        hidden = cos_e / eta.y;
    }
    mu *= chi;
    let shadow = mu.y / eta.y * (cos_i / eta.x) * chi / (1.0 - f + f * chi * hidden);
    let volume = 1.209 * pow(p[5], 0.6666667);
    let porosity = -log(1.0 - volume) / volume;
    let opposition = p[3] / (1.0 + sin_g / (1.0 + cos_g) / p[4]);
    let w = p[0];
    let b = p[1];
    let back = (1.0 - b * b) / pow(1.0 - 2.0 * b * cos_g + b * b, 1.5);
    let front = (1.0 - b * b) / pow(1.0 + 2.0 * b * cos_g + b * b, 1.5);
    let phase = 0.5 * (1.0 + p[2]) * back + 0.5 * (1.0 - p[2]) * front;
    let root = sqrt(1.0 - w);
    let r0 = (1.0 - root) / (1.0 + root);
    let x = mu / porosity;
    let h = 1.0 / (1.0 - w * x * (r0 + 0.5 * (1.0 - 2.0 * r0 * x) * log((1.0 + x) / x)));
    return mu.x / (mu.x + mu.y) * porosity * w / (4.0 * PI) * (phase * (1.0 + opposition) + h.x * h.y - 1.0) * shadow / cos_i;
}

// The direction in the sensor frame of a point of the image in pixels.
fn through_lens(p: vec2f) -> vec3f {
    let optics = float_row(5u);
    let w = f32(params.width);
    let q = (2.0 * p - vec2f(w, f32(params.height))) / w * optics.y;
    let square = dot(q, q);
    var ratio = 1.0;
    if (table[5].x == 1u) {
        let bend = sqrt(square) * optics.z;
        if (bend > 0.0) {
            let t = turn(bend);
            ratio = t.y / t.x / bend * (optics.z / (2.0 * optics.y));
        }
    } else if (table[5].x == 2u) {
        var sum = 0.0;
        for (var i = 9u; i > 0u; i--) { sum = sum * square + float_row(6u + (i - 1u) / 4u)[(i - 1u) % 4u]; }
        ratio = 1.0 + square * sum;
    }
    return normalize(vec3f(1.0, -q.x * ratio, q.y * ratio));
}

// The camera renders in passes: \`trace\` finds the surface on the ray of each pixel, then
// \`legacy\` or \`path\` shades it and makes the next ray. The state of the pixels stays in a
// buffer. One kernel for the whole image is too large for the compilers of Direct3D.

// What the next ray is for.
// Start the pixel. A cleared buffer has this goal.
const START = 0u;
// Find the nearest surface.
const VIEW = 1u;
// Find any surface before a light.
const SHADOW = 2u;
// Pass the surfaces between grains and a light, one in each pass.
const THROUGH = 3u;
// No ray: shade the mirror ray, shade the diffuse ray, take a ray from the stack.
const MIRROR = 4u;
const SPREAD = 5u;
const NEXT = 6u;
const DONE = 7u;

// A ray that waits. \`kind\` is 1 for the diffuse ray, whose share depends on the
// light that the mirror ray before it finds. \`before\` is the color at its start.
struct Pending {
    origin: vec3f,
    state: u32,
    direction: vec3f,
    depth: u32,
    contribution: vec3f,
    indirect: u32,
    before: vec3f,
    kind: u32,
}

struct Walk {
    // The ray to search, then the start of the next one. The part \`gone\` of the range is complete.
    at: vec3f,
    gone: f32,
    direction: vec3f,
    far: f32,
    // The result of the search.
    data: vec3f,
    range: f32,
    object: u32,
    face: u32,
    goal: u32,
    // The present sample, its fraction of the exposure and the fraction between the object keys.
    sample: u32,
    time: f32,
    key: f32,
    // Random numbers now, and after the camera ray for the next sample.
    state: u32,
    after: u32,
    // The ray from the eye or the last surface, and the surface that it hits.
    view: vec3f,
    depth: u32,
    normal: vec3f,
    material: u32,
    uv: vec2f,
    blended: u32,
    distance: f32,
    // The present light, the part of it that passes to grains, and the surfaces on its way.
    light: vec3f,
    i: u32,
    clearness: f32,
    reach: u32,
    // Whether the fog can cover the pixel, and whether the ray follows diffuse reflections.
    hazy: u32,
    indirect: u32,
    contribution: vec3f,
    // Rays on the stack.
    top: u32,
    // The light on grains, or the contribution of the mirror ray with its random numbers.
    part: vec3f,
    shiny: u32,
    // The light of the sample, or of the surface of a path.
    total: vec3f,
    first: f32,
    through: vec3f,
}

struct Record {
    walk: Walk,
    stack: array<Pending, 16>,
}

struct Walks {
    // Pixels without further rays.
    finished: atomic<u32>,
    // Zero shows a driver that the GPU refused its commands.
    passes: u32,
    pixels: array<Record>,
}

fn walk_ray(w: Walk) -> Ray {
    let camera = w.goal == VIEW && w.depth == 2u;
    return Ray(w.at + w.direction * w.gone, w.direction, w.key, float_row(2u).w, w.far - w.gone, select(0u, params.ignore, camera));
}

// One search for each pixel.
@compute @workgroup_size(64)
fn trace(@builtin(global_invocation_id) id: vec3u) {
    if (id.x == 0u) { walks.passes++; }
    if (params.first + id.x >= params.rays) { return; }
    let goal = walks.pixels[id.x].walk.goal;
    if (goal != VIEW && goal != SHADOW && goal != THROUGH) { return; }
    let hit = search(walk_ray(walks.pixels[id.x].walk), goal == SHADOW);
    walks.pixels[id.x].walk.data = hit.data;
    walks.pixels[id.x].walk.range = hit.range;
    walks.pixels[id.x].walk.object = hit.object;
    walks.pixels[id.x].walk.face = hit.face;
}

// The mean of the samples. The image starts with zeros.
fn add(word: u32, value: vec3f) {
    let share = value / f32(params.samples);
    image[word] += share.x;
    image[word + 1u] += share.y;
    image[word + 2u] += share.z;
}

fn last(w: Walk) -> bool { return w.sample + 1u == params.samples; }

// The color of a sample is linear. The normal is in view space.
fn store_surface(w: Walk, pixel: u32, albedo: vec3f, normal: vec3f) {
    add(10u * pixel + 4u, albedo);
    if (last(w)) {
        // Undo the rotation of the sensor at this time.
        let q = normalize(params.rotation[0] + (params.rotation[1] - params.rotation[0]) * w.time);
        let n = rotate(vec4f(q.x, -q.yzw), normal);
        image[10u * pixel + 7u] = -n.y;
        image[10u * pixel + 8u] = n.z;
        image[10u * pixel + 9u] = -n.x;
    }
}

// The camera ray of the next sample. The last one goes through the center of the pixel.
fn start(w: ptr<function, Walk>, pixel: u32) {
    if ((*w).goal == START) {
        state = params.seed + pixel * 0x9e3779b9u;
    } else {
        (*w).sample++;
        if ((*w).sample >= params.samples) {
            (*w).goal = DONE;
            atomicAdd(&walks.finished, 1u);
            return;
        }
    }
    (*w).time = random();
    var p = vec2f(0.5);
    if (!last(*w)) {
        p.x = random();
        p.y = random();
    }
    var view = through_lens(vec2f(f32(pixel % params.width), f32(pixel / params.width)) + p);
    // The thin lens: start on the aperture and aim at the point of the ray at the focal distance.
    var offset = vec3f(0.0);
    let lens = bitcast<vec2f>(table[10].yz);
    if (lens.x > 0.0) {
        let r = lens.x * sqrt(random());
        let turn = 6.28318530718 * random();
        offset = vec3f(0.0, -r * cos(turn), r * sin(turn));
        view = normalize(view * lens.y - offset);
    }
    let ray = emit_from((*w).time, offset, view);
    (*w).key = ray.key;
    (*w).at = ray.origin;
    (*w).view = ray.direction;
    (*w).depth = 2u;
    (*w).contribution = vec3f(1.0);
    (*w).through = vec3f(1.0);
    (*w).total = vec3f(0.0);
    (*w).after = state;
    (*w).hazy = select(0u, 1u, table[9].z == 1u && float_row(1u).w > 0.0);
    (*w).indirect = table[9].y;
    (*w).goal = VIEW;
}

// Search the view ray from the present point.
fn look(w: ptr<function, Walk>) {
    (*w).direction = (*w).view;
    (*w).gone = 0.0;
    (*w).far = FAR;
    (*w).goal = VIEW;
}

// Make the ray to the light \`i\`. A light behind the surface is dark and needs no search.
fn next_light(w: ptr<function, Walk>, grains: bool, legacy: bool) {
    let l = aim(light_at((*w).i), (*w).at, (*w).normal, grains);
    // The color holds the cosine. The legacy integrator applies it a second time, and no density.
    let scale = select(1.0 / l.density, select(l.cosine, 1.0, grains), legacy);
    (*w).light = select(vec3f(0.0), l.color * scale, l.cosine > 0.0);
    (*w).direction = l.direction;
    (*w).gone = 0.0;
    (*w).far = select(-1.0, l.range, l.cosine > 0.0);
    (*w).clearness = 1.0;
    (*w).reach = (*w).depth + 1u;
    (*w).goal = select(SHADOW, THROUGH, grains);
}

// The surface that the search found. Returns true while the ray goes on to grains.
fn arrive(w: ptr<function, Walk>, pixel: u32) -> bool {
    let hit = Hit((*w).range, (*w).object, (*w).face, (*w).data);
    let found = surface(walk_ray(*w), hit);
    let opacity = opacity_at(found.material, found.uv);
    if ((*w).goal == VIEW) {
        (*w).at += (*w).view * hit.range;
        (*w).normal = found.normal;
        (*w).material = found.material;
        (*w).uv = found.uv;
        (*w).blended = u32(objects[hit.object].center[0].w);
        (*w).distance = hit.range;
        (*w).clearness = opacity;
        if ((*w).depth == 2u) {
            (*w).first = hit.range;
            if (last(*w)) { image[10u * pixel + 3u] = hit.range; }
        }
        return false;
    }
    (*w).clearness *= 1.0 - opacity;
    (*w).reach++;
    (*w).gone += hit.range;
    return (*w).clearness > float_row(3u).w && (*w).reach < table[10].x;
}

fn push(w: ptr<function, Walk>, id: u32, ray: Pending) {
    walks.pixels[id].stack[(*w).top] = ray;
    (*w).top++;
}

// One pass of the legacy integrator.
@compute @workgroup_size(64)
fn legacy(@builtin(global_invocation_id) id: vec3u) {
    let pixel = params.first + id.x;
    if (pixel >= params.rays) { return; }
    var w = walks.pixels[id.x].walk;
    if (w.goal == DONE) { return; }
    state = w.state;
    if (w.goal == START) { start(&w, pixel); look(&w); } else { legacy_pass(&w, id.x, pixel); }
    if (w.goal == NEXT) { legacy_next(&w, id.x, pixel); }
    w.state = state;
    walks.pixels[id.x].walk = w;
}

// Take a ray from the stack, or start the next sample.
fn legacy_next(w: ptr<function, Walk>, id: u32, pixel: u32) {
    if ((*w).top == 0u) {
        var color = (*w).total;
        if ((*w).hazy == 1u) { color = mix(float_row(3u).xyz, color, clear((*w).first)); }
        add(10u * pixel, color);
        state = (*w).after;
        start(w, pixel);
        if ((*w).goal != DONE) { look(w); }
        return;
    }
    (*w).top--;
    let p = walks.pixels[id].stack[(*w).top];
    (*w).at = p.origin;
    (*w).view = p.direction;
    (*w).depth = p.depth;
    (*w).contribution = p.contribution;
    (*w).indirect = p.indirect;
    state = p.state;
    if (p.kind == 1u) {
        if (all((*w).total - p.before < vec3f(1e-6))) { (*w).contribution *= 0.5; }
        // The next pass takes another ray.
        if (luminance((*w).contribution) <= float_row(3u).w) { return; }
    }
    look(w);
}

fn legacy_pass(w: ptr<function, Walk>, id: u32, pixel: u32) {
    if ((*w).goal == NEXT) { return; }
    let goal = (*w).goal;
    let cutoff = float_row(3u).w;
    let deeper = (*w).depth + 1u < table[10].x;
    let open = (*w).object == NONE;
    let bright = any((*w).light > vec3f(0.0));
    var ray = Pending((*w).at, state, (*w).view, (*w).depth + 1u, vec3f(0.0), 0u, vec3f(0.0), 0u);
    if (goal == VIEW && open) {
        var color = background((*w).view);
        if ((*w).depth == 2u && (*w).hazy == 1u) { color = float_row(3u).xyz; (*w).hazy = 0u; }
        (*w).total += color * (*w).contribution;
        (*w).goal = NEXT;
        return;
    }
    if ((goal == VIEW || (goal == THROUGH && bright)) && !open) {
        if (arrive(w, pixel)) { return; }
        ray.origin = (*w).at;
    }
    if (goal == VIEW && (materials[(*w).material].kind & 8u) != 0u) {
        if ((*w).depth == 2u) { (*w).hazy = 0u; }
        (*w).goal = NEXT;
        return;
    }
    let grains = (materials[(*w).material].kind & 3u) == 3u;
    if (goal == VIEW && !grains && (*w).blended == 1u && (*w).clearness < 1e-6) {
        ray.contribution = (*w).contribution;
        if (deeper) { push(w, id, ray); }
        (*w).goal = NEXT;
        return;
    }
    if (!grains && (goal != SHADOW || (open && bright))) {
        let a = angles((*w).normal, (*w).view, (*w).direction);
        var cover = 0.0;
        var sum = vec3f(0.0);
        var albedo = vec3f(0.0);
        for (var b = 0u; b < (*w).blended; b++) {
            let v = values((*w).material + b, f32((*w).blended), (*w).uv, false, goal != MIRROR);
            let share = v.opacity * v.weight;
            let f = fresnel(v, a);
            let shine = f * lobe(v, a);
            cover += share;
            albedo += v.albedo * v.weight;
            if (goal == VIEW) {
                sum += v.albedo * share;
            } else if (goal == SHADOW) {
                sum += ((vec3f(1.0) - f) * body_color(v) + shine) * share;
            } else if (goal == MIRROR) {
                let sharp = (1.0 - v.roughness) * v.metallic;
                let weight = share * sharp * sharp * a.normal_light / (4.0 * PI) * select(1.0, 0.5, (*w).indirect == 1u);
                sum = saturated(sum + saturated(shine * weight) * (*w).contribution);
            } else {
                sum += (shine + (vec3f(1.0) - saturated(f)) * body_color(v)) * (share * a.normal_light);
            }
        }
        if (goal == VIEW) {
            if (cover < 1.0 - 1.0 / 255.0) {
                let rest = (*w).contribution * (1.0 - cover);
                if (largest(rest) > cutoff) { ray.contribution = rest; }
            }
            if ((*w).indirect == 0u) {
                let sky = -dot((*w).normal, (*w).view) + 0.5 * (*w).normal.z + 0.5;
                (*w).total += float_row(2u).xyz * sky * sum * (*w).contribution;
            }
            // The first material holds the emission.
            (*w).total += materials[(*w).material].emissive * (materials[(*w).material].power * abs(dot((*w).normal, (*w).view)));
        } else if (goal == SHADOW) {
            (*w).total += sum * (*w).light * (*w).contribution;
        } else if (goal == MIRROR) {
            (*w).part = sum;
        } else {
            ray = Pending((*w).at, state, (*w).direction, (*w).depth + 1u, sum * (*w).contribution, 1u, (*w).total, 1u);
            if ((*w).depth == 2u) { store_surface(*w, pixel, albedo, (*w).normal); }
        }
        if (deeper && (goal == SPREAD || any(ray.contribution > vec3f(0.0)))) { push(w, id, ray); }
    }
    if (goal < MIRROR) {
        if (goal == VIEW) {
            (*w).i = 0u;
            (*w).part = vec3f(0.0);
        } else {
            if (goal == THROUGH && bright && (*w).clearness > 0.0) {
                (*w).part += (*w).light * (*w).clearness * hapke((*w).material, (*w).normal, -(*w).view, (*w).direction);
            }
            (*w).i++;
        }
        if ((*w).i < table[9].w) {
            next_light(w, grains, true);
        } else if (grains) {
            (*w).total += (*w).part * materials[(*w).material].diffuse;
            if ((*w).depth == 2u) { (*w).hazy = 0u; }
            (*w).goal = NEXT;
        } else {
            (*w).direction = mirrored((*w).view, (*w).normal);
            (*w).shiny = state;
            (*w).goal = MIRROR;
        }
    } else if (goal == MIRROR && (*w).indirect == 1u) {
        let z1 = random();
        let z2 = random();
        (*w).direction = hemisphere(z1, z2, (*w).normal).xyz;
        (*w).goal = SPREAD;
    } else {
        if ((*w).depth == 2u) { (*w).after = state; }
        if (luminance((*w).part) > cutoff && deeper) {
            push(w, id, Pending((*w).at, (*w).shiny, mirrored((*w).view, (*w).normal), (*w).depth + 1u, (*w).part, (*w).indirect, vec3f(0.0), 0u));
        }
        (*w).goal = NEXT;
    }
}

// One pass of the path integrator.
@compute @workgroup_size(64)
fn path(@builtin(global_invocation_id) id: vec3u) {
    let pixel = params.first + id.x;
    if (pixel >= params.rays) { return; }
    var w = walks.pixels[id.x].walk;
    if (w.goal == DONE) { return; }
    state = w.state;
    if (w.goal != START) { path_pass(&w, pixel); }
    if (w.goal == NEXT) { state = w.after; }
    if (w.goal == NEXT || w.goal == START) { start(&w, pixel); }
    if (w.goal == VIEW) { look(&w); }
    w.state = state;
    walks.pixels[id.x].walk = w;
}

fn path_pass(w: ptr<function, Walk>, pixel: u32) {
    let goal = (*w).goal;
    let open = (*w).object == NONE;
    let bright = any((*w).light > vec3f(0.0));
    let hazy = (*w).hazy == 1u;
    if (goal == VIEW && open) {
        var color = background((*w).view);
        if (hazy) { color = float_row(3u).xyz; }
        add(10u * pixel, (*w).through * color * (*w).contribution);
        (*w).goal = NEXT;
        return;
    }
    let origin = (*w).at;
    if ((goal == VIEW || (goal == THROUGH && bright)) && !open) {
        if (arrive(w, pixel)) { return; }
    }
    if (goal == VIEW && (materials[(*w).material].kind & 8u) != 0u) {
        (*w).goal = NEXT;
        return;
    }
    let kind = materials[(*w).material].kind & 3u;
    let v = values((*w).material, 1.0, (*w).uv, true, true);
    if (goal == VIEW) {
        if ((*w).depth == 2u && kind != 3u) {
            var nearest = (*w).distance;
            var shine = vec3f(0.0);
            var lamp = 0u;
            for (var k = 0u; k < table[9].w; k++) {
                let l = light_at(k);
                if (l.kind == 3u || l.kind == 4u) {
                    lamp = HEAD + LIGHT * k;
                    let range = face_range(l, origin, (*w).view);
                    if (range < nearest) {
                        nearest = range;
                        shine = l.color * (max(-dot(l.normal, (*w).view), 0.0) * attenuation(l, range));
                    }
                }
            }
            if (nearest < (*w).distance) {
                add(10u * pixel, shine);
                // The source keeps the surface of the last area light.
                store_surface(*w, pixel, float_row(lamp + 2u).xyz, float_row(lamp + 3u).xyz);
                (*w).goal = NEXT;
                return;
            }
        }
        (*w).total = vec3f(0.0);
        (*w).i = 0u;
    } else {
        if (kind != 3u) {
            // The source keeps only the last light.
            (*w).total = vec3f(0.0);
            if (bright && open) { (*w).total = (*w).light * principled(v, angles((*w).normal, (*w).view, (*w).direction)); }
        } else if (bright && (*w).clearness > 0.0) {
            (*w).total += (*w).light * (*w).clearness * hapke((*w).material, (*w).normal, -(*w).view, (*w).direction);
        }
        (*w).i++;
    }
    if ((*w).i < table[9].w) {
        next_light(w, kind == 3u, false);
        return;
    }
    if (kind == 3u) {
        add(10u * pixel, (*w).through * (*w).total * materials[(*w).material].diffuse);
        (*w).goal = NEXT;
        return;
    }
    var next = vec3f(0.0);
    var part = vec3f(0.0);
    var gain = vec3f(0.0);
    if ((*w).depth + 1u < table[10].x) {
        var cosine = 0.0;
        var diffuse = table[9].y == 1u && kind != 2u;
        if (diffuse && kind == 0u) { diffuse = random() <= 0.5; }
        if (diffuse) {
            let z1 = random();
            let z2 = random();
            let bounce = hemisphere(z1, z2, (*w).normal);
            next = bounce.xyz;
            cosine = bounce.w;
        } else {
            next = mirrored((*w).view, (*w).normal);
            cosine = dot((*w).normal, next);
        }
        var a = angles((*w).normal, (*w).view, next);
        a.normal_light = cosine;
        var share = principled(v, a);
        if (!diffuse) {
            let sharp = (1.0 - v.roughness) * v.metallic;
            share *= sharp * sharp;
        }
        part = (*w).contribution * share;
        if ((*w).depth > 3u && largest(part) < 0.1) {
            let survive = clamp(largest(part), 0.05, 0.95);
            part = select(part / survive, vec3f(0.0), random() > survive);
        }
        gain = share * (PI / cosine);
    }
    var seen = 1.0;
    if (hazy) { seen = clear((*w).distance); }
    add(10u * pixel, (*w).through * mix(float_row(3u).xyz, (*w).total + float_row(2u).xyz * v.albedo, seen));
    if ((*w).depth == 2u) {
        store_surface(*w, pixel, v.albedo, (*w).normal);
        (*w).after = state;
    }
    (*w).goal = NEXT;
    if (luminance(part) > float_row(3u).w) {
        (*w).through *= seen * gain;
        (*w).contribution = part;
        (*w).view = next;
        (*w).depth++;
        (*w).goal = VIEW;
    }
}
`;
