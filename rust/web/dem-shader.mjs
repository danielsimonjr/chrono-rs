// Generated from rust/gpu/shaders/dem.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// One invocation per sphere. Read the old state for every contact and write
// only our own next state, so the force sum needs no floating-point atomics.
// Bind exactly 96 bytes per particle. The two state buffers must be distinct.
//
// Each step bins the grains in a hash grid (countCells, scanCells, fillCells)
// before the contacts. A cell has an edge just above one diameter, so the 27
// cells around a grain hold every partner. A grain sorts its partners by index
// and evaluates them in that order, which makes the result independent of the
// order of the atomic writes. The broadphase in ChDemSMC.cuh bins grains into
// subdomains of about 3.5 diameters for the same purpose.
// A grain position is an integer broadphase cell, counted from the device
// origin, and the offset from the lower corner of that cell. The cell plays
// the role of the integer subdomain positions of ChDemSMC.cuh: pair
// separations and box gaps keep the resolution of one cell at any distance
// from the device origin.
struct Particle {
    position: vec4<f32>, // offset in its cell; w is nonzero after a failed step
    velocity: vec4<f32>, // w is nonzero for a fixed grain
    spin: vec4<f32>,
    acceleration: vec4<f32>, // w is the dispatch index within this batch
    angularAcceleration: vec4<f32>, // w is the number of touching grains
    cell: vec4<f32>, // integer cell index, exact below 2^24
}

struct Boundary {
    // Plane: unit normal and spin. Cylinder: radius, normal sign, 0, spin.
    // Cone: radial and vertical normal components, spring sign, slope.
    // Sphere: radius, mass, spring sign, fixed flag.
    shape: vec4<f32>,
    // Spheres move dynamically. Their first two slots hold contact mass and inertia.
    velocity: vec4<f32>,
}

struct Mesh {
    position: vec4<f32>, // w is the first triangle
    rotation: vec4<f32>, // quaternion in xyzw order
    velocity: vec4<f32>, // w is the triangle count
    spin: vec4<f32>,     // w is the reduced contact mass
}

struct Parameters {
    radius: f32,
    mass: f32,
    stiffness: f32,
    damping: f32,
    gravity: vec3<f32>,
    dt: f32,
    lower: vec3<f32>,
    pairRolling: f32,
    upper: vec3<f32>,
    wallRolling: f32,
    friction: vec4<f32>, // coefficient, tangential stiffness, damping, multi-step flag
    // Effective Young and shear moduli, restitution beta, effective radius.
    // A zero Young modulus selects the coefficient-based law.
    pairMaterial: vec4<f32>,
    wallMaterial: vec4<f32>,
    attraction: vec2<f32>, // pair cohesion and wall adhesion in newtons
    integrator: f32, // 0 centered difference, 1 forward Euler, 2 extended Taylor, 3 Chung
    planeCount: f32,
    cylinderCount: f32,
    coneCount: f32,
    sphereCount: f32,
    steps: f32,
    boundaries: array<Boundary, 64>,
    meshCount: f32,
    faceCount: f32,
    meshRolling: f32,
    cell: f32, // edge of a broadphase cell: a power of two above one diameter
    meshes: array<Mesh, 64>,
    // The corners of the box as cell indices and offsets.
    lowerCell: vec4<f32>,
    lowerOffset: vec4<f32>,
    upperCell: vec4<f32>,
    upperOffset: vec4<f32>,
}

@group(0) @binding(0) var<storage, read> particles: array<Particle>;
@group(0) @binding(1) var<storage, read_write> outputParticles: array<Particle>;
@group(0) @binding(2) var<uniform> params: Parameters;
@group(0) @binding(3) var<storage, read_write> displacements: array<vec4<f32>>;
// Ordinary wall rows, sphere states, sphere contributions, mesh contributions,
// local triangles, then origins and clips by dispatch. All indices count vec4s.
@group(0) @binding(4) var<storage, read_write> wallData: array<vec4<f32>>;
// Hash table of T cells: the counts, T + 1 bucket starts, then the grains
// sorted by cell. T is a power of two.
@group(0) @binding(5) var<storage, read_write> grid: array<atomic<u32>>;

// MAX_SPHERES_TOUCHED_BY_SPHERE in ChDemDefines.h. Each grain keeps one shear
// slot per partner, with the partner index plus one in w.
const PAIR_SLOTS = 12u;

fn tableSize() -> u32 {
    return (arrayLength(&grid) - 1u - arrayLength(&particles)) / 2u;
}

fn cellOf(k: u32) -> vec3<i32> {
    return vec3<i32>(particles[k].cell.xyz);
}

// From grain j to the grain at cell home and offset. The cells of touching
// grains differ by at most one, so the product and both differences are exact
// or round once at the scale of a cell.
fn separationTo(j: u32, home: vec3<f32>, offset: vec3<f32>) -> vec3<f32> {
    return (home - particles[j].cell.xyz) * params.cell + (offset - particles[j].position.xyz);
}

fn bucket(cell: vec3<i32>) -> u32 {
    let c = bitcast<vec3<u32>>(cell);
    return ((c.x * 73856093u) ^ (c.y * 19349663u) ^ (c.z * 83492791u)) & (tableSize() - 1u);
}

@compute @workgroup_size(64)
fn countCells(@builtin(global_invocation_id) id: vec3<u32>) {
    if (id.x < arrayLength(&particles)) {
        atomicAdd(&grid[bucket(cellOf(id.x))], 1u);
    }
}

var<workgroup> partial: array<u32, 256>;

// Exclusive prefix sums of the counts into the bucket starts. The counts are
// reset to zero for the ranks of fillCells.
@compute @workgroup_size(256)
fn scanCells(@builtin(local_invocation_index) t: u32) {
    let table = tableSize();
    let share = (table + 255u) / 256u;
    let begin = min(t * share, table);
    let end = min(begin + share, table);
    var sum = 0u;
    for (var k = begin; k < end; k++) {
        sum += atomicLoad(&grid[k]);
    }
    partial[t] = sum;
    workgroupBarrier();
    if (t == 0u) {
        var running = 0u;
        for (var k = 0u; k < 256u; k++) {
            let value = partial[k];
            partial[k] = running;
            running += value;
        }
    }
    workgroupBarrier();
    var running = partial[t];
    for (var k = begin; k < end; k++) {
        atomicStore(&grid[table + k], running);
        running += atomicLoad(&grid[k]);
        atomicStore(&grid[k], 0u);
    }
    if (t == 255u) {
        atomicStore(&grid[2u * table], running);
    }
}

@compute @workgroup_size(64)
fn fillCells(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= arrayLength(&particles)) {
        return;
    }
    let table = tableSize();
    let b = bucket(cellOf(i));
    let rank = atomicAdd(&grid[b], 1u);
    atomicStore(&grid[2u * table + 1u + atomicLoad(&grid[table + b]) + rank], i);
}

fn boundaryCount() -> u32 {
    return u32(params.planeCount + params.cylinderCount + params.coneCount);
}

// The box faces and the boundaries that give one reaction for each grain.
fn wallCount() -> u32 {
    return 6u + boundaryCount();
}

// The first shear slot of a grain: the partners, then the walls, spheres and
// meshes.
fn firstSlot(i: u32) -> u32 {
    return i * (PAIR_SLOTS + wallCount() + u32(params.sphereCount + params.meshCount));
}

// The parts of wallData after the reactions of the walls.
fn sphereStates() -> u32 {
    return arrayLength(&particles) * wallCount();
}

fn sphereLoads() -> u32 {
    return sphereStates() + 5u * u32(params.sphereCount);
}

fn meshLoads() -> u32 {
    return sphereLoads() + 2u * arrayLength(&particles) * u32(params.sphereCount);
}

fn triangles() -> u32 {
    return meshLoads() + 2u * arrayLength(&particles) * u32(params.meshCount);
}

fn samples() -> u32 {
    return triangles() + 3u * u32(params.faceCount);
}

// The position in the device frame, for the curved boundaries and meshes. The
// edge is a power of two, so the product is exact and the sum rounds once.
fn devicePosition(i: u32) -> vec3<f32> {
    return particles[i].cell.xyz * params.cell + particles[i].position.xyz;
}

fn clearContact(slot: u32) {
    if (params.friction.w > 0.0) {
        displacements[slot] = vec4<f32>(0.0);
    }
}

fn loadShear(slot: u32) -> vec3<f32> {
    if (params.friction.w > 0.0) {
        return displacements[slot].xyz;
    }
    return vec3<f32>(0.0);
}

// Keep the spring of an active contact, and clear it on separation.
fn storeShear(slot: u32, hit: Contact) {
    if (hit.stored) {
        displacements[slot] = vec4<f32>(hit.shear, 0.0);
    } else if (!hit.touching) {
        clearContact(slot);
    }
}

fn finite(v: vec3<f32>) -> bool {
    // An all-ones exponent denotes infinity or NaN.
    let exponent = vec3<u32>(0x7f800000u);
    return all((bitcast<vec3<u32>>(v) & exponent) != exponent);
}

// The host checks position.w before committing any particle state: 1 for an
// invalid value, 2 for a grain with too many partners. Later steps keep it.
fn fail(i: u32, code: f32) {
    var failed: Particle;
    failed.position.w = code;
    outputParticles[i] = failed;
}

fn reject(i: u32) {
    fail(i, 1.0);
}

fn rejectCrowded(i: u32) {
    fail(i, 2.0);
}

struct Contact {
    force: vec3<f32>,
    torque: vec3<f32>,
    reactionTorque: vec3<f32>,
    invalid: bool,
    // The new spring of multi-step friction, when stored is true.
    shear: vec3<f32>,
    stored: bool,
    touching: bool,
}

struct Law {
    springSign: f32,
    frictionless: bool,
    scaleRadius: f32,
    otherArm: f32,
    mesh: bool,
}

// Hertz normal load plus a tangential spring and damper.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32, armLength: f32, slidingSpin: vec3<f32>, relativeSpin: vec3<f32>,
           surfaceRotation: vec3<f32>, rolling: f32, material: vec4<f32>, attraction: f32,
           previous: vec3<f32>, law: Law) -> Contact {
    var result: Contact;
    if (overlap <= 0.0) {
        return result;
    }
    result.touching = true;
    // Only translation changes the gap. Projecting a spinning plane's surface
    // velocity here would leak float32 cancellation error into normal damping.
    let speed = dot(relativeVelocity, normal);
    var scale = 1.0;
    var load: f32;
    var kt = params.friction.y;
    var damping = params.friction.z * effectiveMass;
    if (material.x > 0.0) {
        // ChDemSMC.cuh and ChDemHelpers.cuh include the Hertz factor
        // directly in the stiffnesses for the material-based law.
        let q = sqrt(overlap * material.w);
        let sn = 2.0 * material.x * q;
        let beta = material.z;
        let massFactor = (5.0 / 6.0) * effectiveMass;
        load = law.springSign * (2.0 / 3.0) * sn * overlap + 2.0 * beta * sqrt(massFactor * sn) * speed;
        kt = 8.0 * material.y * q;
        damping = -2.0 * beta * sqrt(massFactor * kt);
        if (!finite(vec3<f32>(load, kt, damping)) || kt <= 0.0) {
            result.invalid = true;
            return result;
        }
    } else {
        let spring = params.stiffness * overlap;
        let damper = params.damping * effectiveMass * speed;
        scale = sqrt(overlap / law.scaleRadius);
        // Retain signed damping during separation, as on the CPU.
        load = scale * (law.springSign * spring - damper);
    }
    // ChDemSMCtrimesh.cu includes adhesion in the load for friction and
    // rolling. The ordinary wall and sphere kernels use the Hertz load.
    result.force = normal * (load - attraction);
    let frictionLoad = select(load, load - attraction, law.mesh);
    // ChDemSMC.cuh uses the frictionless cone law in all modes.
    if (law.frictionless) {
        return result;
    }
    let arm = -normal * armLength;
    if (params.friction.x > 0.0) {
        let slip = relativeVelocity - speed * normal + cross(slidingSpin, arm) - surfaceRotation;
        let slipSpeed = length(slip);
        // An overflowing norm would otherwise give a zero Coulomb scale.
        if (!finite(vec3<f32>(slipSpeed))) {
            result.invalid = true;
            return result;
        }
        let limit = params.friction.x * abs(frictionLoad);
        var tangent = vec3<f32>(0.0);
        if (params.friction.w > 0.0) {
            // ChDemHelpers.cuh: transport the spring to the new tangent plane,
            // retaining static shear even when the current slip is zero.
            var d = previous + slip * params.dt;
            d -= normal * dot(normal, d);
            let drag = damping * slip;
            tangent = -scale * (kt * d + drag);
            let magnitude = length(tangent);
            if (!finite(vec3<f32>(magnitude, limit, scale)) || scale <= 0.0) {
                result.invalid = true;
                return result;
            }
            if (magnitude > limit) {
                tangent *= limit / magnitude;
                d = -(tangent / scale + drag) / kt;
            }
            if (!finite(d)) {
                result.invalid = true;
                return result;
            }
            result.shear = d;
            result.stored = true;
        } else if (slipSpeed > 0.0) {
            let gain = scale * (kt * params.dt + damping);
            tangent = -slip * min(gain, limit / slipSpeed);
        }
        result.force += tangent;
        // Mesh slip and rolling use the overlap midpoint, but sliding
        // torque acts at the full grain radius in both mesh kernels.
        result.torque = cross(select(arm, -params.radius * normal, law.mesh), tangent);
        result.reactionTorque = cross(normal * law.otherArm, -tangent);
    }
    // ChDemHelpers.cuh Schwartz rolling resistance uses relative spin,
    // independent of sliding. The cutoff is a contact speed in m/s.
    if (rolling > 0.0) {
        let rotational = cross(relativeSpin, arm);
        let speedAtContact = length(rotational);
        if (!finite(vec3<f32>(speedAtContact))) {
            result.invalid = true;
            return result;
        }
        if (speedAtContact >= 1e-4) {
            let resistance = rolling * abs(frictionLoad) * cross(arm, rotational / speedAtContact);
            result.torque += resistance;
            result.reactionTorque -= resistance;
        }
    }
    return result;
}

fn rotate(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
    return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v);
}

fn maxAbs(v: vec3<f32>) -> f32 {
    return max(abs(v.x), max(abs(v.y), abs(v.z)));
}

// Subtract the perpendicular offset so collinear points stay on their edge.
fn edgePoint(origin: vec3<f32>, edge: vec3<f32>, point: vec3<f32>) -> vec3<f32> {
    let e = edge / maxAbs(edge);
    return point - cross(e, cross(point - origin, e)) / dot(e, e);
}

// Ericson's vertex and edge tests in the order of ChDemCollision.cuh.
// An interior projection has w = 1. Edges and vertices have w = 0.
fn snap(a: vec3<f32>, b: vec3<f32>, c: vec3<f32>, p: vec3<f32>) -> vec4<f32> {
    // Common factors cancel from the region tests and segment parameters.
    // Scale the dot products before taking their pairwise determinants.
    let edgeSize = max(maxAbs(b - a), maxAbs(c - a));
    let pointSize = max(edgeSize, maxAbs(p - a));
    let ab = (b - a) / edgeSize;
    let ac = (c - a) / edgeSize;
    let ap = (p - a) / pointSize;
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return vec4<f32>(a, 0.0);
    }
    let bp = (p - b) / pointSize;
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        return vec4<f32>(b, 0.0);
    }
    if (d1 * d4 <= d3 * d2 && d1 >= 0.0 && d3 <= 0.0) {
        return vec4<f32>(edgePoint(a, b - a, p), 0.0);
    }
    let cp = (p - c) / pointSize;
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        return vec4<f32>(c, 0.0);
    }
    if (d5 * d2 <= d1 * d6 && d2 >= 0.0 && d6 <= 0.0) {
        return vec4<f32>(edgePoint(a, c - a, p), 0.0);
    }
    if (d3 * d6 <= d5 * d4 && d4 >= d3 && d5 >= d6) {
        return vec4<f32>(edgePoint(b, c - b, p), 0.0);
    }
    return vec4<f32>(p, 1.0);
}

fn meshContact(mesh: Mesh, triangles: u32, slot: u32,
               x: vec3<f32>, v: vec3<f32>, spin: vec3<f32>) -> Contact {
    var result: Contact;
    let q = mesh.rotation;
    let local = rotate(vec4<f32>(-q.xyz, q.w), x - mesh.position.xyz);
    if (!finite(local)) {
        result.invalid = true;
        return result;
    }
    let radius = params.radius;
    let law = Law(1.0, false, radius, 0.0, true);
    let first = triangles + 3u * u32(mesh.position.w);
    let end = first + 3u * u32(mesh.velocity.w);
    var activeContact = false;
    var shear = loadShear(slot);
    // Every touching triangle contributes, including both sides of a seam.
    // One grain/mesh history slot advances in the original face order.
    for (var k = first; k < end; k += 3u) {
        let a = wallData[k];
        let b = wallData[k + 1u];
        let c = wallData[k + 2u];
        let low = min(a.xyz, min(b.xyz, c.xyz));
        let high = max(a.xyz, max(b.xyz, c.xyz));
        if (any(local < low - vec3<f32>(radius)) || any(local > high + vec3<f32>(radius))) {
            continue;
        }
        var direction = vec3<f32>(a.w, b.w, c.w);
        let height = dot(local - a.xyz, direction);
        if (abs(height) >= radius) {
            continue;
        }
        let point = snap(a.xyz, b.xyz, c.xyz, local - height * direction);
        var overlap = radius - height;
        if (point.w == 0.0) {
            // Interior contacts retain the winding normal and signed height.
            // An edge or vertex uses its radial normal except at zero distance.
            let offset = local - point.xyz;
            let extent = maxAbs(offset);
            var separation = 0.0;
            if (extent > 0.0) {
                let scaled = offset / extent;
                let norm = length(scaled);
                separation = extent * norm;
                direction = scaled / norm;
            }
            if (separation >= radius) {
                continue;
            }
            overlap = radius - separation;
        }
        let normal = rotate(q, direction);
        let witnessArm = rotate(q, point.xyz);
        let midpoint = witnessArm - (0.5 * overlap) * normal;
        let relative = (v - mesh.velocity.xyz) - cross(mesh.spin.xyz, midpoint);
        if (!finite(normal) || !finite(witnessArm) || !finite(relative)) {
            result.invalid = true;
            return result;
        }
        let hit = contact(normal, overlap, relative, mesh.spin.w, radius - 0.5 * overlap,
                          spin, mesh.spin.xyz - spin, vec3<f32>(0.0), params.meshRolling,
                          params.wallMaterial, params.attraction.y, shear, law);
        if (hit.invalid) {
            result.invalid = true;
            return result;
        }
        if (hit.stored) {
            shear = hit.shear;
        }
        activeContact = true;
        result.force += hit.force;
        result.torque += hit.torque;
        result.reactionTorque += cross(witnessArm, -hit.force);
    }
    if (!activeContact) {
        clearContact(slot);
    } else if (params.friction.w > 0.0) {
        displacements[slot] = vec4<f32>(shear, 0.0);
    }
    return result;
}

// One invocation owns each boundary sphere. The first dispatch consumes
// the previous batch's loads. Later dispatches sum the latest grain contacts
// in deterministic particle order, then advance if another step remains.
@compute @workgroup_size(64)
fn updateSpheres(@builtin(global_invocation_id) id: vec3<u32>) {
    let j = id.x;
    let spheres = u32(params.sphereCount);
    if (j >= spheres) {
        return;
    }
    let count = arrayLength(&particles);
    let spec = params.boundaries[boundaryCount() + j];
    let base = sphereStates() + 5u * j;
    if (wallData[base].w != 0.0) {
        return; // A failure flag survives all remaining dispatches.
    }
    var center = wallData[base].xyz;
    var velocity = wallData[base + 1u].xyz;
    var spin = wallData[base + 2u].xyz;
    var force = wallData[base + 3u].xyz;
    var torque = wallData[base + 4u].xyz;
    let completed = wallData[base + 1u].w;
    if (completed > 0.0) {
        force = vec3<f32>(0.0);
        torque = vec3<f32>(0.0);
        for (var i = 0u; i < count; i++) {
            let slot = sphereLoads() + 2u * (i * spheres + j);
            force += wallData[slot].xyz;
            torque += wallData[slot + 1u].xyz;
        }
    }
    let advance = completed < params.steps;
    if (advance && spec.shape.w == 0.0) {
        velocity += params.dt * (params.gravity + force / spec.shape.y);
        center += params.dt * velocity;
        spin += params.dt * (torque / spec.velocity.y);
    }
    if (!finite(center) || !finite(velocity) || !finite(spin) || !finite(force) || !finite(torque)) {
        wallData[base].w = 1.0;
        return;
    }
    wallData[base] = vec4<f32>(center, 0.0);
    wallData[base + 1u] = vec4<f32>(velocity, select(0.0, completed + 1.0, advance));
    wallData[base + 2u] = vec4<f32>(spin, 0.0);
    wallData[base + 3u] = vec4<f32>(force, 0.0);
    wallData[base + 4u] = vec4<f32>(torque, 0.0);
}

// One step evaluates each grain in short passes. addContacts finds the partners
// and adds their contacts and those with the box faces. addBoundaries,
// addSpheres and addMeshes follow for the parts that the scene has. The last
// pass of the scene integrates.
// The time of a shader compiler grows much faster than the size of a kernel,
// and each call of contact is a full copy of its code, so a pass calls contact
// at one place only. A single kernel with all of these loops also does not end
// on Direct3D WARP, although its bytecode is correct on other adapters.
//
// Between the passes the next state of a grain holds its partial results:
// - position.w: the failure code. The later passes skip a failed grain.
// - acceleration: the sum of the forces.
// - angularAcceleration: the sum of the torques. w is the number of partners.
// Each pass continues the sums of the pass before it, so the additions have
// one order: partners, box faces, boundaries, spheres, meshes.
fn skips(i: u32) -> bool {
    return i >= arrayLength(&particles) || outputParticles[i].position.w != 0.0;
}

// Integrate, or keep the sums when more parts of the scene follow.
fn finish(i: u32, force: vec3<f32>, torque: vec3<f32>, found: f32, following: f32) {
    if (following == 0.0) {
        advance(i, force, torque, found);
        return;
    }
    // An earlier batch can leave a failure code in this buffer.
    outputParticles[i].position.w = 0.0;
    outputParticles[i].acceleration = vec4<f32>(force, 0.0);
    outputParticles[i].angularAcceleration = vec4<f32>(torque, found);
}

// Check the grain, then add the contacts with the grains that touch it, in
// increasing index order, and with the box faces.
@compute @workgroup_size(64)
fn addContacts(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= arrayLength(&particles)) {
        return;
    }
    // fillCells left the size of each bucket in its count. Only this pass uses
    // the grid between fillCells and the next countCells, and it reads only
    // the starts.
    let own = cellOf(i);
    atomicStore(&grid[bucket(own)], 0u);
    if (particles[i].position.w != 0.0) {
        fail(i, particles[i].position.w);
        return;
    }
    let offset = particles[i].position.xyz;
    let home = particles[i].cell.xyz;
    let v = particles[i].velocity.xyz;
    let spin = particles[i].spin.xyz;
    let diameter = 2.0 * params.radius;
    let span = params.upper - params.lower;
    let positive = vec3<f32>(diameter, params.mass, params.stiffness);
    if (!finite(devicePosition(i)) || !finite(offset) || !finite(home) ||
        !finite(v) || !finite(spin) || !finite(positive) ||
        any(positive <= vec3<f32>(0.0)) || !finite(vec3<f32>(params.damping, params.dt, 0.0)) ||
        params.damping < 0.0 || params.dt <= 0.0 || !finite(params.gravity) ||
        !finite(span) || any(span < vec3<f32>(diameter))) {
        reject(i);
        return;
    }
    let isFixed = particles[i].velocity.w != 0.0;
    // Two neighbor cells can share a bucket, so an index already in the list
    // is skipped.
    var partners: array<u32, 12>;
    var found = 0u;
    let table = tableSize();
    for (var c = 0; c < 27; c++) {
        let b = bucket(own + vec3<i32>(c % 3, c / 3 % 3, c / 9) - 1);
        let end = atomicLoad(&grid[table + b + 1u]);
        for (var e = atomicLoad(&grid[table + b]); e < end; e++) {
            let j = atomicLoad(&grid[2u * table + 1u + e]);
            // A grain that failed earlier in the batch holds a zero
            // state and its failure code, not a position.
            if (j == i || particles[j].position.w != 0.0 ||
                (isFixed && particles[j].velocity.w != 0.0) ||
                length(separationTo(j, home, offset)) >= diameter) {
                continue;
            }
            var at = found;
            var known = false;
            for (var k = 0u; k < found; k++) {
                if (partners[k] == j) {
                    known = true;
                }
                if (partners[k] > j && at == found) {
                    at = k;
                }
            }
            if (known) {
                continue;
            }
            if (found == PAIR_SLOTS) {
                rejectCrowded(i);
                return;
            }
            for (var k = found; k > at; k--) {
                partners[k] = partners[k - 1u];
            }
            partners[at] = j;
            found++;
        }
    }
    let row = firstSlot(i);
    // The springs of the previous step, matched by partner index.
    var springs: array<vec4<f32>, 12>;
    if (params.friction.w > 0.0) {
        for (var k = 0u; k < PAIR_SLOTS; k++) {
            springs[k] = displacements[row + k];
        }
    }
    let walls = row + PAIR_SLOTS;
    let reactions = i * wallCount();
    var force = vec3<f32>(0.0);
    var torque = vec3<f32>(0.0);
    // The partners, then the lower and the upper face along each axis, in the
    // order of the CPU.
    for (var k = 0u; k < found + 6u; k++) {
        let paired = k < found;
        let side = k - found;
        var j = 0u;
        var normal: vec3<f32>;
        var overlap: f32;
        var armLength: f32;
        var mass = params.mass;
        var relative = v;
        var slidingSpin = spin;
        var relativeSpin = -spin;
        var rolling = params.wallRolling;
        var material = params.wallMaterial;
        var attraction = params.attraction.y;
        var previous = vec3<f32>(0.0);
        if (paired) {
            j = partners[k];
            if (params.friction.w > 0.0) {
                for (var m = 0u; m < PAIR_SLOTS; m++) {
                    if (springs[m].w == f32(j + 1u)) {
                        previous = springs[m].xyz;
                    }
                }
            }
            let separation = separationTo(j, home, offset);
            let distanceToCenter = length(separation);
            // Coincident centers still receive equal and opposite impulses.
            normal = vec3<f32>(select(1.0, -1.0, i < j), 0.0, 0.0);
            if (distanceToCenter > 0.0) {
                normal = separation / distanceToCenter;
            }
            overlap = diameter - distanceToCenter;
            armLength = 0.5 * distanceToCenter;
            mass = 0.5 * params.mass;
            relative = v - particles[j].velocity.xyz;
            // Opposite contact arms make the spins add for sliding.
            let otherSpin = particles[j].spin.xyz;
            slidingSpin = spin + otherSpin;
            relativeSpin = otherSpin - spin;
            rolling = params.pairRolling;
            material = params.pairMaterial;
            attraction = params.attraction.x;
        } else {
            // Both gaps are exact near their face. The Direct3D compiler FXC
            // rejects a write to inward[axis].
            let axis = side / 2u;
            let upper = side % 2u == 1u;
            let inward = vec3<f32>(vec3<u32>(axis) == vec3<u32>(0u, 1u, 2u));
            let low = (home - params.lowerCell.xyz) * params.cell + offset - params.lowerOffset.xyz;
            let high = (params.upperCell.xyz - home) * params.cell + params.upperOffset.xyz - offset;
            armLength = select(low, high, upper)[axis];
            normal = select(inward, -inward, upper);
            overlap = params.radius - armLength;
            previous = loadShear(walls + side);
        }
        let hit = contact(normal, overlap, relative, mass, armLength, slidingSpin, relativeSpin,
                          vec3<f32>(0.0), rolling, material, attraction, previous,
                          Law(1.0, false, params.radius, 0.0, false));
        if (hit.invalid) {
            reject(i);
            return;
        }
        if (!paired) {
            storeShear(walls + side, hit);
            // Every step writes each reaction, including zero without a
            // contact. It is opposite the force on the grain.
            wallData[reactions + side] = vec4<f32>(-hit.force, 0.0);
        } else if (params.friction.w > 0.0) {
            displacements[row + k] = vec4<f32>(hit.shear, f32(j + 1u));
        }
        force += hit.force;
        torque += hit.torque;
    }
    for (var k = found; k < PAIR_SLOTS; k++) {
        clearContact(row + k);
    }
    finish(i, force, torque, f32(found), f32(boundaryCount()) + params.sphereCount + params.meshCount);
}

// The planes, then the cylinders and the cones.
@compute @workgroup_size(64)
fn addBoundaries(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (skips(i)) {
        return;
    }
    let x = devicePosition(i);
    let v = particles[i].velocity.xyz;
    let spin = particles[i].spin.xyz;
    let planeCount = u32(params.planeCount);
    let cylinderEnd = planeCount + u32(params.cylinderCount);
    let coneCount = u32(params.coneCount);
    let boundaries = boundaryCount();
    // Origins and cone clip heights are sampled before each translation.
    let origins = samples() + u32(particles[i].acceleration.w) * (boundaries + coneCount);
    let row = firstSlot(i) + PAIR_SLOTS + 6u;
    let reactions = i * wallCount() + 6u;
    var force = outputParticles[i].acceleration.xyz;
    var torque = outputParticles[i].angularAcceleration.xyz;
    let found = outputParticles[i].angularAcceleration.w;
    for (var index = 0u; index < boundaries; index++) {
        let boundary = params.boundaries[index];
        let shape = boundary.shape;
        let origin = origins + index;
        let slot = row + index;
        wallData[reactions + index] = vec4<f32>(0.0);
        if (index >= cylinderEnd) {
            let clip = wallData[origin + coneCount].xy;
            if (x.z <= clip.x || x.z >= clip.y) {
                continue;
            }
        }
        let offset = x - wallData[origin].xyz;
        let cylinder = index >= planeCount && index < cylinderEnd;
        if (!finite(offset) && !(cylinder && finite(vec3<f32>(offset.xy, 0.0)))) {
            reject(i);
            return;
        }
        var normal: vec3<f32>;
        var gap: f32;
        var armLength: f32;
        var law = Law(1.0, false, params.radius, 0.0, false);
        var radial = vec3<f32>(1.0, 0.0, 0.0);
        if (index < planeCount) {
            normal = shape.xyz;
            gap = dot(offset, normal);
            armLength = gap;
        } else {
            // Use +X on the axis. Scale the planar distance to avoid
            // overflow in the squared length of a large radial offset.
            let largest = max(abs(offset.x), abs(offset.y));
            var rho = 0.0;
            if (largest > 0.0) {
                let xy = offset.xy / largest;
                let norm = length(xy);
                radial = vec3<f32>(xy / norm, 0.0);
                rho = largest * norm;
            }
            if (cylinder) {
                let delta = rho - shape.x;
                gap = abs(delta);
                normal = shape.y * radial;
                // -normal * armLength always reaches the projected surface.
                armLength = shape.y * delta;
            } else {
                // Separate rounding of the two normal components can
                // invert the force exactly on the cone's generator.
                let height = rho * shape.w;
                let difference = offset.z - height;
                var signedGap = offset.z * shape.y + rho * shape.x;
                if (finite(vec3<f32>(difference))) {
                    signedGap = difference * shape.y;
                }
                let up = vec3<f32>(shape.x * radial.xy, shape.y);
                gap = abs(signedGap);
                normal = select(up, -up, signedGap < 0.0);
                law.springSign = shape.z;
                law.frictionless = true;
            }
        }
        if (!finite(vec3<f32>(gap))) {
            reject(i);
            return;
        }
        let relative = v - boundary.velocity.xyz;
        var relativeSpin = -spin;
        var surfaceRotation = vec3<f32>(0.0);
        if (cylinder) {
            relativeSpin.z += shape.w;
            if (params.friction.x > 0.0) {
                surfaceRotation = vec3<f32>(-radial.y, radial.x, 0.0) * (shape.x * shape.w);
            }
        } else if (index < planeCount && params.friction.x > 0.0 && shape.w != 0.0) {
            surfaceRotation = shape.w * cross(normal, offset);
        }
        if (gap >= params.radius) {
            clearContact(slot);
            continue;
        }
        if (!finite(relative) || !finite(surfaceRotation)) {
            reject(i);
            return;
        }
        let hit = contact(normal, params.radius - gap, relative, params.mass, armLength,
                          spin, relativeSpin, surfaceRotation,
                          params.wallRolling, params.wallMaterial, params.attraction.y, loadShear(slot), law);
        if (hit.invalid) {
            reject(i);
            return;
        }
        storeShear(slot, hit);
        wallData[reactions + index] = vec4<f32>(-hit.force, 0.0);
        force += hit.force;
        torque += hit.torque;
    }
    finish(i, force, torque, found, params.sphereCount + params.meshCount);
}

// Sphere boundaries interact with grains only. The two contact arms
// partition the center distance in proportion to the respective radii.
@compute @workgroup_size(64)
fn addSpheres(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (skips(i)) {
        return;
    }
    let x = devicePosition(i);
    let v = particles[i].velocity.xyz;
    let spin = particles[i].spin.xyz;
    let spheres = u32(params.sphereCount);
    let row = firstSlot(i) + PAIR_SLOTS + wallCount();
    var force = outputParticles[i].acceleration.xyz;
    var torque = outputParticles[i].angularAcceleration.xyz;
    let found = outputParticles[i].angularAcceleration.w;
    for (var j = 0u; j < spheres; j++) {
        let base = sphereStates() + 5u * j;
        let contribution = sphereLoads() + 2u * (i * spheres + j);
        let slot = row + j;
        let spec = params.boundaries[boundaryCount() + j];
        let radiusSum = params.radius + spec.shape.x;
        let delta = x - wallData[base].xyz;
        if (wallData[base].w != 0.0 || !finite(delta)) {
            reject(i);
            return;
        }
        let extent = maxAbs(delta);
        var normal = vec3<f32>(1.0, 0.0, 0.0);
        var separation = 0.0;
        if (extent > 0.0) {
            let scaled = delta / extent;
            let norm = length(scaled);
            separation = extent * norm;
            normal = scaled / norm;
        }
        if (separation >= radiusSum) {
            clearContact(slot);
            wallData[contribution] = vec4<f32>(0.0);
            wallData[contribution + 1u] = vec4<f32>(0.0);
            continue;
        }
        let relative = v - wallData[base + 1u].xyz;
        let otherSpin = wallData[base + 2u].xyz;
        let arm = separation * (params.radius / radiusSum);
        let otherArm = separation * (spec.shape.x / radiusSum);
        let surfaceRotation = cross(otherSpin, normal * otherArm);
        let law = Law(spec.shape.z, false, 0.5 * radiusSum, otherArm, false);
        let hit = contact(normal, radiusSum - separation, relative, spec.velocity.x, arm,
                          spin, otherSpin - spin, surfaceRotation, params.wallRolling,
                          params.wallMaterial, params.attraction.y, loadShear(slot), law);
        if (hit.invalid || !finite(hit.force) || !finite(hit.reactionTorque)) {
            reject(i);
            return;
        }
        storeShear(slot, hit);
        wallData[contribution] = vec4<f32>(-hit.force, 0.0);
        wallData[contribution + 1u] = vec4<f32>(hit.reactionTorque, 0.0);
        force += hit.force;
        torque += hit.torque;
    }
    finish(i, force, torque, found, params.meshCount);
}

@compute @workgroup_size(64)
fn addMeshes(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (skips(i)) {
        return;
    }
    let x = devicePosition(i);
    let meshes = u32(params.meshCount);
    let row = firstSlot(i) + PAIR_SLOTS + wallCount() + u32(params.sphereCount);
    var force = outputParticles[i].acceleration.xyz;
    var torque = outputParticles[i].angularAcceleration.xyz;
    let found = outputParticles[i].angularAcceleration.w;
    for (var j = 0u; j < meshes; j++) {
        let contribution = meshLoads() + 2u * (i * meshes + j);
        let hit = meshContact(params.meshes[j], triangles(), row + j, x,
                              particles[i].velocity.xyz, particles[i].spin.xyz);
        if (hit.invalid || !finite(hit.reactionTorque)) {
            reject(i);
            return;
        }
        wallData[contribution] = vec4<f32>(-hit.force, 0.0);
        wallData[contribution + 1u] = vec4<f32>(hit.reactionTorque, 0.0);
        force += hit.force;
        torque += hit.torque;
    }
    finish(i, force, torque, found, 0.0);
}

fn advance(i: u32, force: vec3<f32>, torque: vec3<f32>, found: f32) {
    if (!finite(force) || !finite(torque)) {
        reject(i);
        return;
    }
    let nextStep = select(0.0, particles[i].acceleration.w + 1.0, boundaryCount() > 0u);
    if (particles[i].velocity.w != 0.0) {
        // Prescribed velocities and spins still drive slip at all contacts.
        // The acceleration of a fixed grain is reported (GetParticleLinAcc)
        // but never integrated.
        var pinned = particles[i];
        pinned.acceleration = vec4<f32>(params.gravity + force / params.mass, nextStep);
        pinned.angularAcceleration.w = found;
        outputParticles[i] = pinned;
        return;
    }
    let offset = particles[i].position.xyz;
    let home = particles[i].cell.xyz;
    let v = particles[i].velocity.xyz;
    let spin = particles[i].spin.xyz;
    let acceleration = params.gravity + force / params.mass;
    var angularAcceleration = vec3<f32>(0.0);
    if (any(torque != vec3<f32>(0.0))) {
        let inertia = 0.4 * params.mass * params.radius * params.radius;
        if (!finite(vec3<f32>(inertia)) || inertia <= 0.0) {
            reject(i);
            return;
        }
        angularAcceleration = torque / inertia;
    }

    // ChDemSMC.cuh integrateSpheres and updateAngVels. Chung also uses the
    // previous angular acceleration on the first step after torque vanishes.
    var velocityRate = acceleration;
    var spinRate = angularAcceleration;
    if (params.integrator == 3.0) {
        velocityRate = 1.5 * acceleration - 0.5 * particles[i].acceleration.xyz;
        spinRate = 1.5 * angularAcceleration - 0.5 * particles[i].angularAcceleration.xyz;
    }
    let nextVelocity = v + params.dt * velocityRate;
    let nextSpin = spin + params.dt * spinRate;
    var transport = nextVelocity;
    if (params.integrator == 1.0) {
        transport = v;
    } else if (params.integrator == 2.0) {
        transport = v + 0.5 * acceleration * params.dt;
    } else if (params.integrator == 3.0) {
        let beta = 28.0 / 27.0;
        transport = v + params.dt * (beta * acceleration + (0.5 - beta) * particles[i].acceleration.xyz);
    }
    // Move the offset, then carry whole cells into the cell index.
    let moved = offset + params.dt * transport;
    let carry = floor(moved / params.cell);
    let nextCell = home + carry;
    let nextOffset = moved - carry * params.cell;
    if (!finite(acceleration) || !finite(angularAcceleration) || !finite(nextVelocity) ||
        !finite(moved) || !finite(nextOffset) || !finite(nextSpin) ||
        any(abs(nextCell) >= vec3<f32>(16777216.0))) {
        reject(i);
        return;
    }
    outputParticles[i] = Particle(vec4<f32>(nextOffset, 0.0), vec4<f32>(nextVelocity, 0.0),
                                  vec4<f32>(nextSpin, 0.0), vec4<f32>(acceleration, nextStep),
                                  vec4<f32>(angularAcceleration, found), vec4<f32>(nextCell, 0.0));
}
`;
