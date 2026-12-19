// One invocation per sphere. Read the old state for every contact and write
// only our own next state, so the force sum needs no floating-point atomics.
// Bind exactly 80 bytes per particle. The two state buffers must be distinct.
export const shader = /* wgsl */ `
struct Particle {
    position: vec4<f32>, // w is nonzero after a failed step
    velocity: vec4<f32>, // w is nonzero for a fixed grain
    spin: vec4<f32>,
    acceleration: vec4<f32>, // w is the dispatch index within this batch
    angularAcceleration: vec4<f32>,
}

struct Boundary {
    // Plane: unit normal and spin. Cylinder: radius, normal sign, 0, spin.
    // Cone: radial and vertical normal components, spring sign, slope.
    // Sphere: radius, mass, spring sign, fixed flag.
    shape: vec4<f32>,
    // Spheres move dynamically. Their first two slots hold contact mass and inertia.
    velocity: vec4<f32>,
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
}

@group(0) @binding(0) var<storage, read> particles: array<Particle>;
@group(0) @binding(1) var<storage, read_write> outputParticles: array<Particle>;
@group(0) @binding(2) var<uniform> params: Parameters;
@group(0) @binding(3) var<storage, read_write> displacements: array<vec4<f32>>;
// Ordinary wall rows, sphere states, particle-major sphere contributions,
// then read-only origins and clips by dispatch. All indices count vec4s.
@group(0) @binding(4) var<storage, read_write> wallData: array<vec4<f32>>;

fn clearContact(slot: u32) {
    if (params.friction.w > 0.0) {
        displacements[slot] = vec4<f32>(0.0);
    }
}

fn finite(v: vec3<f32>) -> bool {
    // An all-ones exponent denotes infinity or NaN.
    let exponent = vec3<u32>(0x7f800000u);
    return all((bitcast<vec3<u32>>(v) & exponent) != exponent);
}

fn reject(i: u32) {
    // The host checks position.w before committing any particle state.
    var failed: Particle;
    failed.position.w = 1.0;
    outputParticles[i] = failed;
}

struct Contact {
    force: vec3<f32>,
    torque: vec3<f32>,
    reactionTorque: vec3<f32>,
    invalid: bool,
}

struct Law {
    springSign: f32,
    frictionless: bool,
    scaleRadius: f32,
    otherArm: f32,
}

// Hertz normal load plus a tangential spring and damper.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32, armLength: f32, slidingSpin: vec3<f32>, relativeSpin: vec3<f32>,
           surfaceRotation: vec3<f32>, rolling: f32, material: vec4<f32>, attraction: f32,
           slot: u32, law: Law) -> Contact {
    var result: Contact;
    if (overlap <= 0.0) {
        clearContact(slot);
        return result;
    }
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
    // ChDemSMC.cuh applies cohesion independently of the Hertz load used for
    // sliding, tangential history and rolling. Extend the same rule to walls.
    result.force = normal * (load - attraction);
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
        let limit = params.friction.x * abs(load);
        var tangent = vec3<f32>(0.0);
        if (params.friction.w > 0.0) {
            // ChDemHelpers.cuh: transport the spring to the new tangent plane,
            // retaining static shear even when the current slip is zero.
            var d = displacements[slot].xyz + slip * params.dt;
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
            displacements[slot] = vec4<f32>(d, 0.0);
        } else if (slipSpeed > 0.0) {
            let gain = scale * (kt * params.dt + damping);
            tangent = -slip * min(gain, limit / slipSpeed);
        }
        result.force += tangent;
        result.torque = cross(arm, tangent);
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
            let resistance = rolling * abs(load) * cross(arm, rotational / speedAtContact);
            result.torque += resistance;
            result.reactionTorque -= resistance;
        }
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
    let prescribed = u32(params.planeCount + params.cylinderCount + params.coneCount);
    let spec = params.boundaries[prescribed + j];
    let states = count * (6u + prescribed);
    let base = states + 5u * j;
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
        let contributions = states + 5u * spheres;
        force = vec3<f32>(0.0);
        torque = vec3<f32>(0.0);
        for (var i = 0u; i < count; i++) {
            let slot = contributions + 2u * (i * spheres + j);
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

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    let count = arrayLength(&particles);
    if (i >= count) {
        return;
    }

    let x = particles[i].position.xyz;
    let v = particles[i].velocity.xyz;
    let spin = particles[i].spin.xyz;
    let isFixed = particles[i].velocity.w != 0.0;
    let diameter = 2.0 * params.radius;
    let span = params.upper - params.lower;
    let positive = vec3<f32>(diameter, params.mass, params.stiffness);
    if (!finite(x) || !finite(v) || !finite(spin) || particles[i].position.w != 0.0 ||
        !finite(positive) || any(positive <= vec3<f32>(0.0)) ||
        !finite(vec3<f32>(params.damping, params.dt, 0.0)) ||
        params.damping < 0.0 || params.dt <= 0.0 || !finite(params.gravity) ||
        !finite(span) || any(span < vec3<f32>(diameter))) {
        reject(i);
        return;
    }
    // Each invocation exclusively owns its ordered contacts in this row.
    let planeCount = u32(params.planeCount);
    let cylinderEnd = planeCount + u32(params.cylinderCount);
    let coneCount = u32(params.coneCount);
    let boundaryCount = cylinderEnd + coneCount;
    let sphereCount = u32(params.sphereCount);
    let wallCount = 6u + boundaryCount;
    let row = i * (count + wallCount + sphereCount);
    let reactionRow = i * wallCount;
    let batchStep = particles[i].acceleration.w;
    let nextStep = select(0.0, batchStep + 1.0, boundaryCount > 0u);
    let standard = Law(1.0, false, params.radius, 0.0);
    var force = vec3<f32>(0.0);
    var torque = vec3<f32>(0.0);
    for (var j = 0u; j < count; j++) {
        if (j == i || (isFixed && particles[j].velocity.w != 0.0)) {
            continue;
        }
        let separation = x - particles[j].position.xyz;
        let distanceToCenter = length(separation);
        if (distanceToCenter >= diameter) {
            clearContact(row + j);
            continue;
        }
        // Coincident centers still receive equal and opposite impulses.
        var normal = vec3<f32>(select(1.0, -1.0, i < j), 0.0, 0.0);
        if (distanceToCenter > 0.0) {
            normal = separation / distanceToCenter;
        }
        // Opposite contact arms make the spins add for sliding.
        let otherSpin = particles[j].spin.xyz;
        let pair = contact(normal, diameter - distanceToCenter,
                           v - particles[j].velocity.xyz, 0.5 * params.mass,
                           0.5 * distanceToCenter, spin + otherSpin, otherSpin - spin,
                           vec3<f32>(0.0), params.pairRolling, params.pairMaterial, params.attraction.x, row + j, standard);
        if (pair.invalid) {
            reject(i);
            return;
        }
        force += pair.force;
        torque += pair.torque;
    }

    // Lower then upper wall along each axis, in the CPU accumulation order.
    for (var axis = 0u; axis < 3u; axis++) {
        var inward = vec3<f32>(0.0);
        inward[axis] = 1.0;
        let lowGap = x[axis] - params.lower[axis];
        let highGap = params.upper[axis] - x[axis];
        let wall = row + count + axis * 2u;
        let low = contact(inward, params.radius - lowGap, v, params.mass, lowGap,
                          spin, -spin, vec3<f32>(0.0),
                          params.wallRolling, params.wallMaterial, params.attraction.y, wall, standard);
        let high = contact(-inward, params.radius - highGap, v, params.mass, highGap,
                           spin, -spin, vec3<f32>(0.0),
                           params.wallRolling, params.wallMaterial, params.attraction.y, wall + 1u, standard);
        if (low.invalid || high.invalid) {
            reject(i);
            return;
        }
        // Every dispatch overwrites all six slots, including zero loads for
        // inactive walls. The reaction is opposite the force on the particle.
        let side = reactionRow + 2u * axis;
        wallData[side] = vec4<f32>(-low.force, 0.0);
        wallData[side + 1u] = vec4<f32>(-high.force, 0.0);
        force += low.force;
        force += high.force;
        torque += low.torque;
        torque += high.torque;
    }

    // Origins and cone clip heights are sampled before each translation.
    let sphereStates = count * wallCount;
    let contributions = sphereStates + 5u * sphereCount;
    let origins = contributions + 2u * count * sphereCount + u32(batchStep) * (boundaryCount + coneCount);
    for (var side = 6u; side < wallCount; side++) {
        let index = side - 6u;
        let boundary = params.boundaries[index];
        let shape = boundary.shape;
        let origin = origins + index;
        let slot = row + count + side;
        wallData[reactionRow + side] = vec4<f32>(0.0);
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
        var law = standard;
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
        if (gap >= params.radius) {
            clearContact(slot);
            continue;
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
        if (!finite(relative) || !finite(surfaceRotation)) {
            reject(i);
            return;
        }
        let hit = contact(normal, params.radius - gap, relative, params.mass, armLength,
                          spin, relativeSpin, surfaceRotation,
                          params.wallRolling, params.wallMaterial, params.attraction.y, slot, law);
        if (hit.invalid) {
            reject(i);
            return;
        }
        wallData[reactionRow + side] = vec4<f32>(-hit.force, 0.0);
        force += hit.force;
        torque += hit.torque;
    }

    // Sphere boundaries interact with grains only. The two contact arms
    // partition the center distance in proportion to the respective radii.
    for (var j = 0u; j < sphereCount; j++) {
        let base = sphereStates + 5u * j;
        let contribution = contributions + 2u * (i * sphereCount + j);
        let slot = row + count + wallCount + j;
        let spec = params.boundaries[boundaryCount + j];
        let radiusSum = params.radius + spec.shape.x;
        let delta = x - wallData[base].xyz;
        if (wallData[base].w != 0.0 || !finite(delta)) {
            reject(i);
            return;
        }
        let extent = max(abs(delta.x), max(abs(delta.y), abs(delta.z)));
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
        let law = Law(spec.shape.z, false, 0.5 * radiusSum, otherArm);
        let hit = contact(normal, radiusSum - separation, relative, spec.velocity.x, arm,
                          spin, otherSpin - spin, surfaceRotation, params.wallRolling,
                          params.wallMaterial, params.attraction.y, slot, law);
        if (hit.invalid || !finite(hit.force) || !finite(hit.reactionTorque)) {
            reject(i);
            return;
        }
        wallData[contribution] = vec4<f32>(-hit.force, 0.0);
        wallData[contribution + 1u] = vec4<f32>(hit.reactionTorque, 0.0);
        force += hit.force;
        torque += hit.torque;
    }

    if (!finite(force) || !finite(torque)) {
        reject(i);
        return;
    }
    if (isFixed) {
        // Prescribed velocities and spins still drive slip at all contacts.
        var pinned = particles[i];
        pinned.acceleration.w = nextStep;
        outputParticles[i] = pinned;
        return;
    }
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
    let nextPosition = x + params.dt * transport;
    if (!finite(acceleration) || !finite(angularAcceleration) ||
        !finite(nextVelocity) || !finite(nextPosition) || !finite(nextSpin)) {
        reject(i);
        return;
    }
    outputParticles[i] = Particle(vec4<f32>(nextPosition, 0.0), vec4<f32>(nextVelocity, 0.0),
                                  vec4<f32>(nextSpin, 0.0), vec4<f32>(acceleration, nextStep),
                                  vec4<f32>(angularAcceleration, 0.0));
}
`;
