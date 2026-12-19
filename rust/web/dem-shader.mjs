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
    shape: vec4<f32>,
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
    boundaries: array<Boundary, 64>,
}

@group(0) @binding(0) var<storage, read> particles: array<Particle>;
@group(0) @binding(1) var<storage, read_write> outputParticles: array<Particle>;
@group(0) @binding(2) var<uniform> params: Parameters;
@group(0) @binding(3) var<storage, read_write> displacements: array<vec4<f32>>;
// Particle-major reaction rows, then read-only origins and clips by dispatch.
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
    invalid: bool,
}

// Hertz normal load plus a tangential spring and damper.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32, armLength: f32, slidingSpin: vec3<f32>, relativeSpin: vec3<f32>,
           surfaceRotation: vec3<f32>, rolling: f32, material: vec4<f32>, attraction: f32,
           slot: u32, coneSign: f32) -> Contact {
    var result: Contact;
    if (overlap <= 0.0) {
        clearContact(slot);
        return result;
    }
    // Only translation changes the gap. Projecting a spinning plane's surface
    // velocity here would leak float32 cancellation error into normal damping.
    let speed = dot(relativeVelocity, normal);
    let springSign = select(1.0, coneSign, coneSign != 0.0);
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
        load = springSign * (2.0 / 3.0) * sn * overlap + 2.0 * beta * sqrt(massFactor * sn) * speed;
        kt = 8.0 * material.y * q;
        damping = -2.0 * beta * sqrt(massFactor * kt);
        if (!finite(vec3<f32>(load, kt, damping)) || kt <= 0.0) {
            result.invalid = true;
            return result;
        }
    } else {
        let spring = params.stiffness * overlap;
        let damper = params.damping * effectiveMass * speed;
        scale = sqrt(overlap / params.radius);
        // Retain signed damping during separation, as on the CPU.
        load = scale * (springSign * spring - damper);
    }
    // ChDemSMC.cuh applies cohesion independently of the Hertz load used for
    // sliding, tangential history and rolling. Extend the same rule to walls.
    result.force = normal * (load - attraction);
    // ChDemSMC.cuh uses the frictionless cone law in all modes.
    if (coneSign != 0.0) {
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
            result.torque += rolling * abs(load) * cross(arm, rotational / speedAtContact);
        }
    }
    return result;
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
    let wallCount = 6u + boundaryCount;
    let row = i * (count + wallCount);
    let reactionRow = i * wallCount;
    let batchStep = particles[i].acceleration.w;
    let nextStep = select(0.0, batchStep + 1.0, boundaryCount > 0u);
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
                           vec3<f32>(0.0), params.pairRolling, params.pairMaterial, params.attraction.x, row + j, 0.0);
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
                          params.wallRolling, params.wallMaterial, params.attraction.y, wall, 0.0);
        let high = contact(-inward, params.radius - highGap, v, params.mass, highGap,
                           spin, -spin, vec3<f32>(0.0),
                           params.wallRolling, params.wallMaterial, params.attraction.y, wall + 1u, 0.0);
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
    let origins = count * wallCount + u32(batchStep) * (boundaryCount + coneCount);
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
        var coneSign = 0.0;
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
                coneSign = shape.z;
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
                          params.wallRolling, params.wallMaterial, params.attraction.y, slot, coneSign);
        if (hit.invalid) {
            reject(i);
            return;
        }
        wallData[reactionRow + side] = vec4<f32>(-hit.force, 0.0);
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
