// One invocation per sphere. Read the old state for every contact and write
// only our own next state, so the force sum needs no floating-point atomics.
// Bind exactly 48 bytes per particle. The two state buffers must be distinct.
export const shader = /* wgsl */ `
struct Particle {
    position: vec4<f32>,
    velocity: vec4<f32>,
    spin: vec4<f32>,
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
}

@group(0) @binding(0) var<storage, read> particles: array<Particle>;
@group(0) @binding(1) var<storage, read_write> outputParticles: array<Particle>;
@group(0) @binding(2) var<uniform> params: Parameters;
@group(0) @binding(3) var<storage, read_write> displacements: array<vec4<f32>>;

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
    outputParticles[i] = Particle(vec4<f32>(0.0, 0.0, 0.0, 1.0), vec4<f32>(0.0), vec4<f32>(0.0));
}

struct Contact {
    force: vec3<f32>,
    torque: vec3<f32>,
    invalid: bool,
}

// Hertz normal load plus a tangential spring and damper.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32, armLength: f32, spin: vec3<f32>, otherSpin: vec3<f32>,
           rolling: f32, material: vec4<f32>, attraction: f32, slot: u32) -> Contact {
    var result: Contact;
    if (overlap <= 0.0) {
        clearContact(slot);
        return result;
    }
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
        load = (2.0 / 3.0) * sn * overlap + 2.0 * beta * sqrt(massFactor * sn) * speed;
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
        load = scale * (spring - damper);
    }
    // ChDemSMC.cuh applies cohesion independently of the Hertz load used for
    // sliding, tangential history and rolling. Extend the same rule to walls.
    result.force = normal * (load - attraction);
    let arm = -normal * armLength;
    if (params.friction.x > 0.0) {
        // Opposite contact arms make the spins add for sliding.
        let slip = relativeVelocity - speed * normal + cross(spin + otherSpin, arm);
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
        let rotational = cross(otherSpin - spin, arm);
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
    let row = i * (count + 6u);
    var force = vec3<f32>(0.0);
    var torque = vec3<f32>(0.0);
    for (var j = 0u; j < count; j++) {
        if (j == i) {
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
        let pair = contact(normal, diameter - distanceToCenter,
                           v - particles[j].velocity.xyz, 0.5 * params.mass,
                           0.5 * distanceToCenter, spin, particles[j].spin.xyz,
                           params.pairRolling, params.pairMaterial, params.attraction.x, row + j);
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
                          spin, vec3<f32>(0.0), params.wallRolling, params.wallMaterial, params.attraction.y, wall);
        let high = contact(-inward, params.radius - highGap, v, params.mass, highGap,
                           spin, vec3<f32>(0.0), params.wallRolling, params.wallMaterial, params.attraction.y, wall + 1u);
        if (low.invalid || high.invalid) {
            reject(i);
            return;
        }
        force += low.force;
        force += high.force;
        torque += low.torque;
        torque += high.torque;
    }

    let nextVelocity = v + params.dt * (params.gravity + force / params.mass);
    let nextPosition = x + params.dt * nextVelocity;
    var nextSpin = spin;
    if (any(torque != vec3<f32>(0.0))) {
        let inertia = 0.4 * params.mass * params.radius * params.radius;
        if (!finite(vec3<f32>(inertia)) || inertia <= 0.0) {
            reject(i);
            return;
        }
        nextSpin += params.dt * (torque / inertia);
    }
    if (!finite(nextVelocity) || !finite(nextPosition) || !finite(nextSpin)) {
        reject(i);
        return;
    }
    outputParticles[i] = Particle(vec4<f32>(nextPosition, 0.0), vec4<f32>(nextVelocity, 0.0),
                                  vec4<f32>(nextSpin, 0.0));
}
`;
