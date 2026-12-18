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
    lower: vec4<f32>,
    upper: vec4<f32>,
    friction: vec4<f32>, // coefficient, tangential stiffness, damping, padding
}

@group(0) @binding(0) var<storage, read> particles: array<Particle>;
@group(0) @binding(1) var<storage, read_write> outputParticles: array<Particle>;
@group(0) @binding(2) var<uniform> params: Parameters;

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

// Hertz normal load plus single-step tangential spring and damper.
// The opposite contact arm on the other sphere makes the spins add.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32, armLength: f32, spinSum: vec3<f32>) -> Contact {
    var result: Contact;
    if (overlap <= 0.0) {
        return result;
    }
    let speed = dot(relativeVelocity, normal);
    let spring = params.stiffness * overlap;
    let damper = params.damping * effectiveMass * speed;
    let scale = sqrt(overlap / params.radius);
    // Retain signed damping during separation, as on the CPU.
    let load = scale * (spring - damper);
    result.force = normal * load;
    if (params.friction.x > 0.0) {
        let arm = -normal * armLength;
        let slip = relativeVelocity - speed * normal + cross(spinSum, arm);
        let slipSpeed = length(slip);
        // An overflowing norm would otherwise give a zero Coulomb scale.
        if (!finite(vec3<f32>(slipSpeed))) {
            result.invalid = true;
            return result;
        }
        if (slipSpeed > 0.0) {
            let gain = scale * (params.friction.y * params.dt + params.friction.z * effectiveMass);
            let limit = params.friction.x * abs(load);
            let tangent = -slip * min(gain, limit / slipSpeed);
            result.force += tangent;
            result.torque = cross(arm, tangent);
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
    let span = params.upper.xyz - params.lower.xyz;
    let positive = vec3<f32>(diameter, params.mass, params.stiffness);
    if (!finite(x) || !finite(v) || !finite(spin) || particles[i].position.w != 0.0 ||
        !finite(positive) || any(positive <= vec3<f32>(0.0)) ||
        !finite(vec3<f32>(params.damping, params.dt, 0.0)) ||
        params.damping < 0.0 || params.dt <= 0.0 || !finite(params.gravity) ||
        !finite(span) || any(span < vec3<f32>(diameter))) {
        reject(i);
        return;
    }
    var force = vec3<f32>(0.0);
    var torque = vec3<f32>(0.0);
    for (var j = 0u; j < count; j++) {
        if (j == i) {
            continue;
        }
        let separation = x - particles[j].position.xyz;
        let distanceToCenter = length(separation);
        if (distanceToCenter >= diameter) {
            continue;
        }
        // Coincident centers still receive equal and opposite impulses.
        var normal = vec3<f32>(select(1.0, -1.0, i < j), 0.0, 0.0);
        if (distanceToCenter > 0.0) {
            normal = separation / distanceToCenter;
        }
        let pair = contact(normal, diameter - distanceToCenter,
                           v - particles[j].velocity.xyz, 0.5 * params.mass,
                           0.5 * distanceToCenter, spin + particles[j].spin.xyz);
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
        let low = contact(inward, params.radius - lowGap, v, params.mass, lowGap, spin);
        let high = contact(-inward, params.radius - highGap, v, params.mass, highGap, spin);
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
