// One invocation per sphere. Read the old state for every contact and write
// only our own next state, so the force sum needs no floating-point atomics.
// Bind exactly 32 bytes per particle. The two state buffers must be distinct.
export const shader = /* wgsl */ `
struct Particle {
    position: vec4<f32>,
    velocity: vec4<f32>,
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
    outputParticles[i] = Particle(vec4<f32>(0.0, 0.0, 0.0, 1.0), vec4<f32>(0.0));
}

// Frictionless Hertz contact law from dem.rs. Retain the signed damping
// contribution during separation, matching the CPU implementation.
fn contact(normal: vec3<f32>, overlap: f32, relativeVelocity: vec3<f32>,
           effectiveMass: f32) -> vec3<f32> {
    if (overlap <= 0.0) {
        return vec3<f32>(0.0);
    }
    let speed = dot(relativeVelocity, normal);
    let spring = params.stiffness * overlap;
    let damper = params.damping * effectiveMass * speed;
    return normal * (sqrt(overlap / params.radius) * (spring - damper));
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
    let diameter = 2.0 * params.radius;
    let span = params.upper.xyz - params.lower.xyz;
    let positive = vec3<f32>(diameter, params.mass, params.stiffness);
    if (!finite(x) || !finite(v) || particles[i].position.w != 0.0 ||
        !finite(positive) || any(positive <= vec3<f32>(0.0)) ||
        !finite(vec3<f32>(params.damping, params.dt, 0.0)) ||
        params.damping < 0.0 || params.dt <= 0.0 || !finite(params.gravity) ||
        !finite(span) || any(span < vec3<f32>(diameter))) {
        reject(i);
        return;
    }
    var force = vec3<f32>(0.0);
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
        force += contact(normal, diameter - distanceToCenter,
                         v - particles[j].velocity.xyz, 0.5 * params.mass);
    }

    // Lower then upper wall along each axis, in the CPU accumulation order.
    for (var axis = 0u; axis < 3u; axis++) {
        var inward = vec3<f32>(0.0);
        inward[axis] = 1.0;
        let lowGap = x[axis] - params.lower[axis];
        let highGap = params.upper[axis] - x[axis];
        force += contact(inward, params.radius - lowGap, v, params.mass);
        force += contact(-inward, params.radius - highGap, v, params.mass);
    }

    let nextVelocity = v + params.dt * (params.gravity + force / params.mass);
    let nextPosition = x + params.dt * nextVelocity;
    if (!finite(nextVelocity) || !finite(nextPosition)) {
        reject(i);
        return;
    }
    outputParticles[i] = Particle(vec4<f32>(nextPosition, 0.0), vec4<f32>(nextVelocity, 0.0));
}
`;
