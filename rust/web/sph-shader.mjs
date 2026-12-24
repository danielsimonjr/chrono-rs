// Generated from rust/gpu/shaders/sph.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// Weakly compressible SPH on a neighbor list, in f32. CPU references in f64:
//   cfdRates  CfdCalcRHS_D and CfdCalcDvDt_D of src/chrono_fsi/sph/physics/SphForceWCSPH.cu
//             (chrono_rs::sph::cfd::rhs, without the consistent operators)
//   shifting  Calc_Shifting_D and ShiftingAccumulateNeighborContrib of the same file
//             (chrono_rs::sph::shifting::velocity)
//   kernelSupport, boundary
//             calcKernelSupport_D, CfdAdamiBC_D, CrmAdamiBC_D, CfdHolmesBC_D and CrmHolmesBC_D of
//             the same file (chrono_rs::sph::boundary)
// W3h, GradW3h and Distance come from SphGeneral.cuh (chrono_rs::sph::Kernel).
// One invocation per marker. Each invocation reads the shared state and writes
// only its own outputs, so no float atomics or reductions are needed.
// The host half (chrono_rs::sph::device) packs every buffer and checks the readback.

// Parameters, 32 floats (chrono_rs::sph::device::PARAMETERS):
//   p[0] h, support multiple, marker mass, volume0
//   p[1] rho0, mu0, sound speed, delta-SPH coefficient
//   p[2] minimum distance over h, artificial viscosity, free-surface threshold, marker count
//   p[3] kernel (0 quadratic, 1 cubic, 2 quintic, 3 Wendland), viscosity (0 laminar, 1 unilateral),
//        delta-SPH flag, shifting method (1 PPST, 2 XSPH, 3 PPST_XSPH, 4 DIFFUSION, 5 DIFFUSION_XSPH)
//   p[4] gravity plus body force, compiled-quirks flag of the shifting
//   p[5] periods (0 for a free axis), d0
//   p[6] XSPH eps, PPST push, PPST pull, diffusion A
//   p[7] AFSM, AFST, dT, 0
// The boundary kernels read h, support multiple, rho0, sound speed, minimum distance, count,
// kernel and periods at the same places, and
//   p[4] gravity alone (chrono_rs::sph::device::pack_boundary)
//   p[6] equation of state (0 Tait, 1 isothermal), base pressure, method (0 Adami, 1 Holmes),
//        problem (0 fluid, 1 granular)
@group(0) @binding(0) var<uniform> p: array<vec4<f32>, 8>;
@group(0) @binding(1) var<storage, read> position: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> velocity: array<vec4<f32>>;
// Density, pressure, viscosity, marker code (fluid -1, wall 0, solid 1 and above).
@group(0) @binding(3) var<storage, read> rhoPresMu: array<vec4<f32>>;
// count + 1 offsets, then the lists. Each list starts with the marker itself.
@group(0) @binding(4) var<storage, read> neighbors: array<f32>;
// cfdRates writes 2 count entries: acceleration and density rate, then
// (free-surface flag, position divergence, Courant step, acceleration step).
// shifting reads the position divergence from the second half.
@group(0) @binding(5) var<storage, read_write> rates: array<vec4<f32>>;
@group(0) @binding(6) var<storage, read_write> shift: array<vec4<f32>>;
// Boundary kernels: stress diagonal, stress off-diagonal and boundary acceleration of each marker.
@group(0) @binding(7) var<storage, read> boundaryIn: array<vec4<f32>>;
// kernelSupport writes (sum over all markers, sum over markers of the same code, 0, 0).
@group(0) @binding(8) var<storage, read_write> support: array<vec4<f32>>;
// boundary writes velocity, (density, pressure, 0, 0), stress diagonal and off-diagonal of each marker.
@group(0) @binding(9) var<storage, read_write> boundaryOut: array<vec4<f32>>;

const INVPI: f32 = 0.31830988618379;

fn count() -> u32 {
    return u32(p[2].w);
}

fn isFluid(code: f32) -> bool {
    return code < -0.5;
}

fn isBce(code: f32) -> bool {
    return code > -0.5;
}

fn kernelValue(d: f32) -> f32 {
    let invh = 1.0 / p[0].x;
    let q = abs(d) * invh;
    let c = invh * invh * invh;
    switch u32(p[3].x) {
        case 0u: {
            if (q < 2.0) {
                return 15.0 * INVPI * c / 16.0 * (q * q / 4.0 - q + 1.0);
            }
        }
        case 1u: {
            let alpha = INVPI * c / 4.0;
            if (q < 1.0) {
                let b = 2.0 - q;
                let e = 1.0 - q;
                return alpha * (b * b * b - 4.0 * e * e * e);
            }
            if (q < 2.0) {
                let b = 2.0 - q;
                return alpha * b * b * b;
            }
        }
        case 2u: {
            let alpha = INVPI * c / 120.0;
            let a = 3.0 - q;
            let b = 2.0 - q;
            let e = 1.0 - q;
            if (q < 1.0) {
                return alpha * (a * a * a * a * a - 6.0 * b * b * b * b * b + 15.0 * e * e * e * e * e);
            }
            if (q < 2.0) {
                return alpha * (a * a * a * a * a - 6.0 * b * b * b * b * b);
            }
            if (q < 3.0) {
                return alpha * a * a * a * a * a;
            }
        }
        default: {
            if (q < 2.0) {
                let b = 2.0 - q;
                return 21.0 * INVPI * c / 256.0 * b * b * b * b * (2.0 * q + 1.0);
            }
        }
    }
    return 0.0;
}

// GradW3h. The cubic spline for q in [1, 2) and the quintic spline for q < 1 use a factored and an
// expanded polynomial: the forms of the C++ code cancel, and in f32 the quintic form loses all digits
// when q goes to zero.
fn kernelGradient(r: vec3<f32>) -> vec3<f32> {
    let invh = 1.0 / p[0].x;
    let q = length(r) * invh;
    let c = invh * invh * invh * invh * invh;
    switch u32(p[3].x) {
        case 0u: {
            if (q < 1e-8 || q >= 2.0) {
                return vec3<f32>(0.0);
            }
            return r * (15.0 * INVPI * c / 32.0 * (1.0 - 2.0 / q));
        }
        case 1u: {
            if (q < 1e-8) {
                return vec3<f32>(0.0);
            }
            let beta = 3.0 * INVPI * c / 4.0;
            if (q < 1.0) {
                return r * (beta * (3.0 * q - 4.0));
            }
            if (q < 2.0) {
                let b = 2.0 - q;
                return r * (-beta * b * b / q);
            }
        }
        case 2u: {
            if (q < 1e-10) {
                return vec3<f32>(0.0);
            }
            let alpha = -5.0 * INVPI * c / 120.0;
            if (q < 1.0) {
                return r * (alpha * (24.0 + q * q * (10.0 * q - 24.0)));
            }
            let beta = alpha / q;
            let a = 3.0 - q;
            let b = 2.0 - q;
            if (q < 2.0) {
                return r * (beta * (a * a * a * a - 6.0 * b * b * b * b));
            }
            if (q < 3.0) {
                return r * (beta * a * a * a * a);
            }
        }
        default: {
            if (q < 1e-10 || q >= 2.0) {
                return vec3<f32>(0.0);
            }
            let b = 2.0 - q;
            return r * (-210.0 * INVPI * c / 256.0 * b * b * b);
        }
    }
    return vec3<f32>(0.0);
}

// Distance: a - b with b on the periodic image nearest to a, and a separation
// below the minimum distance replaced by (minimum distance, 0, 0).
fn separation(a: vec3<f32>, b: vec3<f32>) -> vec3<f32> {
    var d = a - b;
    let periodic = p[5].xyz > vec3<f32>(0.0);
    let period = select(vec3<f32>(1.0), p[5].xyz, periodic);
    d = d - select(vec3<f32>(0.0), period * round(d / period), periodic);
    let least = p[2].x * p[0].x;
    if (dot(d, d) < least * least) {
        d = vec3<f32>(least, 0.0, 0.0);
    }
    return d;
}

fn first(i: u32) -> u32 {
    return u32(neighbors[i]);
}

fn other(k: u32) -> u32 {
    return u32(neighbors[count() + 1u + k]);
}

@compute @workgroup_size(64)
fn cfdRates(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    let n = count();
    if (i >= n) {
        return;
    }
    let rhoA = rhoPresMu[i];
    if (rhoA.w > -0.5 && rhoA.w < 0.5) {
        rates[i] = vec4<f32>(0.0);
        rates[n + i] = vec4<f32>(0.0);
        return;
    }
    let h = p[0].x;
    let mass = p[0].z;
    let posA = position[i].xyz;
    let velA = velocity[i].xyz;
    let radius = p[0].y * h;
    let soft = p[2].x * h * h;
    var deriv = vec4<f32>(0.0);
    var nablaR = 0.0;
    var maxVelDiff = 0.0;
    for (var k = first(i); k < first(i + 1u); k++) {
        let j = other(k);
        if (j == i) {
            continue;
        }
        let dist = separation(posA, position[j].xyz);
        let dd = dot(dist, dist);
        let rhoB = rhoPresMu[j];
        if (dd > radius * radius || (isBce(rhoA.w) && isBce(rhoB.w))) {
            continue;
        }
        let d = sqrt(dd);
        let grad = kernelGradient(dist);
        if (d > h * 1e-9) {
            nablaR += p[0].w * dot(-dist, grad);
        }
        let velB = velocity[j].xyz;
        let dv = velA - velB;
        let denominator = d * d + soft;
        var rate = mass * dot(dv, grad);
        if (p[3].z != 0.0) {
            let psi = p[1].w * h * p[1].z * mass / rhoB.x * 2.0 * (rhoA.x - rhoB.x) / denominator;
            rate += psi * dot(dist, grad);
        }
        let vr = dot(dv, dist);
        if (isFluid(rhoB.w)) {
            maxVelDiff = max(maxVelDiff, abs(h * vr / denominator));
        }
        var accel = grad * (-mass * (rhoA.y / (rhoA.x * rhoA.x) + rhoB.y / (rhoB.x * rhoB.x)));
        if (p[3].y == 0.0) {
            let s = rhoA.x + rhoB.x;
            accel += dv * (mass * 8.0 * p[1].y * dot(dist, grad) / denominator) / (s * s);
        } else if (vr < 0.0) {
            let pi = -p[2].y * p[1].z * 2.0 / (rhoA.x + rhoB.x) * mass * (h * vr / denominator);
            accel -= grad * pi;
        }
        deriv += vec4<f32>(accel, rate);
    }
    let sph = rhoA.w < -0.5 && rhoA.w > -1.5;
    if (sph) {
        deriv += vec4<f32>(p[4].xyz, 0.0);
    }
    var steps = vec2<f32>(0.0);
    if (isFluid(rhoA.w)) {
        // -1 marks the infinite step of a marker without acceleration: a shader
        // may assume that no infinity occurs.
        let a = length(deriv.xyz);
        steps = vec2<f32>(h / (p[1].z + maxVelDiff), select(sqrt(h / a), -1.0, a == 0.0));
    }
    rates[i] = deriv;
    rates[n + i] = vec4<f32>(select(0.0, 1.0, nablaR < p[2].z), nablaR, steps);
}

fn ppstLimit(sum: vec3<f32>, speed: f32) -> vec3<f32> {
    let dt = p[7].z;
    let travel = speed * dt;
    var s = sum * travel;
    let upper = 0.05 * travel;
    let current = length(s);
    if (current > upper) {
        s *= upper / (current + 1e-9);
    }
    return s / dt;
}

@compute @workgroup_size(64)
fn shifting(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    let n = count();
    if (i >= n) {
        return;
    }
    let rhoA = rhoPresMu[i];
    if (!isFluid(rhoA.w)) {
        shift[i] = vec4<f32>(0.0);
        return;
    }
    let method = u32(p[3].w);
    let xsph = (method == 2u || method == 3u || method == 5u) && !(method == 5u && p[4].w != 0.0);
    let ppst = method == 1u || method == 3u;
    let diffusion = method == 4u || method == 5u;
    let h = p[0].x;
    let mass = p[0].z;
    let d0 = p[5].w;
    let posA = position[i].xyz;
    let velA = velocity[i].xyz;
    let radius = p[0].y * h;
    var deltaV = vec3<f32>(0.0);
    var inner = vec3<f32>(0.0);
    // The first entry of the list is the marker itself.
    for (var k = first(i) + 1u; k < first(i + 1u); k++) {
        let j = other(k);
        let rhoB = rhoPresMu[j];
        let fluid = isFluid(rhoB.w);
        if (!fluid && !diffusion) {
            continue;
        }
        let dist = separation(posA, position[j].xyz);
        let dd = dot(dist, dist);
        if (dd > radius * radius) {
            continue;
        }
        let d = sqrt(dd);
        if (xsph && fluid) {
            deltaV += (velocity[j].xyz - velA) * kernelValue(d) / (0.5 * (rhoA.x + rhoB.x));
        }
        if (ppst) {
            let fictitious = d0 * 1.241;
            if (d < 1.25 * fictitious) {
                let delta = (fictitious - d) / fictitious;
                let beta = select(p[6].z, p[6].y, delta > 0.0);
                inner += beta * max(delta, -0.1) * (dist / d);
            }
        }
        if (diffusion) {
            inner += mass / rhoB.x * kernelGradient(dist);
        }
    }
    let speed = length(velA);
    var result = p[6].x * mass * deltaV;
    if (ppst) {
        result += ppstLimit(inner, speed);
    }
    if (diffusion) {
        let afsm = p[7].x;
        let afst = p[7].y;
        // The host requires AFSM > AFST, so the ramp is finite.
        let taper = clamp((rates[n + i].y - afst) / (afsm - afst), 0.0, 1.0);
        result += -p[6].w * h * inner * speed * taper;
    }
    shift[i] = vec4<f32>(result, 0.0);
}

// calcKernelSupport_D: the kernel sums over the neighbor list, which holds the marker itself, plus
// W(0), so the marker counts twice.
@compute @workgroup_size(64)
fn kernelSupport(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= count()) {
        return;
    }
    let w0 = kernelValue(0.0);
    var all = w0;
    var same = w0;
    let kind = rhoPresMu[i].w;
    let posA = position[i].xyz;
    for (var k = first(i); k < first(i + 1u); k++) {
        let j = other(k);
        let w = kernelValue(length(separation(posA, position[j].xyz)));
        all += w;
        if (abs(kind - rhoPresMu[j].w) < 0.001) {
            same += w;
        }
    }
    support[i] = vec4<f32>(all, same, 0.0, 0.0);
}

// The Holmes depth of a marker from its kernel support sums.
fn holmesDepth(s: vec4<f32>) -> f32 {
    let supp = p[0].y * p[0].x;
    let d = supp * (2.0 * (s.x / s.y) - 1.0);
    return select(d, 0.01 * supp, d < 0.0);
}

// InvEos: Tait with the signed seventh root, or isothermal.
fn invEos(pressure: f32) -> f32 {
    let rho0 = p[1].x;
    let c2 = p[1].z * p[1].z;
    if (p[6].x > 0.5) {
        return pressure / c2 + rho0;
    }
    let power = (pressure - p[6].y) / (rho0 * c2 / 7.0) + 1.0;
    let root = rho0 * pow(abs(power), 1.0 / 7.0);
    return select(-root, root, power > 0.0);
}

// The Adami or Holmes extrapolation onto a boundary marker from its fluid neighbors. Fluid markers
// keep their state. A boundary marker without trusted kernel weight gets zero velocity (Holmes:
// the last extrapolation for the granular problem) and zero pressure or stress.
@compute @workgroup_size(64)
fn boundary(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= count()) {
        return;
    }
    let rpm = rhoPresMu[i];
    var vel = velocity[i].xyz;
    var rho = rpm.x;
    var pres = rpm.y;
    var tauD = boundaryIn[3u * i].xyz;
    var tauO = boundaryIn[3u * i + 1u].xyz;
    if (rpm.w > -0.5) {
        let holmes = p[6].z > 0.5;
        let crm = p[6].w > 0.5;
        let posA = position[i].xyz;
        let prescribed = select(vec3<f32>(0.0), vel, rpm.w > 0.5);
        var depthA = 0.0;
        if (holmes) {
            depthA = holmesDepth(support[i]);
        }
        var weight = 0.0;
        var sumP = 0.0;
        var sumV = vec3<f32>(0.0);
        var sumR = vec3<f32>(0.0);
        var sumD = vec3<f32>(0.0);
        var sumO = vec3<f32>(0.0);
        var velNew = vec3<f32>(0.0);
        for (var k = first(i) + 1u; k < first(i + 1u); k++) {
            let j = other(k);
            let b = rhoPresMu[j];
            if (b.w > -0.5) {
                continue;
            }
            let r = separation(posA, position[j].xyz);
            let w = kernelValue(length(r));
            weight += w;
            sumP += b.y * w;
            sumV += velocity[j].xyz * w;
            sumR += r * b.x * w;
            sumD += boundaryIn[3u * j].xyz * w;
            sumO += boundaryIn[3u * j + 1u].xyz * w;
            if (holmes) {
                let ratio = min(depthA / holmesDepth(support[j]), 0.5);
                velNew = (prescribed - velocity[j].xyz) * ratio + prescribed;
            }
        }
        let trusted = weight > 1e-8;
        if (holmes) {
            vel = select(velNew, vec3<f32>(0.0), !trusted && !crm);
        } else {
            vel = select(vec3<f32>(0.0), prescribed * 2.0 - sumV / weight, trusted);
        }
        let g = dot(p[4].xyz - boundaryIn[3u * i + 2u].xyz, sumR);
        if (!crm && trusted) {
            pres = (sumP + g) / weight;
            rho = invEos(pres);
        } else if (!crm) {
            pres = 0.0;
        } else if (trusted) {
            tauD = (sumD - vec3<f32>(g)) / weight;
            tauO = sumO / weight;
        } else {
            tauD = vec3<f32>(0.0);
            tauO = vec3<f32>(0.0);
        }
    }
    boundaryOut[4u * i] = vec4<f32>(vel, 0.0);
    boundaryOut[4u * i + 1u] = vec4<f32>(rho, pres, 0.0, 0.0);
    boundaryOut[4u * i + 2u] = vec4<f32>(tauD, 0.0);
    boundaryOut[4u * i + 3u] = vec4<f32>(tauO, 0.0);
}
`;
