// Generated from rust/gpu/shaders/scm.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// SCM soil contact at hit nodes, in f32. CPU reference in f64:
//   soilContact  the per-hit part of SCMLoader::ComputeContactForcesGpu
//                (src/chrono_vehicle/terrain/SCMTerrainGpu.cpp) and of
//                SCMLoader::ComputeInternalForces (SCMTerrain.cpp):
//                chrono_rs::soil::Node::step
// One invocation per hit. Each invocation reads its own hit and writes only
// its own outputs. The host half (chrono_rs::soil::device) packs the buffers
// and checks the readback; the body force reduction stays on the host.

// Parameters, 12 floats (chrono_rs::soil::device::PARAMETERS):
//   p[0] Bekker k_phi, k_c, n, cohesion
//   p[1] tan(friction angle), Janosi shear scale, unloading stiffness max(elastic, k_phi), damping
//   p[2] dt, hit count, 0, 0
@group(0) @binding(0) var<uniform> p: array<vec4<f32>, 3>;
// Two entries per hit: (sinkage, normal speed, slip speed, patch area),
// then (patch perimeter, plastic sinkage, yield pressure, shear displacement).
@group(0) @binding(1) var<storage, read> hits: array<vec4<f32>>;
// Two entries per hit: (pressure, shear, elastic sinkage, plastic flow), then
// (plastic sinkage, yield pressure, shear displacement, 1 for contact or 0).
@group(0) @binding(2) var<storage, read_write> out: array<vec4<f32>>;

@compute @workgroup_size(64)
fn soilContact(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= u32(p[2].y)) {
        return;
    }
    let a = hits[2u * i];
    let b = hits[2u * i + 1u];
    let sinkage = a.x;
    let plastic = b.y;
    let stiffness = p[1].z;
    var pressure = stiffness * (sinkage - plastic);
    if (pressure < 0.0 || sinkage < 0.0) {
        out[2u * i] = vec4<f32>(0.0);
        out[2u * i + 1u] = vec4<f32>(plastic, b.z, b.w, 0.0);
        return;
    }
    let shear_displacement = b.w + a.z * p[2].x;
    var yield_pressure = b.z;
    var plastic_sinkage = plastic;
    if (pressure > yield_pressure) {
        // Inverse patch width from perimeter and area, as SCMLoader estimates it.
        var inverse_width = 0.0;
        if (a.w >= 1e-6) {
            inverse_width = b.x / (2.0 * a.w);
        }
        var bekker = 0.0;
        if (sinkage > 0.0) {
            bekker = pow(sinkage, p[0].z);
        }
        pressure = (p[0].x + inverse_width * p[0].y) * bekker;
        yield_pressure = pressure;
        plastic_sinkage = sinkage - pressure / stiffness;
    }
    pressure -= a.y * p[1].w;
    // Janosi saturation 1 - exp(-j / K): absolute error about 1e-7 of the
    // Mohr-Coulomb limit, also where the CPU keeps the digits of exp_m1.
    let shear = (p[0].w + pressure * p[1].x) * (1.0 - exp(-shear_displacement / p[1].y));
    out[2u * i] = vec4<f32>(pressure, shear, sinkage - plastic_sinkage, (plastic_sinkage - plastic) / p[2].x);
    out[2u * i + 1u] = vec4<f32>(plastic_sinkage, yield_pressure, shear_displacement, 1.0);
}
`;
