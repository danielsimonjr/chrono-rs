// Compare an isolated 4 x 4 x 4 fluid cluster with and without the
// delta-SPH and XSPH coefficients from demo_FSI-SPH_ObjectDrop.cpp.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const h = 0.05, mass = 0.125, dt = 0.00005; // dt = 0.02 h / sound speed
async function cluster(deltaSph, xsph) {
    const fluid = await createFluid(source, { h, mass, restDensity: 1000, soundSpeed: 20,
        viscosity: 1, eos: "tait", deltaSph, xsph });
    // Alternate density and velocity between adjacent particles. The total
    // momentum starts at zero and there are no external forces.
    for (let z = -1; z <= 2; ++z) {
        for (let y = -1; y <= 2; ++y) {
            for (let x = -1; x <= 2; ++x) {
                const sign = (x + y + z) % 2 === 0 ? 1 : -1;
                fluid.addParticle([x * h, y * h, z * h], [sign * 0.08, 0, 0], 1000 + sign * 5);
            }
        }
    }
    return fluid;
}

function sample(fluid) {
    const particles = Array.from({ length: 64 }, (_, i) => fluid.particle(i));
    const density = particles.map(p => p.density);
    const momentum = [0, 1, 2].map(j => particles.reduce((sum, p) => sum + mass * p.velocity[j], 0));
    assert.ok(Math.hypot(...momentum) < 1e-12);
    // Particle 21 starts at the origin. XSPH blends the velocity used to
    // advance position, so record displacement and physical velocity separately.
    const probe = particles[21];
    return [Math.max(...density) - Math.min(...density), probe.density, probe.position[0], probe.velocity[0]];
}

const baseline = await cluster(0, 0), stabilized = await cluster(0.1, 0.5);
console.log("time_s,base_range_kg_m3,base_density_kg_m3,base_x_m,base_vx_m_s," +
    "stable_range_kg_m3,stable_density_kg_m3,stable_x_m,stable_vx_m_s");
for (let i = 0; i <= 200; ++i) {
    if (i) {
        baseline.step(dt);
        stabilized.step(dt);
    }
    if (i % 5) continue;
    const a = sample(baseline), b = sample(stabilized);
    console.log([baseline.time, ...a, ...b].map(v => v.toFixed(12)).join(","));
    if (i === 200) {
        assert.ok(b[0] < a[0] && b[0] < 10); // smaller than the initial density range
        assert.ok(b[2] > 0 && b[2] < a[2]);
    }
}
