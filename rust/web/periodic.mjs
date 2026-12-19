// A weak compression pulse travels along a periodic line of SPH particles.
// Compare viscosity acting on approaching pairs with an inviscid control.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const count = 20, spacing = 0.06, length = count * spacing;
const h = 0.05, mass = 0.25, restDensity = 1000, soundSpeed = 20;
async function train(artificialViscosity) {
    const fluid = await createFluid(source, {
        h, mass, restDensity, soundSpeed, eos: "tait", artificialViscosity,
        periodic: { min: [0, -0.5, -0.5], max: [length, 0.5, 0.5], axes: [true, false, false] },
    });
    // Add a right-going acoustic disturbance (Δρ/ρ₀ = Δv/c) just before
    // the seam. All particles also share a 1 m/s drift.
    for (let i = 0; i < count; ++i) {
        const dv = i < count - 3 ? 0 : i === count - 2 ? 0.2 : 0.1;
        fluid.addParticle([(i + 0.5) * spacing, 0, 0], [1 + dv, 0, 0], restDensity * (1 + dv / soundSpeed));
    }
    return fluid;
}

// Advance to a common output time, shortening the last substep to land on it.
function advance(fluid, target) {
    let dt = 0;
    while (target - fluid.time > 1e-15) {
        const remaining = target - fluid.time;
        const { recommended } = fluid.timeStepLimits();
        dt = fluid.stepAdaptive(remaining);
        assert.equal(dt, Math.min(remaining, recommended));
    }
    return dt;
}

function densityRange(fluid) {
    const particles = Array.from({ length: count }, (_, i) => fluid.particle(i));
    assert.ok(particles.every(p => p.position[0] >= 0 && p.position[0] < length));
    const momentum = particles.reduce((sum, p) => sum + mass * p.velocity[0], 0);
    assert.ok(Math.abs(momentum - mass * (count + 0.4)) < 1e-10);
    const densities = particles.map(p => p.density);
    return Math.max(...densities) - Math.min(...densities);
}

const fluid = await train(0.1), control = await train(0);
console.log("time_s,last_dt_s,courant_s,acceleration_s,recommended_s,probe_travel_m,probe_vx_m_s," +
    "probe_density_kg_m3,neighbor_density_kg_m3,density_range_kg_m3,inviscid_range_kg_m3");
for (let i = 0; i <= 40; ++i) {
    const target = i * 0.002;
    const dt = advance(fluid, target);
    advance(control, target);
    const { courant, acceleration, recommended } = fluid.timeStepLimits();
    assert.equal(recommended, 0.3 * Math.min(courant, acceleration));
    if (i === 0) {
        // Only nearest neighbors lie within 2h. Their largest speed
        // difference is 0.1 m/s, projected and regularized for the CFL test.
        const radial = h * 0.1 * spacing / (spacing ** 2 + 0.01 * h ** 2);
        assert.ok(Math.abs(courant - h / (soundSpeed + radial)) < 1e-12);
    }
    const probe = fluid.particle(count - 1), neighbor = fluid.particle(0);
    // Travel stays below half a period. Use the nearest image across x = 0.
    const dx = probe.position[0] - (count - 0.5) * spacing;
    const travel = dx - length * Math.round(dx / length);
    const spread = densityRange(fluid), inviscid = densityRange(control);
    console.log([fluid.time, dt, courant, acceleration, recommended, travel, probe.velocity[0],
        probe.density, neighbor.density, spread, inviscid].map(v => v.toFixed(12)).join(","));
    // The pulse reaches the neighbor before the tagged particle wraps.
    if (i === 5) assert.ok(neighbor.density > restDensity + 5 && probe.position[0] > length / 2);
    if (i === 40) assert.ok(probe.position[0] < length / 2 && travel > 0 && spread < inviscid);
}
