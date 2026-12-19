// A periodic lattice drifts at 1 m/s. Opposite neighbors have equal
// pressure, so the alternating X layers retain their density difference
// until a correction runs. Compare two corrections every five RK2 steps.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const side = 6, spacing = 1 / 16, length = side * spacing, interval = 5;
const restDensity = 1000, mass = restDensity * spacing ** 3, soundSpeed = 10;
async function block(densityReinit) {
    const fluid = await createFluid(source, {
        h: 0.06, mass, restDensity, soundSpeed, viscosity: 0, densityReinit,
        periodic: { min: [0, 0, 0], max: [length, length, length] },
    });
    for (let z = 0; z < side; ++z) {
        for (let y = 0; y < side; ++y) {
            for (let x = 0; x < side; ++x) {
                const p = [x, y, z].map(i => (i + 0.5) * spacing);
                fluid.addParticle(p, [0, 1, 0], x % 2 ? 995 : 1005);
            }
        }
    }
    return fluid;
}

function sample(fluid) {
    const { density, pressure } = fluid.particle(0);
    assert.ok(Math.abs(pressure - soundSpeed ** 2 * (density - restDensity)) < 1e-9);
    return { density, pressure, gap: Math.abs(density - fluid.particle(1).density) };
}

const control = await block(), filtered = await block({ method: "shepard", interval }), summed = await block();
let previous, prediction;
console.log("time_s,corrected,control_gap_kg_m3,shepard_gap_kg_m3,sum_gap_kg_m3,shepard_kg_m3,sum_kg_m3," +
    "shepard_pressure_Pa,shepard_if_applied_kg_m3,sum_if_applied_kg_m3,position_divergence");
for (let step = 0; step <= 40; ++step) {
    const due = step > 0 && step % interval === 0;
    if (step) for (const fluid of [control, filtered, summed]) fluid.step(1 / 1024);
    if (due) assert.equal(summed.reinitializeDensity("summation"), side ** 3);
    const a = sample(control), b = sample(filtered), c = sample(summed);
    // The geometry translates rigidly, so the last diagnostic predicts
    // the density on the next scheduled update.
    if (step) {
        assert.ok(Math.abs(b.density - (due ? prediction.shepardDensity : previous)) < 1e-8);
        if (due) assert.ok(Math.abs(c.density - prediction.summedDensity) < 1e-8);
    }
    previous = b.density;
    prediction = filtered.fluidDiagnostics({ spacing })[0];
    assert.ok(prediction.fluidNeighbors === 26 && prediction.boundaryNeighbors === 0 && !prediction.freeSurface);
    assert.ok(Math.abs(a.gap - 10) < 1e-8);
    if (step === 40) assert.ok(b.gap < 0.001 && c.gap < 1e-8);
    console.log([control.time, Number(due), a.gap, b.gap, c.gap, b.density, c.density, b.pressure,
        prediction.shepardDensity, prediction.summedDensity, prediction.positionDivergence]
        .map(v => v.toFixed(12)).join(","));
}
