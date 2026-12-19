// The periodic solution u_x(y,t) = U sin(k y) exp(-nu k² t) has zero net
// momentum and no transverse flow. Compare the default laminar operator
// with Chrono's consistent gradient and Laplacian on the same coarse grid.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const side = 6, spacing = 1 / 128, length = side * spacing, k = 2 * Math.PI / length;
const restDensity = 1000, mass = restDensity * spacing ** 3, viscosity = 1, nu = viscosity / restDensity;
const speed = 0.001;
async function wave(consistency) {
    const fluid = await createFluid(source, {
        h: spacing, mass, restDensity, soundSpeed: 1, viscosity, consistency,
        periodic: { min: [0, 0, 0], max: [length, length, length] },
    });
    for (let z = 0; z < side; ++z) {
        for (let y = 0; y < side; ++y) {
            for (let x = 0; x < side; ++x) {
                const p = [x, y, z].map(i => (i + 0.5) * spacing);
                fluid.addParticle(p, [speed * Math.sin(k * p[1]), 0, 0]);
            }
        }
    }
    return fluid;
}

function sample(fluid, reference) {
    const momentum = [0, 0, 0], scale = side ** 3 * speed;
    let mode = 0, transverse = 0;
    for (let i = 0; i < side ** 3; ++i) {
        const { position, velocity } = fluid.particle(i);
        for (let j = 0; j < 3; ++j) momentum[j] += mass * velocity[j];
        mode += velocity[0] * Math.sin(k * position[1]);
        transverse = Math.max(transverse, Math.hypot(velocity[1], velocity[2]));
    }
    const amplitude = 2 * mode / scale;
    assert.ok(Math.hypot(...momentum) < 1e-6 * mass * scale);
    assert.ok(transverse < 0.01 * speed);
    assert.ok(Math.abs(amplitude - reference) < 0.05);
    return [amplitude, transverse];
}

const control = await wave(), corrected = await wave({ spacing });
// At t = 0 the corrected Laplacian couples only adjacent Y layers, giving
// the centered second difference. The particle at y = 1.5 h is a crest.
const crest = corrected.fluidDiagnostics({ spacing })[side];
const discreteK = 2 * Math.sin(0.5 * k * spacing) / spacing;
const [ax, ay, az] = crest.acceleration;
assert.ok(!crest.freeSurface && crest.fluidNeighbors === 26);
assert.ok(Math.hypot(ax + nu * discreteK ** 2 * speed, ay, az) < 1e-8);
assert.ok(Math.abs(crest.densityRate) < 1e-9);

console.log("time_s,continuum_fraction,default_fraction,consistent_fraction,default_max_transverse_m_s,consistent_max_transverse_m_s");
for (let step = 0; step <= 40; ++step) {
    if (step) for (const fluid of [control, corrected]) fluid.step(1 / 1024);
    const reference = Math.exp(-nu * k * k * control.time);
    const [a, ayz] = sample(control, reference), [b, byz] = sample(corrected, reference);
    if (step === 40) assert.ok(Math.abs(a - b) > 0.001);
    console.log([control.time, reference, a, b, ayz, byz].map(v => v.toFixed(12)).join(","));
}
