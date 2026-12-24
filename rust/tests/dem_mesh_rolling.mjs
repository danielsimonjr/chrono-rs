// C++ host arithmetic on the single triangle from testing/dem/one_facet.obj.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = await readFile(new URL("./dem-mesh-rolling.csv", import.meta.url), "utf8");
const options = {
    radius: 0.5, mass: Math.PI, stiffness: 1e11, damping: 1e4,
    gravity: [0, 0, -980], min: [-10, -10, -5], max: [10, 10, 5],
    friction: { mode: "multi", coefficient: 0.2, stiffness: 1e7, damping: 1e4 },
    meshes: [{ positions: [-5, -5, 0, 5, -5, 0, 5, 5, 0], indices: [0, 1, 2], mass: 100 }],
    particles: [{ position: [1, -1, 0.5], velocity: [1, 0, 0] }],
};
for (const mesh of [null, -1, Infinity, NaN, "0"]) {
    await assert.rejects(createDem(source, { ...options, rollingResistance: { mesh } }), RangeError);
}
// Validation precedes adapter selection, so this also runs without a GPU.
// Nonzero doubles can round to zero, flush as subnormals, or overflow in f32.
for (const key of ["mesh", "wall", "pair"]) {
    for (const value of [2 ** -151, 2 ** -140, 2 ** 128]) {
        const rollingResistance = { [key]: value };
        await assert.rejects(createDem(source, { ...options, backend: "webgpu", rollingResistance }),
            /Invalid float32 DEM rolling resistance/);
    }
}
const tiny = await createDem(source, { ...options, rollingResistance: { mesh: 2 ** -151 } });
const stored = tiny.checkpoint();
const off = await createDem(source, { ...options, rollingResistance: { mesh: 0 } });
assert.notDeepEqual(stored, off.checkpoint());
assert.deepEqual((await resumeDem(source, stored)).checkpoint(), stored);

const dt = 1e-4;
let sim = await createDem(source, { ...options, rollingResistance: { wall: 0.2, mesh: 0.0008 } });
let step = 0, settled;
const peak = Array(11).fill(0);
for (const row of rows.trim().split("\n")) {
    const expected = row.split(",").map(Number);
    const next = expected[0];
    await sim.step(dt, next - step);
    step = next;
    const { position, velocity } = sim.particle(0);
    const spin = sim.angularVelocity(0);
    assert.ok(spin[0] === 0 && spin[2] === 0);
    const ke = 50 * Math.hypot(...velocity) ** 2 + 5 * spin[1] ** 2;
    const actual = [step, sim.time, ...position, ...velocity, spin[1], ke, -sim.mesh(0).force[2]];
    assert.equal(expected.length, actual.length);
    actual.forEach((x, i) => {
        peak[i] = Math.max(peak[i], Math.abs(x - expected[i]));
        assert.ok(peak[i] < (i === 10 ? 2e-6 : 1e-10), `step ${step} field ${i}: ${x} vs ${expected[i]}`);
    });
    if (sim.time > 0.1 && ke < 1e-3) settled ??= step;
    if (step === 5000) sim = await resumeDem(source, sim.checkpoint());
}
assert.equal(settled, 12690);
assert.equal(step, settled);
console.log({ settled, peak });
