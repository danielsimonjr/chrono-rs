// Replay frictional sphere and wall contacts from native checkpoints.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { resumeDem } from "../web/chrono.mjs";

const [modulePath, directory] = process.argv.slice(2);
const source = await WebAssembly.compile(await readFile(modulePath));
const load = async name => resumeDem(source, await readFile(join(directory, name)));
const state = s => [...s.snapshot(), ...s.angularVelocity(0), ...s.angularVelocity(1), ...s.wallForces()];
for (const mode of ["single", "multi", "rolling", "material", "attraction", "sphere"]) {
    const sim = await load(`grains-${mode}-start.bin`);
    const expected = await load(`grains-${mode}-end.bin`);
    if (mode === "sphere") {
        assert.equal(sim.sphereCount, 1);
        assert.ok(sim.sphere(0).force[2] > 0 && Math.hypot(...sim.sphere(0).torque) > 0);
    } else {
        assert.ok(sim.angularVelocity(1)[2] < 0);
    }
    await sim.step(0.0001, 100);
    assert.equal(sim.time, expected.time);
    if (mode === "sphere") {
        for (const field of ["center", "velocity", "angularVelocity", "force", "torque"]) {
            sim.sphere(0)[field].forEach((value, i) => {
                assert.ok(Math.abs(value - expected.sphere(0)[field][i]) < 1e-9, field);
            });
        }
    }
    const reference = state(expected);
    state(sim).forEach((x, i) => assert.ok(Math.abs(x - reference[i]) < 1e-9, `component ${i} differs`));
}

const empty = await load("grains-empty-start.bin");
const end = await load("grains-empty-end.bin");
assert.equal(empty.snapshot().length, 0);
await empty.step(0.001);
await empty.step(0.001, 4);
assert.equal(empty.time, end.time);
assert.deepEqual(empty.sphere(0), end.sphere(0));
const saved = empty.checkpoint();
await assert.rejects(empty.step(1e200, 2), RangeError);
assert.deepEqual(empty.checkpoint(), saved);
assert.equal(empty.time, end.time);
