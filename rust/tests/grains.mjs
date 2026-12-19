// Replay frictional sphere and wall contacts from native checkpoints.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { resumeDem } from "../web/chrono.mjs";

const [modulePath, directory] = process.argv.slice(2);
const source = await WebAssembly.compile(await readFile(modulePath));
const load = async name => resumeDem(source, await readFile(join(directory, name)));
const state = s => [...s.snapshot(), ...s.angularVelocity(0), ...s.angularVelocity(1), ...s.wallForces()];
for (const mode of ["single", "multi", "rolling", "material", "attraction"]) {
    const sim = await load(`grains-${mode}-start.bin`);
    const expected = await load(`grains-${mode}-end.bin`);
    assert.ok(sim.angularVelocity(1)[2] < 0);
    await sim.step(0.0001, 100);
    assert.equal(sim.time, expected.time);
    const reference = state(expected);
    state(sim).forEach((x, i) => assert.ok(Math.abs(x - reference[i]) < 1e-9, `component ${i} differs`));
}
