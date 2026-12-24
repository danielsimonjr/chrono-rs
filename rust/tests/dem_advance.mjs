// SetFixedStepSize, GetFixedStepSize and AdvanceSimulation(duration) through
// Wasm, on the scene of rust/tests/dem_advance.rs. Exact.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const options = { radius: 0.5, mass: 1, stiffness: 1e4, damping: 2, gravity: [0, 0, -9.81], min: [-2, -2, 0],
    max: [2, 2, 4], particles: [{ position: [0, 0, 1], velocity: [0.5, 0, 0] }] };
const sim = await createDem(module, options);
const manual = await createDem(module, options);
assert.equal(sim.fixedStepSize, Math.fround(1e-4));
sim.setFixedStepSize(1e-3);
manual.setFixedStepSize(1e-3);
const dt = Math.fround(1e-3);
assert.equal(sim.fixedStepSize, dt);
for (const bad of [0, -1, NaN, 1e-50, 1e40]) assert.throws(() => sim.setFixedStepSize(bad), RangeError);
assert.equal(sim.fixedStepSize, dt);
assert.equal(await sim.advance(0.0104), 10 * dt);
for (let k = 0; k < 10; k++) await manual.step(dt);
assert.deepEqual(sim.checkpoint(), manual.checkpoint());
for (const bad of [-1e-3, NaN, Infinity, 4097 * dt]) await assert.rejects(sim.advance(bad), RangeError);
assert.equal(await sim.advance(0), 0);
assert.deepEqual(sim.checkpoint(), manual.checkpoint());
assert.equal((await resumeDem(module, sim.checkpoint())).fixedStepSize, dt);
console.log("dem_advance.mjs passed");
