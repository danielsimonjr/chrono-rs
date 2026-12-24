// From the repository root after a release WebAssembly build:
// cargo run --example checkpoint -- save target/native.bin
// node rust/tests/checkpoint.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm target/native.bin target/wasm.bin
// cargo run --example checkpoint -- verify target/wasm.bin
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const [wasm, input, output] = process.argv.slice(2);
assert(wasm && input && output, "expected Wasm module, input and output checkpoint paths");
const world = await createSystem(await readFile(wasm));
world.addBody({ position: [10, 0, 0] });
const bytes = await readFile(input);
world.restore(bytes);
const dt = 0.005;
const motorTorque = time => 1.5 * 16 * (time - dt) + 0.25 * 16 - 0.5 + 9.81 * 0.05;
assert(Math.abs(world.time - 1.2) < 1e-12);
assert(Math.abs(world.driveReaction(1) - motorTorque(world.time)) < 1e-8);
assert.deepEqual(world.state(0).position, [0, 0, 0]);
assert.throws(() => world.state(5));
assert(Math.abs(world.state(3).position[2] + 0.04 * world.time) < 1e-9);

// A truncated snapshot must leave the current world and pending loads intact.
const saved = world.checkpoint();
assert(saved instanceof Uint8Array);
assert.throws(() => world.restore(bytes.subarray(0, bytes.length - 1)));
assert.deepEqual(world.checkpoint(), saved);

for (let i = 0; i < 60; ++i) {
    world.step(dt);
    assert(Math.abs(world.state(4).position[1] - 0.05 * 16 * world.time) < 1e-9, "rack lift");
    // Bound the force error by the change in velocity residual across
    // two steps for the 1 kg rack (solver tolerance 1e-10 m/s).
    assert(Math.abs(world.driveReaction(5) + 9.81) < 2e-10 / dt, "rack force");
    assert(Math.abs(world.state(3).position[2] + 0.04 * world.time) < 1e-9, "screw travel");
    assert(Math.abs(world.driveReaction(1) - motorTorque(world.time)) < 1e-8, "torsion winding lost");
}
assert(Math.abs(world.state(1).angularVelocity[2] - 16) < 1e-9);
assert(Math.abs(world.time - 1.5) < 1e-12);
world.applyTorque(2, [0, 0, -7]);
const result = world.checkpoint();
world.reset();
await writeFile(output, result);
