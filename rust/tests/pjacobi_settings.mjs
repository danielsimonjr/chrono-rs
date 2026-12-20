// Rigid Jacobi settings persist independently of solver selection.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const defaults = { maxIterations: 50, omega: 0.2, sharpness: 1, tolerance: 0 };
const settings = { maxIterations: 7, omega: 1, sharpness: 0.5, tolerance: 0.25 };
const dt = 1 / 256;
const anchor = world.addBody({ fixed: true });
const mass = world.addBody({ mass: 1, position: [1, 0, 0] });
world.addDistance(anchor, mass, 1);
world.setVelocity(mass, [1, 0, 0]);

const original = world.checkpoint();
assert.deepEqual(world.jacobiSettings(), defaults);
world.setJacobiSettings({ maxIterations: 100000 });
assert.deepEqual(world.jacobiSettings(), { ...defaults, maxIterations: 100000 });
world.setJacobiSettings(settings);
world.setJacobiSettings({});
assert.deepEqual(world.checkpoint(), original);
world.setJacobiSettings(settings);
const configured = world.checkpoint();
for (const invalid of [
    null, [], "pjacobi", { warmStart: false }, { warmStart: true }, { iterations: 10 },
    { maxIterations: 0 }, { maxIterations: -1 }, { maxIterations: 1.5 }, { maxIterations: 100001 },
    { maxIterations: 2 ** 32 + 1 }, { maxIterations: Infinity }, { omega: 0 }, { omega: 2 },
    { omega: NaN }, { sharpness: 0 }, { sharpness: 1.01 }, { sharpness: Infinity },
    { tolerance: -1 }, { tolerance: NaN }, { tolerance: Infinity }, { tolerance: "0" },
]) {
    assert.throws(() => world.setJacobiSettings(invalid), RangeError);
    assert.deepEqual(world.jacobiSettings(), settings);
    assert.deepEqual(world.checkpoint(), configured);
}

// Setting parameters alone must leave the default solver active.
world.step(dt);
assert.equal(world.jacobiSolveStats(), null);
world.restore(configured);
world.setJointSolver("pjacobi");
assert.deepEqual(world.jacobiSettings(), settings);
const saved = world.checkpoint();
const restored = await createSystem(module);
restored.restore(saved);
assert.deepEqual(restored.jacobiSettings(), settings);
assert.deepEqual(restored.checkpoint(), saved);

// Unit mass on a rod. The residual halves each sweep. Equality with
// the tolerance on sweep 3 does not satisfy the strict stopping test.
for (const system of [world, restored]) {
    system.step(dt);
    assert.deepEqual(system.jacobiSolveStats(), { iterations: 4, maxViolation: 1 / 8, maxDelta: 1 / 16 });
    assert.equal(system.state(mass).velocity[0], 1 / 16);
}
assert.deepEqual(restored.checkpoint(), world.checkpoint());

world.restore(saved);
world.setJacobiSettings({ maxIterations: 1, omega: 0.25 });
assert.deepEqual(world.jacobiSettings(), { ...defaults, maxIterations: 1, omega: 0.25 });
world.step(dt);
assert.equal(world.state(mass).velocity[0], 0.75);
assert.equal(world.jacobiSolveStats().iterations, 1);
world.restore(original);
assert.deepEqual(world.jacobiSettings(), defaults);
assert.deepEqual(world.checkpoint(), original);
