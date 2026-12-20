// Chrono's sequential sweeps have their own settings, distinct from Jacobi and legacy PSOR.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const defaults = { maxIterations: 50, omega: 1, sharpness: 1, tolerance: 0 };
const settings = { ...defaults, maxIterations: 1, sharpness: 0.5 };
const dt = 1 / 256;
const anchor = world.addBody({ fixed: true });
const first = world.addBody({ position: [1, 0, 0], mass: 1 });
const second = world.addBody({ position: [2, 0, 0], mass: 1 });
world.addDistance(anchor, first, 1);
world.addDistance(first, second, 1);
world.setVelocity(first, [1, 0, 0]);

const original = world.checkpoint();
assert.deepEqual(world.chronoPsorSettings(), defaults);
assert.equal(world.chronoPsorSolveStats(), null);
world.setChronoPsorSettings({ maxIterations: 100000 });
assert.deepEqual(world.chronoPsorSettings(), { ...defaults, maxIterations: 100000 });
world.setChronoPsorSettings();
assert.deepEqual(world.checkpoint(), original);

world.setJointSolver("psor");
world.setChronoPsorSettings(settings);
world.setJacobiSettings({ maxIterations: 1, omega: 1 });
const configured = world.checkpoint();
for (const invalid of [
    null, [], "chrono-psor", { warmStart: false }, { warmStart: true }, { iterations: 10 },
    { maxIterations: 0 }, { maxIterations: -1 }, { maxIterations: 1.5 }, { maxIterations: 100001 },
    { maxIterations: 2 ** 32 + 1 }, { maxIterations: Infinity }, { omega: 0 }, { omega: 2 },
    { omega: NaN }, { sharpness: 0 }, { sharpness: 1.01 }, { sharpness: Infinity },
    { tolerance: -1 }, { tolerance: NaN }, { tolerance: Infinity }, { tolerance: "0" },
]) {
    assert.throws(() => world.setChronoPsorSettings(invalid), RangeError);
    assert.deepEqual(world.checkpoint(), configured);
}
for (const invalid of ["chronoPsor", ["chrono-psor"], null, "constructor"]) {
    assert.throws(() => world.setJointSolver(invalid), RangeError);
    assert.deepEqual(world.checkpoint(), configured);
}
world.step(dt);
assert.equal(world.chronoPsorSolveStats(), null);
world.restore(configured);
assert.deepEqual(world.chronoPsorSettings(), settings);
world.setJointSolver("chrono-psor");
const saved = world.checkpoint();
const restored = await createSystem(module);
restored.restore(saved);
assert.deepEqual(restored.checkpoint(), saved);

// The first rod reduces v1 from 1 to 1/2. The second rod sees the new
// speed immediately and transfers (1/2) * (1/2) / 2 to the other mass.
for (const system of [world, restored]) {
    assert.deepEqual(system.chronoPsorSettings(), settings);
    assert.deepEqual(system.jacobiSettings(), { ...defaults, maxIterations: 1 });
    system.step(dt);
    assert.equal(system.state(first).velocity[0], 3 / 8);
    assert.equal(system.state(second).velocity[0], 1 / 8);
    const stats = { iterations: 1, maxViolation: 1, maxDelta: 0.5 };
    assert.deepEqual(system.chronoPsorSolveStats(), stats);
    assert.equal(system.jacobiSolveStats(), null);
    assert.equal(system.apgdSolveStats(), null);
    assert.equal(system.contactSolveStats(), null);
    assert.throws(() => system.step(-dt), RangeError);
    assert.deepEqual(system.chronoPsorSolveStats(), stats);
}
assert.deepEqual(restored.checkpoint(), world.checkpoint());

// A half-relaxed sweep produces the same velocities with sharpness restored to one.
world.restore(saved);
world.setChronoPsorSettings({ maxIterations: 1, omega: 0.5 });
assert.deepEqual(world.chronoPsorSettings(), { ...defaults, maxIterations: 1, omega: 0.5 });
world.step(dt);
assert.equal(world.state(first).velocity[0], 3 / 8);
assert.equal(world.state(second).velocity[0], 1 / 8);

// Equality with tolerance does not stop a sweep, and zero requests the full budget.
for (const [tolerance, iterations] of [[1, 2], [0, 7]]) {
    world.restore(saved);
    assert.equal(world.chronoPsorSolveStats(), null);
    world.setChronoPsorSettings({ maxIterations: 7, tolerance });
    world.step(dt);
    assert.deepEqual(world.chronoPsorSolveStats(), { iterations, maxViolation: 0, maxDelta: 0 });
    assert.equal(world.state(first).velocity[0], 0);
    assert.equal(world.state(second).velocity[0], 0);
}

world.restore(saved);
world.setJointSolver("pjacobi");
world.step(dt);
assert.equal(world.state(first).velocity[0], -0.5);
assert.equal(world.state(second).velocity[0], 0.5);
assert.equal(world.chronoPsorSolveStats(), null);
world.restore(original);
assert.deepEqual(world.chronoPsorSettings(), defaults);
assert.deepEqual(world.checkpoint(), original);
