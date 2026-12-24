// Rigid APGD settings and stopping behavior across solver changes and restarts.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const dt = 1 / 256;
const anchor = world.addBody({ fixed: true });
const mass = world.addBody({ mass: 1, position: [1, 0, 0] });
world.addDistance(anchor, mass, 1);
world.setVelocity(mass, [1, 0, 0]);

const defaults = { maxIterations: 50, tolerance: 0 };
const settings = { maxIterations: 7, tolerance: 1e-9 };
const original = world.checkpoint();
assert.deepEqual(world.apgdSettings(), defaults);
world.setApgdSettings({ maxIterations: 100000 });
assert.deepEqual(world.apgdSettings(), { maxIterations: 100000, tolerance: 0 });
world.setApgdSettings();
assert.deepEqual(world.checkpoint(), original);

world.setJointSolver("pjacobi");
world.setJacobiSettings({ maxIterations: 1, omega: 0.25 });
const jacobi = world.jacobiSettings();
world.setApgdSettings(settings);
const configured = world.checkpoint();
for (const invalid of [
    null, [], "apgd", { warmStart: false }, { warmStart: true }, { iterations: 5 },
    { omega: 1 }, { sharpness: 1 }, { maxIterations: 0 }, { maxIterations: -1 },
    { maxIterations: 1.5 }, { maxIterations: 100001 }, { maxIterations: 2 ** 32 + 1 },
    { maxIterations: Infinity }, { maxIterations: "7" }, { tolerance: "0" },
    { tolerance: -1 }, { tolerance: NaN }, { tolerance: Infinity },
]) {
    assert.throws(() => world.setApgdSettings(invalid), RangeError);
    assert.deepEqual(world.apgdSettings(), settings);
    assert.deepEqual(world.checkpoint(), configured);
}

// Configuring APGD leaves Jacobi active. One relaxed sweep removes 1/4 of
// the speed along the rod.
world.step(dt);
assert.equal(world.apgdSolveStats(), null);
assert.equal(world.jacobiSolveStats().iterations, 1);
assert.equal(world.state(mass).velocity[0], 0.75);
world.restore(configured);
assert.deepEqual(world.apgdSettings(), settings);
world.setJointSolver("apgd");
const saved = world.checkpoint();
const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.checkpoint(), saved);

// Unit mass gives a unit Schur diagonal. The first trial exactly satisfies
// the rod constraint, so positive tolerance reports iteration index zero.
for (const system of [world, replay]) {
    assert.deepEqual(system.apgdSettings(), settings);
    assert.deepEqual(system.jacobiSettings(), jacobi);
    system.step(dt);
    assert.equal(system.jacobiSolveStats(), null);
    assert.deepEqual(system.apgdSolveStats(), { iterations: 0, residual: 0, converged: true });
    assert.equal(system.state(mass).velocity[0], 0);
}
assert.deepEqual(world.checkpoint(), replay.checkpoint());

// Omitted fields return to defaults. Strict zero tolerance exhausts the
// budget even though the first trial again has zero residual.
world.restore(saved);
world.setApgdSettings({ maxIterations: 7 });
assert.deepEqual(world.apgdSettings(), { maxIterations: 7, tolerance: 0 });
world.step(dt);
assert.deepEqual(world.apgdSolveStats(), { iterations: 7, residual: 0, converged: false });
assert.equal(world.state(mass).velocity[0], 0);
world.restore(original);
assert.deepEqual(world.apgdSettings(), defaults);
assert.deepEqual(world.checkpoint(), original);
