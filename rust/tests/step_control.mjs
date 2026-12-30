import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSpringNetwork } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("step-control.csv", import.meta.url), "utf8");
const rows = table.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 128);
for (const hhtAlpha of [0, -0.2]) {
    const net = await createSpringNetwork(module, {
        masses: [1], springs: [{ a: 0, stiffness: 30, cubic: 1e5, damping: 0.5 }],
        hhtAlpha, tolerance: 1e-10, maxIterations: 4,
    });
    net.initialize({ velocity: [2] });
    const before = net.state();
    for (const bad of [{ stepSize: -1 }, { successfulSteps: 2 ** 32 }, { relativeTolerance: -1 },
        { minStep: 0.05 }, { maxAttempts: 2 }, { maxAttempts: 257 }]) {
        assert.throws(() => net.stepControlled(0.0625, [0], bad), RangeError);
        assert.deepEqual(net.state(), before);
    }
    let control = { relativeTolerance: 1e-6 };
    for (let i = 0; i < 64; ++i) {
        const [alpha, time, x, v, a, h, streak, iterations] = rows.shift();
        control = net.stepControlled(0.0625, [0], control);
        const state = net.state();
        assert.equal(alpha, hhtAlpha);
        assert.equal(time, state.time);
        assert.equal(control.stepSize, h);
        assert.equal(control.successfulSteps, streak);
        assert.equal(control.iterations, iterations);
        if (i === 0) assert.deepEqual([control.accepted, control.rejected], [2, 1]);
        assert.ok(Math.abs(state.displacement[0] - x) < 1e-9);
        assert.ok(Math.abs(state.velocity[0] - v) < 1e-9);
        assert.ok(Math.abs(state.acceleration[0] - a) < 1e-9);
    }
}

const drift = await createSpringNetwork(module, { masses: [1], springs: [] });
drift.step(2 ** 52);
assert.equal(drift.stepControlled(1.4, [1], { stepSize: 0.35 }).accepted, 4);
assert.ok(Math.abs(drift.state().velocity[0] - 0.7) < 1e-14);

// Compare the two accepted solves with an independent linear load ramp,
// both with a short tail and with room for the full first step.
for (const [dt, first, load] of [[0.025, 0.0125, 0.5], [0.03125, 0.02, 0.64]]) {
    const net = await createSpringNetwork(module, {
        masses: [1], springs: [{ a: 0, stiffness: 30, cubic: 1e5, damping: 0.5 }],
        hhtAlpha: -0.2, tolerance: 1e-10, maxIterations: 4,
    });
    net.initialize({ velocity: [2] });
    const result = net.stepControlled(dt, [1], { stepSize: 0.01, successfulSteps: 5 });
    assert.deepEqual([result.accepted, result.rejected, result.stepSize], [2, 0, 0.02]);
    const trial = net.state();
    assert.equal(trial.time, dt);
    net.initialize({ velocity: [2] });
    net.step(first, [load]);
    net.step(dt - first, [1]);
    assert.ok(Math.abs(net.state().displacement[0] - trial.displacement[0]) < 1e-10);
}
