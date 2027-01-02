import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderPendulum, createSliderAssembly, createSpringNetwork } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function rows(name) {
    const table = await readFile(new URL(name, import.meta.url), "utf8");
    return table.trim().split("\n").map(row => row.split(",").map(Number));
}
const policy = (frame, maxSuccessIterations = 5) => ({
    enabled: frame > 4, acceptTerminated: true, maxSuccessIterations,
    requiredSuccessfulSteps: 2, increaseFactor: 1.5, decreaseFactor: 0.375,
});
const close = (x, y, limit) => assert.ok(Math.abs(x - y) < limit, `${x} vs ${y}, limit ${limit}`);

const oscillations = await rows("step-control-policy.csv");
for (const hhtAlpha of [0, -0.2]) {
    const net = await createSpringNetwork(source, {
        masses: [1], springs: [{ a: 0, stiffness: 30, cubic: 1e5, damping: 0.5 }],
        hhtAlpha, tolerance: 1e-10, maxIterations: 4,
    });
    net.initialize({ velocity: [2] });
    const before = net.state();
    let control = { relativeTolerance: 1e-6, policy: policy(1, 4) };
    assert.throws(() => net.stepControlled(0.0625, [0],
        { ...control, policy: { ...control.policy, acceptTerminated: false } }), RangeError);
    assert.deepEqual(net.state(), before);
    let terminated = 0;
    for (let frame = 1; frame <= 20; ++frame) {
        if (frame === 5) control.policy.enabled = true;
        control = net.stepControlled(0.0625, [0], control);
        assert.deepEqual(control.policy, policy(frame, 4));
        terminated += control.terminated;
        const state = net.state();
        const r = oscillations.shift();
        assert.equal(r.length, 9);
        assert.deepEqual(r.slice(0, 2), [hhtAlpha, state.time]);
        assert.deepEqual(r.slice(5), [control.stepSize, control.successfulSteps, control.iterations, terminated]);
        close(state.displacement[0], r[2], 1e-12);
        close(state.velocity[0], r[3], 1e-10);
        close(state.acceleration[0], r[4], 1e-9);
    }
}
assert.equal(oscillations.length, 0);

const reduced = await rows("slider-control-policy.csv");
const full = await rows("slider-assembly-policy.csv");
const settings = { relativeTolerance: 1e-5, stateTolerance: 1e-8, multiplierTolerance: 1e-8 };
const dt = 1 / 32;
for (const [joint, alpha] of [[null, -0.2], [null, -0.1], ["lock", -0.2], ["mate", -0.2]]) {
    const model = joint
        ? await createSliderAssembly(source, { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true })
        : await createSliderPendulum(source, { alpha });
    const before = model.state();
    const counts = model.counts?.();
    for (const invalid of [null, [], { acceptTerminated: false, enabled: false }, { enabled: 1 },
        { acceptTerminated: 1 }, { maxSuccessIterations: 1.5 }, { maxSuccessIterations: 2 ** 31 },
        { requiredSuccessfulSteps: 0 }, { increaseFactor: 1 }, { decreaseFactor: 0 },
        { decreaseFactor: Infinity }, { increaseFactor: NaN }, { unknown: 1 }]) {
        assert.throws(() => model.stepControlled(dt, { ...settings, maxIterations: 2, policy: invalid }), RangeError);
        assert.deepEqual(model.state(), before);
        assert.deepEqual(model.counts?.(), counts);
        if (joint) assert.equal(model.numTerminated, 0);
    }
    let control = settings;
    let terminated = 0;
    for (let frame = 1; frame <= 18; ++frame) {
        const stiffness = frame >= 7 && frame <= 12 ? 8000 : 10;
        control = model.stepControlled(dt,
            { ...control, policy: policy(frame), maxIterations: frame <= 4 ? 2 : 6, stiffness });
        terminated += control.terminated;
        assert.deepEqual(model.state(), control.substeps.at(-1));
        for (const s of control.substeps) {
            const r = (joint ? full : reduced).shift();
            const offset = joint ? 4 : 1;
            assert.equal(r.length, joint ? 64 : 26);
            assert.deepEqual(r.slice(offset, offset + 8), [frame, stiffness, control.stepSize,
                control.successfulSteps, control.accepted, control.rejected, control.iterations, s.time]);
            const data = [...s.position, ...s.velocity, ...s.acceleration, ...s.multipliers];
            data.forEach((x, j) => close(x, r[j + (joint ? 12 : 11)], j < s.position.length * 2 ? 2e-12 : 2e-9));
            assert.equal(r.at(-1), terminated);
            if (joint) {
                assert.deepEqual(r.slice(0, 4), [+(joint === "mate"), 32, 0.025, model.removedConstraints]);
                const { step, total } = model.counts();
                assert.deepEqual(r.slice(58), [step.setupCalls, step.solveCalls, total.iterations,
                    total.setupCalls, total.solveCalls, model.numTerminated]);
            } else {
                assert.equal(r[0], alpha);
                close(s.energy, r[9], 2e-12);
                close(s.drift, r[10], 2e-12);
            }
        }
    }
}
assert.equal(reduced.length + full.length, 0);

// The same short remainder is shared across the last two solves with
// either policy. Preserve the proposal used to start the following frame.
for (const explicit of [true, false]) {
    const model = await createSliderAssembly(source);
    const result = model.stepControlled(dt, { ...settings, stepSize: 7 / 256, ...(explicit && { policy: {} }) });
    assert.equal(model.state().time, dt);
    assert.deepEqual(result.substeps.map(s => s.time), [dt / 2, dt]);
    assert.equal(result.stepSize, 7 / 256);
    if (explicit) {
        assert.deepEqual(result.policy, { enabled: true, acceptTerminated: true, maxSuccessIterations: 3,
            requiredSuccessfulSteps: 5, increaseFactor: 2, decreaseFactor: 0.5 });
        assert.equal(result.terminated, 0);
    } else {
        assert.ok(!("policy" in result || "terminated" in result));
    }
}
