// ChLinkMotorRotationTorque feedback on the loaded arm in robot-torque.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIndustrialArm } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lengths = [0.18, 0.25, 0.317, 0.258];
const x = 0.25, y = -0.1875;
const base = {
    position: [0.125, -0.5, 1.25],
    rotation: [Math.cos(x) * Math.cos(y), Math.sin(x) * Math.cos(y),
        Math.cos(x) * Math.sin(y), Math.sin(x) * Math.sin(y)],
};
const arm = await createIndustrialArm(source, {
    lengths, base, masses: [0.5, 0.75, 1, 1.25, 1.5, 1.75],
    payload: { mass: 2.75, offset: [-0.12, 0.08, 0.155], inertia: [0.04, 0.065, 0.085] },
});
const rows = (await readFile(new URL("robot-torque.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 128);
const drive = arm.torqueDrive();
const amplitudes = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
const freq = [1, 1, 2, 2, 1, 1].map(f => 2 * Math.PI * f);
const reversals = Array(6).fill(0);
for (const [n, expected] of rows.entries()) {
    const before = drive.state();
    // Sensor feedback comes entirely from the simulated arm.
    const errors = amplitudes.map((a, i) => a * Math.sin(freq[i] * before.time) - before.joints[i]);
    const commands = amplitudes.map((a, i) => {
        const rate = a * freq[i] * Math.cos(freq[i] * before.time) - before.rates[i];
        return 100 * errors[i] + 12 * rate;
    });
    const s = drive.step(1 / 128, new Float64Array(commands));
    for (const [i, rate] of s.rates.entries())
        if (rate * before.rates[i] < 0) ++reversals[i];
    const actual = [n + 1, s.time, ...s.joints, ...s.rates, ...commands, ...errors, ...s.drift,
        ...s.reactions.flat(), ...s.tool.position, ...s.tool.rotation];
    assert.equal(actual.length, 57);
    assert.equal(expected.length, 57);
    for (const [i, a] of actual.entries()) {
        const tolerance = i >= 32 && i < 50 ? 1e-9 : 1e-11;
        assert.ok(Math.abs(a - expected[i]) < tolerance, `step ${n + 1} field ${i}: ${a} vs ${expected[i]}`);
    }
}
assert.deepEqual(reversals, [2, 4, 4, 4, 2, 2]);
const snapshot = drive.state();
const zero = Array(6).fill(0);
for (const dt of [0, -1, NaN, Infinity, "0.1"]) assert.throws(() => drive.step(dt, zero), RangeError);
for (const command of [[], [1], null, [...zero, 0], [...zero.slice(1), NaN], Array(6).fill(Infinity)])
    assert.throws(() => drive.step(0.01, command), RangeError);
assert.throws(() => drive.step(8, Array(6).fill(Number.MAX_VALUE)), RangeError);
assert.throws(() => arm.torqueDrive([NaN, 0, 0]), RangeError);
assert.deepEqual(drive.state(), snapshot);
const reset = arm.torqueDrive([0, 0, 0]);
assert.throws(() => drive.step(0.01, zero), RangeError);
assert.throws(() => drive.state(), RangeError);
assert.equal(reset.state().time, 0);
assert.ok(reset.step(0.01, zero).rates.every(rate => Math.abs(rate) < 1e-12));
const bare = await createIndustrialArm(source, { lengths });
const hold = bare.sample(zero).compensation;
assert.ok(bare.torqueDrive().step(0.01, hold).rates.every(rate => Math.abs(rate) < 1e-12));
const point = await createIndustrialArm(source, { lengths, payload: { mass: 1 } });
assert.throws(() => point.torqueDrive(), RangeError);

// After one acceleration step, the last link coasts through two full turns.
const noGravity = [0, 0, 0];
const spin = bare.torqueDrive(noGravity);
const accelerate = bare.inverseDynamics(zero, zero, [0, 0, 0, 0, 0, 128], noGravity);
for (let i = 1; i <= 128; ++i) {
    const s = spin.step(1 / 32, i === 1 ? accelerate : zero);
    assert.ok(Math.abs(s.joints[5] - i / 8) < 1e-11);
    assert.ok(Math.abs(s.rates[5] - 4) < 1e-11);
    assert.ok(s.joints.slice(0, 5).every(q => Math.abs(q) < 1e-11));
}
