// Replay ChDynamicsManager with the GPS, IMU and tachometer sensors through
// Wasm. Same table and tolerance as sensor_dynamics.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDynamicsManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-dynamics.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-11;

const axisAngle = (angle, [x, y, z]) => {
    const n = Math.hypot(x, y, z), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), x * s, y * s, z * s];
};
const offset = { position: [0.1, 0.2, 0.3], rotation: axisAngle(0.4, [0, 0, 1]) };
const tilted = { position: [-0.3, 0, 0.5], rotation: axisAngle(1.2, [1, 0, 0]) };
const madison = [-89.4, 43.07, 260], meridian = [179.99, -33, 10], pole = [-72.68, 80.65, 0];
const first = [
    { kind: "gps", parent: 0, rate: 50, offset, reference: madison },
    { kind: "gps", parent: 1, rate: 30, offset: tilted, reference: meridian, collectionWindow: 0.02, lag: 0.04,
        noise: { model: "walk", seed: 11, sigma: 0.5, rate: 100 } },
    { kind: "gps", parent: 0, rate: 1000, offset: tilted, reference: madison, collectionWindow: 0.005,
        noise: { model: "walk", seed: 12, sigma: 2, rate: 230, maxVelocity: 0.05, maxAcceleration: 0.4 } },
    { kind: "accelerometer", parent: 0, rate: 100, offset, collectionWindow: 0.004, lag: 0.01,
        noise: { model: "normal", seed: 13, mean: [0.1, -0.2, 0.3], stdev: [0.01, 0.02, 0.04] } },
    { kind: "accelerometer", parent: 1, rate: 1500, offset: tilted },
    { kind: "gyroscope", parent: 1, rate: 200, offset, collectionWindow: 0.0035,
        noise: { model: "drift", seed: 14, rate: 200, mean: [0, 0, 0.01], stdev: [0.001, 0.003, 0.002], bias: 0.01, tau: 0.5 } },
    { kind: "gyroscope", parent: 0, rate: 77.7, offset: tilted, lag: 0.003,
        noise: { model: "drift", seed: 15, rate: 77.7, mean: [0.5, 0, 0], stdev: [0.1, 0.2, 0.3], bias: 0.01, tau: 0 } },
    { kind: "magnetometer", parent: 0, rate: 60, offset: tilted, reference: madison, collectionWindow: 0.01,
        noise: { model: "normal", seed: 16, mean: [0, 0, 0], stdev: [1e-3, 2e-3, 3e-3] } },
    { kind: "magnetometer", parent: 2, rate: 10, reference: pole },
    { kind: "tachometer", parent: 1, rate: 25, offset, axis: 0, lag: 0.02 },
    { kind: "tachometer", parent: 1, rate: 25, offset, axis: 1, collectionWindow: 0.01 },
    { kind: "tachometer", parent: 0, rate: 400, offset: tilted, axis: 2 },
];
const later = [
    { kind: "accelerometer", parent: 0, rate: 40, offset },
    { kind: "gps", parent: 1, rate: 7, offset, reference: meridian, collectionWindow: 0.1, lag: 0.05 },
];

const dynamics = await createDynamicsManager(module);
for (const s of first) dynamics.addSensor(s);
let checked = 0, worst = 0;
for (let step = 1; step <= 300; step++) {
    const bodies = rows.filter(r => r[0] === 0 && r[1] === step);
    const time = bodies[0][2];
    if (step === 123) for (const s of later) dynamics.addSensor({ ...s, time });
    dynamics.update(time, [0.3, -0.2, -9.81], bodies.map(r => ({
        position: r.slice(4, 7), rotation: r.slice(7, 11), velocity: r.slice(11, 14),
        angularVelocity: r.slice(14, 17), acceleration: r.slice(17, 20), angularAcceleration: r.slice(20, 23),
    })));
    for (const r of rows.filter(r => r[0] === 1 && r[1] === step)) {
        const b = dynamics.buffer(r[3], r[2]);
        assert.equal(b.launched, r[4], `step ${step} sensor ${r[3]}`);
        assert.equal(b.timeStamp, r[5], `step ${step} sensor ${r[3]}`);
        assert.equal(b.values !== null, r[6] === 1);
        (b.values ?? [0, 0, 0, 0]).forEach((v, i) => {
            const e = r[7 + i];
            assert.ok(Number.isFinite(v) && Number.isFinite(e));
            const d = Math.abs(v - e);
            assert.ok(d <= TOLERANCE, `step ${step} sensor ${r[3]}: ${v} != ${e}`);
            worst = Math.max(worst, d);
        });
        checked++;
    }
}
assert.equal(checked, 300 * 12 + 178 * 2);
// GetGPSReference of the GPS and the magnetometer.
[...first, ...later].forEach((s, id) => {
    if (s.reference) assert.deepEqual(dynamics.describe(id).reference, s.reference);
});

// Rejections leave the manager usable.
assert.throws(() => dynamics.addSensor({ kind: "gps", rate: 0 }), RangeError);
assert.throws(() => dynamics.addSensor({ kind: "tachometer", rate: 10, axis: 3 }), RangeError);
assert.throws(() => dynamics.addSensor({ kind: "gyroscope", rate: 10, noise: { model: "normal", mean: [0, 0, 0], stdev: [-1, 0, 0] } }), RangeError);
assert.throws(() => dynamics.update(0.4, [0, 0, 0], []), RangeError);
assert.throws(() => dynamics.buffer(99, 0.4), RangeError);
assert.throws(() => dynamics.addSensor({ kind: "gyroscope", rate: 10, lag: 3e38 }), RangeError);
// A walk with an update rate of zero exists only as compiled: one step per call.
const walk = { model: "walk", seed: 7, sigma: 1, rate: 0 };
assert.throws(() => dynamics.addSensor({ kind: "gps", rate: 2, noise: walk }), RangeError);
for (const rate of [Infinity, -10]) {
    assert.throws(() => dynamics.addSensor({ kind: "gps", rate: 2, compiledQuirks: true, noise: { ...walk, rate } }), RangeError);
}
{
    const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0],
        acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
    const manager = await createDynamicsManager(module);
    const gps = manager.addSensor({ kind: "gps", rate: 2, compiledQuirks: true, noise: walk });
    manager.update(0, [0, 0, 0], [still]);
    manager.update(0.5, [0, 0, 0], [still]);
    // One step of 0.5 s at the 0.005 m/s² clamp moves each axis 0.00125 m: in degrees of latitude,
    // 0.00125 / 6371000 rad.
    const [, latitude] = manager.buffer(gps, 0.5).values;
    assert.ok(Math.abs(Math.abs(latitude) - 0.00125 / 6371000 * 180 / Math.PI) < 1e-15);
}
// The noise models called directly (rows 3 of the table), with the models of noise_models_match_cpp.
{
    const manager = await createDynamicsManager(module);
    const models = [
        { model: "normal", seed: 21, mean: [1, 2, 3], stdev: [0.1, 1, 10] },
        { model: "drift", seed: 22, rate: 10, mean: [-1, 0, 1], stdev: [2, 0.5, 0.25], bias: 3, tau: 0.2 },
        { model: "walk", seed: 23, mean: 5, sigma: 3, rate: 7, maxVelocity: 1.5, maxAcceleration: 2.5 },
        { model: "walk", seed: 24, mean: 0, sigma: 0.7, rate: 1000 },
        { model: "normal", seed: 25, mean: [0, 0, 0], stdev: [0, 0, 0] },
        null,
    ].map(noise => manager.addNoiseModel(noise));
    let calls = 0;
    for (const r of rows.filter(r => r[0] === 3)) {
        // Rejected models and calls in the middle of the replay leave the models as they are.
        if (calls === 21) {
            assert.throws(() => manager.addNoiseModel({ model: "normal", mean: [0, 0, 0], stdev: [-1, 0, 0] }), RangeError);
            assert.throws(() => manager.addNoiseModel({ model: "walk", sigma: 1, rate: 0 }), RangeError);
            assert.throws(() => manager.addNoiseModel({ model: "pink" }), RangeError);
            for (const model of models) assert.throws(() => model.add([NaN, 0, 0], 0, 1), RangeError);
        }
        const c = r[2];
        const value = models[r[1]].add([0.5 * c, -c, 2], r[3], r[4]);
        value.forEach((v, i) => {
            const d = Math.abs(v - r[5 + i]);
            assert.ok(d <= TOLERANCE, `model ${r[1]} call ${c}: ${v} != ${r[5 + i]}`);
            worst = Math.max(worst, d);
        });
        calls++;
    }
    assert.equal(calls, 42);
    const extra = await createDynamicsManager(module);
    for (let i = 0; i < 1024; i++) extra.addNoiseModel(null);
    assert.throws(() => extra.addNoiseModel(null), RangeError);
}
// One update takes at most 2^15 bodies of 19 numbers; one more is refused, and the memory stays below 96 MiB.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const update = n => {
        const at = wasm.mesh_values(19 * n) >>> 0;
        const values = new Float64Array(wasm.memory.buffer, at, 19 * n);
        for (let i = 0; i < n; i++) values[19 * i + 3] = 1;
        return wasm.dynamics_update(0.1, 0, 0, -9.81);
    };
    assert.equal(update(2 ** 15), 1);
    assert.equal(update(2 ** 15 + 1), 0);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength} bytes`);
}
// The raw exports of the noise models with the largest 32-bit codes and indices.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    wasm.mesh_values(0);
    assert.equal(wasm.noise_add(4294967295, 4294967295, false), -1);
    assert.equal(wasm.noise_add(0, 4294967295, true), 0);
    assert.equal(wasm.noise_apply(4294967295, 1, 2, 3, 0, 1), 0);
    assert.equal(wasm.noise_apply(1, 1, 2, 3, 0, 1), 0);
    assert.equal(wasm.noise_apply(0, 1, 2, 3, 0, 1), 3);
}
console.log(`${checked} readings, largest difference ${worst}`);

// Noiseless C++ probes with a quarter turn about Z, current and 47d2a9b0d1.
{
    const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0],
        angularVelocity: [0, 0, 0], acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
    const mount = { rotation: axisAngle(Math.PI / 2, [0, 0, 1]) };
    const probe = async (kind, body, gravity, expected) => {
        const manager = await createDynamicsManager(module);
        for (const compiledQuirks of [false, true])
            manager.addSensor({ kind, rate: 10, reference: madison, offset: mount, compiledQuirks });
        manager.update(0.5, gravity, [body]);
        for (const [i, xyz] of expected.entries()) {
            const sample = manager.buffer(i, 0.5);
            const oldStamp = i === 1 && (kind === "gps" || kind === "tachometer");
            assert.equal(sample.launched, i === 1 && kind === "tachometer" ? 0 : 1);
            assert.equal(sample.timeStamp, oldStamp ? 0 : 0.5);
            xyz.forEach((x, k) => assert.ok(Math.abs(sample.values[k] - x) < TOLERANCE));
        }
    };
    await probe("magnetometer", still, [0, 0, 0], [
        [0.1874175859543208, -0.01425405536662219, -0.4803069667493212],
        [-0.04745105609112251, 0.19095410503481022, 0.46599206964288614],
    ]);
    const gravity = [0, 0, -9.81];
    const motion = { ...still, rotation: axisAngle(Math.PI / 2, [1, 0, 0]),
        acceleration: gravity, angularVelocity: [1, 0, 0] };
    await probe("accelerometer", motion, gravity, [[0, 0, 0], [0, -9.81, -9.81]]);
    await probe("gyroscope", motion, gravity, [[0, -1, 0], [1, 0, 0]]);
    await probe("gps", still, gravity, [madison, madison]);
    await probe("tachometer", still, gravity, [[0], [0]]);
}
