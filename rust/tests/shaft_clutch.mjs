// Original ChShaftsClutch trajectories with PSOR and SparseQR.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-clutch.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
async function scene() {
    const train = await createShaftSystem(module);
    train.addShaft({ inertia: 2, angle: 0.375, speed: 0.25 });
    train.addShaft({ inertia: 0.5, angle: -0.125, speed: -0.125 });
    return train;
}

let index = 0, maxError = 0;
for (const direct of [false, true]) {
    const train = await scene();
    const lock = train.addControlledClutch(0, 1);
    train.setLinearClutch(lock, direct);
    let work = 0;
    for (let n = 1; n <= 96; ++n) {
        const row = rows[index++];
        assert.equal(row.length, 24);
        assert.deepEqual(row.slice(0, 2), [+direct, n]);
        if (n === 5) train.setClutchTorqueLimit(lock, -4);
        if (n === 17) train.setClutchTorqueLimit(lock, -1.5, 6);
        if (n === 41) train.setClutchTorqueLimit(lock, 0, 3);
        if (n === 65) train.setClutchTorqueLimit(lock, -5, 0);
        if (n === 81) train.setClutchTorqueLimit(lock, 8);
        train.setClutchModulation(lock, row[4]);
        train.setClutchDisabled(lock, row[5] === 1);
        const start = train.clutchState(lock);
        const initial = [train.state(0).speed, train.state(1).speed];
        train.setTorque(0, row[2]);
        train.setTorque(1, row[3]);
        train.step(dt);
        const state = train.clutchState(lock);
        assert.equal(state.linear, direct);
        assert.equal(state.disabled, n >= 57 && n <= 60);
        const transmitted = train.reaction(lock);
        if (state.disabled) {
            assert.deepEqual(state.reactions, [3, -3]);
            assert.equal(transmitted, 0);
        } else {
            assert.deepEqual(state.reactions, [transmitted, -transmitted]);
        }
        work += transmitted * (state.angle - start.angle);
        const actual = [...state.limits, state.limits[1], state.modulation];
        for (let i = 0; i < 2; ++i) {
            const { angle, speed } = train.state(i);
            const acceleration = (speed - initial[i]) / dt;
            const impulseTorque = acceleration * [2, 0.5][i] - row[2 + i];
            assert.ok(Math.abs(impulseTorque - (i === 0 ? transmitted : -transmitted)) < 1e-10);
            actual.push(angle, speed, acceleration);
        }
        assert.ok(Number.isFinite(state.acceleration));
        actual.push(state.angle, state.speed, state.acceleration, +state.slipping, ...state.reactions, work,
            state.bilateralConstraints);
        assert.equal(actual.length, 18);
        actual.forEach((x, i) => {
            const error = Math.abs(x - row[6 + i]);
            maxError = Math.max(maxError, error);
            assert.ok(error < 1e-9, `direct ${direct} step ${n} field ${6 + i}: ${x} vs ${row[6 + i]}`);
        });
        if ([9, 18, 41, 58, 60, 63, 80].includes(n)) {
            const bytes = train.checkpoint();
            train.restore(bytes);
            assert.deepEqual(train.clutchState(lock), state);
            assert.deepEqual(train.checkpoint(), bytes);
        }
    }
    assert.ok(work < -0.29);
}
assert.equal(index, rows.length);

const train = await scene();
const lock = train.addControlledClutch(0, 1);
const gear = train.addGear(0, 1, 1);
const bytes = train.checkpoint();
assert.equal(train.clutchState(lock).acceleration, null);
for (const id of [gear, -1, 0.1]) {
    assert.throws(() => train.clutchState(id), RangeError);
    assert.throws(() => train.setClutchTorqueLimit(id, 1), RangeError);
    assert.throws(() => train.setClutchModulation(id, 1), RangeError);
    assert.throws(() => train.setClutchDisabled(id, true), RangeError);
}
for (const bad of [Infinity, NaN, -Infinity, "1", null]) {
    assert.throws(() => train.setClutchTorqueLimit(lock, bad), RangeError);
    assert.throws(() => train.setClutchTorqueLimit(lock, bad, 1), RangeError);
    assert.throws(() => train.setClutchTorqueLimit(lock, -1, bad), RangeError);
    assert.throws(() => train.setClutchModulation(lock, bad), RangeError);
}
assert.throws(() => train.addControlledClutch(1, 1), RangeError);
assert.throws(() => train.addControlledClutch(0, 2), RangeError);
assert.throws(() => train.setClutchTorqueLimit(lock, 1, 2), RangeError);
assert.throws(() => train.setClutchTorqueLimit(lock, -2, -1), RangeError);
assert.throws(() => train.setClutchDisabled(lock, 1), RangeError);
assert.throws(() => train.setModulation(lock, 2), RangeError);
assert.deepEqual(train.checkpoint(), bytes);
const copy = await scene();
copy.restore(bytes);
copy.setClutchTorqueLimit(lock, -2, 4);
for (const direct of [true, false]) {
    copy.setLinearClutch(lock, direct);
    assert.deepEqual(copy.clutchState(lock).limits, [-2, 4]);
}
assert.deepEqual(train.checkpoint(), bytes);

const legacy = await scene();
const id = legacy.addClutch(0, 1, 3);
assert.deepEqual(legacy.clutchState(id).limits, [-3, 3]);
legacy.setClutchTorqueLimit(id, 0, 3);
legacy.step(dt);
assert.ok(legacy.reaction(id) === 0);
legacy.setClutchTorqueLimit(id, -3, 0);
legacy.step(dt);
assert.equal(legacy.reaction(id), -3);
assert.equal(legacy.clutchState(id).acceleration, -7.5);
console.log({ steps: index, maxError });
