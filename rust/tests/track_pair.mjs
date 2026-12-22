// Two bearing-coupled sprockets, 127 shoes and a planar M113 chassis.
// See src/tests/rust/track-drive.sh pair.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createM113TrackPair } from "../web/chrono.mjs";

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-pair.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
const dt = .000125, gravity = [0, 0, -9.81];
const pair = await createM113TrackPair(wasm, {angles: [.055, .055], speeds: [8, 8]});
const initial = pair.state();
const heights = [-.5828, -.6058];
const peaks = Array(6).fill(0), contacts = [0, 0], supports = [0, 0];
function momentum(s, i) {
    let p = 7819.24 * s.chassis.velocity[i];
    for (const side of [s.left, s.right]) {
        p += 27.68 * side.gearVelocity[i];
        for (const shoe of side.shoes) p += 18.02 * shoe.velocity[i];
    }
    return p;
}

let state = initial;
for (let step = 1; step <= 48; ++step) {
    const row = rows[step - 1];
    assert.equal(row.length, 75);
    assert.equal(row[0], step);
    const shafts = step <= 24 ? [600, 120] : [-200, 400];
    const v = step <= 32 ? [-1.2, 0, .4] : [.85, 0, -.55];
    const belts = heights.map((height, i) => ({
        span: [-3.055, -.92], height, velocity: v, friction: [.4, .925][i],
    }));
    const loads = pair.beltLoads(dt, belts);
    assert.deepEqual(loads.map(side => side.length), [63, 64]);
    const sums = loads.map(side => side.reduce((f, l) => f.map((x, i) => x + l.force[i]), [0, 0, 0]));
    const old = state;
    if (step === 15) {
        for (const bad of [null, [], [loads[0]], loads.slice().reverse()]) {
            assert.throws(() => pair.stepLoaded(dt, shafts, gravity, bad), RangeError);
        }
        const invalid = structuredClone(loads);
        invalid[1][63].moment[0] = 1;
        assert.throws(() => pair.stepLoaded(dt, shafts, gravity, invalid), RangeError);
        assert.throws(() => pair.step(dt, [1, NaN]), RangeError);
        assert.throws(() => pair.step(dt, shafts, [0, 1, 0]), RangeError);
        assert.throws(() => pair.beltLoads(dt, [belts[0], {...belts[1], height: NaN}]), RangeError);
        assert.deepEqual(pair.state(), old);
    }
    state = pair.stepLoaded(dt, shafts, gravity, loads);
    for (const i of [0, 2]) {
        const force = gravity[i] * (7819.24 + 2 * 27.68 + 127 * 18.02) + sums[0][i] + sums[1][i];
        assert.ok(Math.abs(momentum(state, i) - momentum(old, i) - dt * force) < 1e-9);
    }
    const {chassis, left, right, time} = state;
    assert.equal(time, left.time);
    assert.equal(time, right.time);
    assert.equal(left.contacts + right.contacts, row[2]);
    const check = (i, value, group) => {
        const error = Math.abs(value - row[i]);
        peaks[group] = Math.max(peaks[group], error);
        assert.ok(error < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7, 1e-5][group],
            `step ${step} column ${i}: ${value} vs ${row[i]}`);
    };
    const xz = (i, value, group) => {
        check(i, value[0], group);
        check(i + 1, value[2], group);
    };
    check(1, time, 0);
    xz(3, chassis.position, 0);
    check(5, chassis.pitch, 0);
    xz(6, chassis.velocity, 1);
    check(8, chassis.speed, 1);
    for (const [k, s] of [left, right].entries()) {
        const j = 9 + k * 33;
        const active = loads[k].filter(l => l.force[2] > 0).length;
        supports[k] += active;
        contacts[k] += s.contacts;
        assert.deepEqual(row.slice(j, j + 6),
            [shafts[k], heights[k], v[0], v[2], Math.fround(belts[k].friction), active]);
        heights[k] += dt * v[2];
        xz(j + 6, sums[k], 4);
        assert.equal(s.contacts, row[j + 8]);
        xz(j + 9, s.gearPosition, 0);
        xz(j + 11, s.gearVelocity, 1);
        check(j + 13, s.angle, 0);
        check(j + 14, s.speed, 1);
        check(j + 15, s.shaftSpeed, 1);
        xz(j + 16, s.gearForce, 2);
        check(j + 18, s.gearTorque, 2);
        xz(j + 19, s.chassisForce, 5);
        for (const [n, index] of [0, 49].entries()) {
            const i = j + 21 + n * 6, shoe = s.shoes[index];
            xz(i, shoe.position, 0);
            xz(i + 2, shoe.velocity, 1);
            check(i + 4, shoe.speed, 1);
            check(i + 5, shoe.tension, 3);
        }
    }
}
assert.deepEqual(contacts, [166, 152]);
assert.deepEqual(supports, [720, 285]);
pair.reset();
assert.deepEqual(pair.state(), initial);
const flight = pair.step(dt);
assert.ok(Math.abs(flight.chassis.velocity[2] + 9.81 * dt) < 1e-14);
assert.ok(Math.abs(flight.chassis.speed) < 1e-14);
for (const bad of [{angles: [1]}, {speeds: [0, Infinity]}, {unknown: 1}]) {
    await assert.rejects(createM113TrackPair(wasm, bad), RangeError);
}
console.log("Moving track pair peak position, speed, gear loads, tension, external force, bearing errors", peaks);

const single = await createM113TrackPair(wasm, {angles: [.055, .055], speeds: [8, 0]});
for (let i = 0; i < 3; ++i) single.step(dt, [0, 0], [0, 0, 0]);
const {left, right, chassis} = single.state();
assert.deepEqual([left.contacts, right.contacts], [2, 0]);
assert.deepEqual(right.gearForce, [0, 0, 0]);
assert.ok(chassis.speed > 0 && right.gearVelocity[0] < -1e-5);
for (const i of [0, 2]) {
    assert.ok(Math.abs(left.gearVelocity[i] - right.gearVelocity[i]) < 1e-13);
    assert.ok(Math.abs(27.68 * right.gearVelocity[i] + dt * right.chassisForce[i]) < 1e-12);
    assert.ok(Math.abs(momentum(single.state(), i)) < 1e-10);
}
