// ChTrackAssembly::Synchronize, ChLoadBodyForce and ChLoadBodyTorque on
// the 63- and 64-shoe M113 single-pin loops. See track-drive.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createM113Track } from "../web/chrono.mjs";

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-belt.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 128);
const dt = .000125;
const gravity = [0, 0, -9.81];
const peaks = [0, 0, 0, 0, 0];
for (const [index, side] of ["left", "right"].entries()) {
    const track = await createM113Track(wasm, {side, angle: .055, speed: 8});
    const start = track.state();
    let height = index === 0 ? -.5828 : -.6058;
    let supports = 0, contacts = 0;
    for (let step = 1; step <= 64; step++) {
        const row = rows[64 * index + step - 1];
        assert.equal(row.length, 67);
        assert.deepEqual(row.slice(0, 2), [index, step]);
        const velocity = step <= 32 ? [-1.2, 0, .4] : [.85, 0, -.55];
        const friction = step <= 32 ? .4 : .925;
        const belt = {span: [-3.055, -.92], height, velocity, friction};
        assert.deepEqual(row.slice(44, 48), [height, velocity[0], velocity[2], Math.fround(friction)]);
        const old = track.state();
        const loads = track.beltLoads(dt, belt);
        assert.deepEqual(track.state(), old);
        assert.equal(loads.length, 63 + index);
        const active = loads.filter(l => l.force[2] > 0).length;
        supports += active;
        assert.equal(active, row[48]);
        let fx = 0, fz = 0, torque = 0;
        for (const {point, force, moment} of loads) {
            fx += force[0];
            fz += force[2];
            torque += moment[1] + (point[2] * force[0] - point[0] * force[2]);
            assert.ok(Math.abs(force[0]) <= Math.fround(Math.min(.8, friction)) * force[2] + 1e-12);
        }
        if (step === 32) {
            for (const bad of [null, {...belt, span: [0, 0]}, {...belt, velocity: [0, 1, 0]},
                {...belt, height: Infinity}, {...belt, friction: -.1}, {...belt, other: 1}]) {
                assert.throws(() => track.beltLoads(dt, bad), RangeError);
            }
            assert.throws(() => track.stepLoaded(dt, 0, gravity, loads.slice(1)), RangeError);
            assert.throws(() => track.stepLoaded(dt, 0, [0, 1, 0], loads), RangeError);
            for (const invalid of [null, {force: [0, 1, 0]}, {moment: [1, 0, 0]},
                {point: [0, 0, 0], force: [0, 0, 1]}, {force: [NaN, 0, 0]}]) {
                const bad = loads.slice();
                bad[bad.length - 1] = invalid && {...loads.at(-1), ...invalid};
                assert.throws(() => track.stepLoaded(dt, 0, gravity, bad), RangeError);
            }
            assert.deepEqual(track.state(), old);
        }
        const state = track.stepLoaded(dt, index === 0 ? 600 : 120, gravity, loads);
        const check = (i, value, group) => {
            const err = Math.abs(value - row[i]);
            peaks[group] = Math.max(peaks[group], err);
            assert.ok(err < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7][group],
                `${side}/${step} column ${i}: ${value} vs ${row[i]}`);
        };
        contacts += state.contacts;
        check(2, state.time, 0);
        assert.equal(state.contacts, row[3]);
        check(4, state.shaftSpeed, 1);
        check(5, state.angle, 0);
        check(6, state.speed, 1);
        check(7, state.gearForce[0], 2);
        check(8, state.gearForce[2], 2);
        check(9, state.gearTorque, 2);
        check(10, state.chassisForce[0], 2);
        check(11, state.chassisForce[2], 2);
        [0, 42, 49, 56].forEach((id, k) => {
            const s = state.shoes[id];
            const j = 12 + 8 * k;
            check(j, s.position[0], 0);
            check(j + 1, s.position[2], 0);
            check(j + 2, s.velocity[0], 1);
            check(j + 3, s.velocity[2], 1);
            check(j + 4, s.speed, 1);
            check(j + 5, s.contactForce[0], 2);
            check(j + 6, s.contactForce[2], 2);
            check(j + 7, s.tension, 3);
        });
        check(49, fx, 4);
        check(50, fz, 4);
        check(51, torque, 4);
        [42, 49, 56].forEach((id, k) => {
            const l = loads[id];
            const j = 52 + 5 * k;
            check(j, l.point[0], 0);
            check(j + 1, l.point[2], 0);
            check(j + 2, l.force[0], 4);
            check(j + 3, l.force[2], 4);
            check(j + 4, l.moment[1], 4);
        });
        for (const axis of [0, 2]) {
            const momentum = state.shoes.reduce((sum, shoe, i) => sum + 18.02 *
                (shoe.velocity[axis] - old.shoes[i].velocity[axis] - dt * gravity[axis]), 0);
            const load = (axis === 0 ? fx : fz) - state.gearForce[axis];
            assert.ok(Math.abs(momentum - dt * load) < 1e-9);
        }
        height += dt * velocity[2];
    }
    assert.deepEqual([supports, contacts], [[825, 152], [285, 156]][index]);
    track.reset();
    assert.deepEqual(track.state(), start);
}
console.log("Belt peak position, speed, gear loads, tension, external wrench errors", peaks);
