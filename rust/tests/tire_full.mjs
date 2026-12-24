// TMeasyTire.cpp prescribed spindle states. See src/tests/rust/tire-full.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"), [0, 0, 0]);
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = JSON.stringify({ Type: "Wheel", Template: "Wheel", Mass: 1, Inertia: [1, 1, 1] });
const full = await read("../../data/vehicle/VW_microbus/json/van_TMeasyTireFull.json");
const rows = (await read("tire-full.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 144);

function vertical(options) {
    const section = { "Nominal Vertical Force [N]": 1900, "Tire Vertical Damping [Ns/m]": 1801.74, ...options };
    return full.slice(0, full.indexOf('"Vertical":')) + '"Vertical":' + JSON.stringify(section) + "," +
        full.slice(full.indexOf('"Longitudinal":'));
}
const cases = [
    full,
    vertical({ "Maximum Vertical Force [N]": 5700, "Vertical Tire Stiffness [N/m]": 165000 }),
    vertical({
        "Tire Spring Curve Data": [[0, 0], [.01, 1100], [.023, 2450], [.034, 3900], [.057, 7020], [.069, 9040]],
        "Tire Bottoming Radius [m]": .34, "Tire Bottoming Stiffness [N/m]": 500000,
    }).replace("0.178, 0.19", "0.165, 0.19"),
];
const peaks = [0, 0, 0];
for (const [pattern, json] of cases.entries()) {
    world.reset();
    const id = world.addBody({ mass: 10, position: [0, 0, 1] });
    const wheel = world.addWheel(id, rim, pattern === 1 ? undefined : json);
    if (pattern === 1) {
        assert.throws(() => world.tmeasyVertical(wheel), RangeError);
        world.fitTMeasy(wheel, json);
    }
    const v = world.tmeasyVertical(wheel);
    assert.ok(v.full);
    assert.equal(v.nominalLoad, 1900);
    assert.equal(v.maximumLoad, pattern === 1 ? 5700 : 6650);
    assert.equal(v.bottomRadius, [.396, .1778 + .01, .34][pattern]);
    assert.equal(v.bottomStiffness, pattern === 1 ? 825000 : 500000);
    assert.equal(v.damping, 1801.74);
    if (pattern === 1) assert.deepEqual(v.stiffness, [165000, 0]);
    if (pattern === 0) {
        const [a, b] = v.stiffness;
        assert.ok(Math.abs(.03 * a + .03 ** 2 * b - 2900) < 1e-10);
        assert.ok(Math.abs(.06 * a + .06 ** 2 * b - 6000) < 1e-10);
    }
    for (let step = 0; step < 48; step++) {
        const row = rows[48 * pattern + step];
        assert.equal(row.length, 22);
        assert.deepEqual(row.slice(0, 2), [pattern, step]);
        const [, , dt, z, angle, vx, vy, vz, spin, mu] = row;
        world.setReferenceToWorld(id, {position: [0, 0, z], rotation: [Math.cos(angle / 2), Math.sin(angle / 2), 0, 0]});
        world.setVelocity(id, [vx, vy, vz]);
        world.setAngularVelocity(id, [0, spin * Math.cos(angle), spin * Math.sin(angle)]);
        world.setWheelRoad(wheel, [0, 0, 0], [0, 0, 1], mu);
        const saved = world.checkpoint();
        const k = world.tmeasyKinematics(wheel);
        const state = world.wheelState(wheel);
        const reported = world.tmeasyReportedSlip(wheel);
        assert.ok(Math.abs(reported - row[11]) < 1e-12);
        world.restore(saved);
        assert.deepEqual(world.tmeasyVertical(wheel), v);
        assert.deepEqual(world.tmeasyKinematics(wheel), k);
        assert.deepEqual(world.wheelState(wheel), state);
        assert.equal(world.tmeasyReportedSlip(wheel), reported);
        assert.deepEqual(world.checkpoint(), saved);
        world.step(dt);
        const actual = [k.effectiveRadius, k.longitudinalSlip, k.internalSlip,
            state.depth, ...state.force, ...state.moment, ...world.tmeasyBristles(wheel)];
        actual.forEach((value, i) => {
            if (i === 1 && !k.inContact) {
                // C++ may reuse its previous contact frame. Wasm returns zero in flight.
                assert.equal(value, 0);
                assert.equal(row[11] !== 0, step === 32 || step === 40);
                return;
            }
            const error = Math.abs(value - row[10 + i]);
            const group = i < 4 ? 0 : i < 10 ? 1 : 2;
            peaks[group] = Math.max(peaks[group], error);
            assert.ok(error < [1e-12, 1e-9, 1e-13][group], `case ${pattern} step ${step} field ${i}: ${value} vs ${row[10 + i]}`);
        });
    }
}
const bare = world.addWheel(0, rim);
assert.throws(() => world.tmeasyReportedSlip(bare), RangeError);
const saved = world.checkpoint();
for (const bad of [
    vertical({ "Tire Spring Curve Data": [[0, 0], [.03, 2900], [.03, 6000]] }),
    full.replace("0.178, 0.19", "0.178"),
    full.replace("1801.74", "-1"),
    full.replace("1801.74", '1801.74, "Tire Vertical Damping [Ns/m]": 0'),
    full.replace("0.16337, 0.20355", "0, 0"),
    full.replace("0.66667, 0.66667", "0.1, 0.1"),
]) {
    assert.notEqual(bad, full);
    assert.throws(() => world.addWheel(0, rim, bad), RangeError);
    assert.throws(() => world.fitTMeasy(bare, bad), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}
console.log("Full TMeasy peak errors (slip and geometry, wrench, bristles)", peaks);
