import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createM113Track } from "../web/chrono.mjs";

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-drive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
const dt = .000125;
const rigs = await Promise.all(["left", "right"].map(side =>
    createM113Track(wasm, { side, angle: .055, speed: 8 })));
const origins = rigs.map(rig => rig.state());
for (let step = 1; step <= 24; step++) {
    for (const [side, rig] of rigs.entries()) {
        const row = rows[side * 24 + step - 1];
        assert.equal(row.length, 44);
        assert.deepEqual(row.slice(0, 2), [side, step]);
        const check = (i, actual, tolerance) => {
            assert.ok(Math.abs(row[i] - actual) <= tolerance,
                `side ${side} step ${step} column ${i}: ${actual} vs ${row[i]}`);
        };
        const s = rig.step(dt, side === 0 ? 600 : 120);
        assert.equal(s.shoes.length, 63 + side);
        check(2, s.time, 1e-14);
        check(3, s.contacts, 0);
        check(4, s.shaftSpeed, 1e-10);
        check(5, s.angle, 1e-12);
        check(6, s.speed, 1e-10);
        check(7, s.gearForce[0], 1e-6);
        check(8, s.gearForce[2], 1e-6);
        check(9, s.gearTorque, 1e-6);
        check(10, s.chassisForce[0], 1e-6);
        check(11, s.chassisForce[2], 1e-6);
        [0, 1, 4, 62 + side].forEach((i, k) => {
            const shoe = s.shoes[i];
            const j = 12 + 8 * k;
            check(j, shoe.position[0], 1e-12);
            check(j + 1, shoe.position[2], 1e-12);
            check(j + 2, shoe.velocity[0], 1e-10);
            check(j + 3, shoe.velocity[2], 1e-10);
            check(j + 4, shoe.speed, 1e-9);
            check(j + 5, shoe.contactForce[0], 1e-6);
            check(j + 6, shoe.contactForce[2], 1e-6);
            check(j + 7, shoe.tension, 2e-5);
            assert.ok(Math.abs(Math.hypot(...shoe.orientation) - 1) < 1e-12);
        });
        for (const k of [0, 1, 2]) {
            const net = s.shoes.reduce((f, shoe) => f + shoe.contactForce[k], s.gearForce[k]);
            assert.ok(Math.abs(net) < 1e-9);
        }
        if (step === 15) {
            assert.ok(s.contacts > 0);
            for (const args of [[0], [-dt], [NaN], [dt, Infinity], [dt, "1"],
                [Number.MAX_VALUE, Number.MAX_VALUE]]) {
                assert.throws(() => rig.step(...args), RangeError);
                assert.deepEqual(rig.state(), s);
            }
            s.shoes[0].position[0] = NaN;
            assert.ok(Number.isFinite(rig.state().shoes[0].position[0]));
        }
    }
}
for (const [i, rig] of rigs.entries()) {
    assert.ok(rig.state().speed < 0);
    rig.reset();
    assert.deepEqual(rig.state(), origins[i]);
}
for (const bad of [null, [], { side: 0 }, { side: "rear" }, { angle: NaN }, { speed: Infinity }, { torque: 1 }]) {
    await assert.rejects(createM113Track(wasm, bad), RangeError);
}
