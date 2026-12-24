// Imposed-slip co-simulation exchange, compared with the original Chrono rig and tire.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCarrierRig } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const tire = await readFile(new URL("../../data/vehicle/generic/tire/FialaTire.json", import.meta.url), "utf8");
const rows = (await readFile(new URL("wheel-carrier.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
const common = {center: [-0.125, 0, 0.3099 - 0.01], delay: 0, supportedMass: 300, spindleInertia: 0.1, ramp: 1 / 16};
const modes = [
    {actuation: "linear", baseSpeed: 2.5, slip: 0.25},
    {actuation: "angular", baseSpeed: 8, slip: -0.25},
];
assert.equal(rows.length, 192);
for (const [scenario, options] of modes.entries()) {
    const rig = await createCarrierRig(module, tire, {...common, ...options});
    rig.terrain.resetWheelTerrain(-0.02, 0.8);
    rig.terrain.addWheelPatch([-0.5, 0, 0], 1, 2, 0.08);
    rig.terrain.addWheelPatch([0.125, 0, 1 / 256], 0.25, 2, 0.8);
    let work = 0;
    const impulse = [0, 0, 0];
    for (let step = 0; step < 48; ++step) {
        assert.throws(() => rig.advance("chassis", dt), RangeError);
        assert.throws(() => rig.synchronize(0), RangeError);
        const s = rig.synchronize(dt);
        assert(Math.abs(s.power - s.patchPower) < 1e-9);
        work += s.power * dt;
        s.force.forEach((f, i) => impulse[i] -= dt * f);

        // Reorder participants relative to the native replay.
        const road = rig.advance("terrain", dt);
        assert.deepEqual(road.terrainImpulse, impulse);
        assert.equal(road.spindle.time, s.state.time);
        for (let sub = 0; sub < 2; ++sub) {
            const a = rig.advance("chassis", dt / 2);
            const expected = rows[96 * scenario + 2 * step + sub];
            const actual = [scenario, step, sub, a.spindle.time,
                s.force[0], s.force[2], s.moment[1], s.power, a.spindle.center[0],
                a.spindle.center[2], a.speed, a.verticalSpeed, a.spindle.angle,
                a.omega, a.drawbarPull, a.motorTorque, a.spindle.work];
            assert.equal(actual.length, expected.length);
            actual.forEach((value, i) => {
                const tol = (i >= 4 && i <= 7) || i >= 14 ? 1e-7 : 1e-10;
                assert(Math.abs(value - expected[i]) < tol,
                    `${scenario} ${step}:${sub} field ${i}: ${value} vs ${expected[i]}`);
            });
        }
        const before = rig.state();
        assert.equal(before.deadline, before.spindle.time);
        assert.throws(() => rig.synchronize(dt), RangeError);
        for (const [id, h] of [["tire", 2 * dt], ["road", dt], ["chassis", dt],
            ["terrain", -dt], ["tire", NaN]]) assert.throws(() => rig.advance(id, h), RangeError);
        assert.deepEqual(rig.state(), before);
        for (let i = 0; i < 4; ++i) rig.advance("tire", dt / 4);
        const end = rig.state();
        assert.equal(end.deadline, null);
        assert.equal(end.tireTime, end.spindle.time);
        assert(Math.abs(end.tireWork - work) < 1e-10);
    }
}
for (const bad of [{supportedMass: 0}, {spindleInertia: -1}, {gravityZ: NaN}]) {
    await assert.rejects(createCarrierRig(module, tire, {...common, ...modes[0], ...bad}), RangeError);
}
