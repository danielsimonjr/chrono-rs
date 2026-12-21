// Imposed-slip co-simulation exchange, compared with the original Chrono rig and tire.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSlipRig } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const tire = await readFile(new URL("../../data/vehicle/generic/tire/FialaTire.json", import.meta.url), "utf8");
const rows = (await readFile(new URL("wheel-rig.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
const common = {center: [-0.125, 0, 0.3099 - 0.01], delay: 1 / 64, ramp: 1 / 16};
const modes = [
    {actuation: "linear", baseSpeed: 2.5, slip: 0.25},
    {actuation: "angular", baseSpeed: 8, slip: -0.25},
];
assert.equal(rows.length, 64);
for (const [scenario, options] of modes.entries()) {
    const rig = await createSlipRig(module, tire, {...common, ...options});
    rig.terrain.resetWheelTerrain(-0.02, 0.75);
    rig.terrain.addWheelPatch([-0.5, 0, 0], 1, 2, 0.08);
    rig.terrain.addWheelPatch([0.125, 0, 1 / 256], 0.25, 2, 0.8);
    for (let step = 0; step < 32; ++step) {
        assert.throws(() => rig.advance(dt), RangeError);
        const s = rig.synchronize();
        assert.throws(() => rig.synchronize(), RangeError);
        assert.throws(() => rig.advance(0), RangeError);
        assert.deepEqual(rig.state(), s.state);
        const end = rig.advance(dt);
        const actual = [scenario, step, s.state.time, s.state.center[0], s.speed, s.omega, s.slip,
            Number(s.contact !== null), s.contact?.depth ?? 0, ...s.force, ...s.moment, s.power, s.patchPower, end.work];
        const row = rows[32 * scenario + step];
        assert.equal(actual.length, row.length);
        actual.forEach((v, i) => assert.ok(Math.abs(v - row[i]) < 1e-9, [scenario, step, i, v, row[i]].join(" ")));
        assert.equal(end.angle, s.state.angle + dt * s.omega);
        assert.ok(Math.abs(s.power - s.patchPower) < 1e-9);
        const arm = s.contact ? s.contact.point.map((p, i) => p - s.state.center[i]) : [0, 0, 0];
        for (let i = 0; i < 3; ++i) {
            const j = (i + 1) % 3, k = (i + 2) % 3;
            assert.equal(s.force[i] + s.terrainForce[i], 0);
            const lever = arm[j] * s.terrainForce[k] - arm[k] * s.terrainForce[j];
            assert.ok(Math.abs(s.moment[i] + s.terrainMoment[i] + lever) < 1e-10);
        }
        if (s.contact) {
            assert.deepEqual(s.contact.normal, [0, 0, 1]);
            assert.deepEqual(s.contact.forward, [1, 0, 0]);
            assert.equal(s.contact.friction, Math.fround(s.state.center[0] < 0 ? 0.08 : 0.8));
        }
    }
}
for (const invalid of [{slip: 0.96}, {baseSpeed: NaN}, {actuation: "invalid"}, {delay: -1}]) {
    await assert.rejects(createSlipRig(module, tire, {...common, ...modes[0], ...invalid}), RangeError);
}
