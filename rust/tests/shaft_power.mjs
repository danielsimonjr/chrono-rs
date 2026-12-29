// Live ChShaftsThermalEngine and ChShaftsTorqueConverter maps.
// The independent C++ oracle is src/tests/rust/shaft-power.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-power.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
let count = 0, maxError = 0;
const warnings = [0, 0, 0, 0];
for (const trial of [0, 1]) {
    const t = await createShaftSystem(module);
    t.addShaft({ inertia: 2, speed: trial ? -2 : 10 });
    t.addShaft({ inertia: 1, speed: trial ? 10 : 2 });
    t.addShaft({ inertia: 4, speed: 2 });
    for (let i = 0; i < 3; ++i) t.setShaftMotion(i);
    const e = t.addEngine(0, 2);
    const c = t.addTorqueConverter(0, 1, 2);
    assert.deepEqual(t.engineCurves(e), { shafts: [0, 2], torque: [[0, 0]], losses: [] });
    assert.deepEqual(t.converterCurves(c), { shafts: [0, 1, 2], capacity: [[0, 0.9]], torqueRatio: [[0, 0.9]] });
    assert.equal(t.engineState(e).throttle, 1);
    let torque = [[-12, -3], [0, 10], [8, 16], [16, 0]];
    let losses = [[-8, 2], [0, 0], [16, -4]];
    let capacity = [[0, 4], [0.5, 5], [1, 8]];
    let torqueRatio = [[0, 2], [0.5, 1.5], [1, 1]];
    t.setTorqueCurve(e, torque);
    t.setLossCurve(e, losses);
    t.setCapacityCurve(c, capacity);
    t.setTorqueRatioCurve(c, torqueRatio);
    const snapshot = t.checkpoint();
    for (const invalid of [
        () => t.setTorqueCurve(e, []), () => t.setTorqueCurve(1, torque),
        () => t.setLossCurve(e, [[0, 1], [0, 2]]), () => t.setCapacityCurve(c, [[0, 0]]),
        () => t.setTorqueRatioCurve(c, [[0, NaN]]), () => t.setCapacityCurve(c, [[0, 1], [1.5, -1]]),
        () => t.setTorqueRatioCurve(c, [[0, -1]]), () => t.converterCurves(1),
        () => t.engineCurves(1), () => t.converterSlippage(1), () => t.engineReactions(1),
    ]) assert.throws(invalid, RangeError);
    assert.deepEqual(t.checkpoint(), snapshot);
    for (let n = 1; n <= 128; n++) {
        if (n === 13) t.setTorqueRatioCurve(c, torqueRatio = [[0, 2.25], [0.75, 1.125], [1, 1]]);
        if (n === 25) t.setCapacityCurve(c, capacity = [[0, 3.5], [0.25, 5], [1, 7]]);
        if (n === 37) t.setTorqueCurve(e, torque = [[-8, 2], [0, 12], [16, 4]]);
        if (n === 49) t.setLossCurve(e, losses = [[-12, 3], [0, 0], [12, -6]]);
        if (n === 97) t.setLossCurve(e, losses = []);
        t.setThrottle(e, [0.75, 0, 0.5, 1][Math.floor((n - 1) / 32)]);
        t.setTorque(0, n <= 32 ? (trial ? 48 : 10) : n <= 80 ? -64 : 64);
        t.setTorque(1, n <= 48 ? 40 : n <= 96 ? -64 : 16);
        t.setTorque(2, n <= 64 ? 8 : -8);
        const before = [0, 1, 2].map(t.shaftMotion);
        const load = t.converterState(c).torques;
        const [drive, block] = t.engineReactions(e);
        load[0] += drive;
        load[2] += block;
        t.step(dt);
        const shafts = [0, 1, 2].map(t.shaftMotion);
        const engine = t.engineState(e);
        const tc = t.converterState(c);
        const values = [trial, n, n * dt, engine.throttle, ...shafts.map(s => s.torque)];
        for (const [i, s] of shafts.entries()) {
            const impulse = (s.torque + load[i]) * dt;
            assert.ok(Math.abs(s.inertia * (s.speed - before[i].speed) - impulse) < 1e-12);
            values.push(s.angle, s.speed, s.acceleration);
        }
        warnings[2 * Number(tc.reverseFlow) + Number(tc.wrongDirection)]++;
        values.push(engine.speed, engine.drive, -engine.drive, engine.loss, -engine.loss, Number(engine.backward),
            tc.speedRatio, t.converterSlippage(c), ...tc.torques, Number(tc.reverseFlow), Number(tc.wrongDirection));
        const row = rows[count++];
        assert.equal(values.length, row.length);
        values.forEach((x, i) => {
            const error = Math.abs(x - row[i]);
            maxError = Math.max(maxError, error);
            assert.ok(error < 1e-9, [trial, n, i, x, row[i]].join(" "));
        });
        t.restore(t.checkpoint());
        assert.deepEqual(t.engineCurves(e), { shafts: [0, 2], torque, losses });
        assert.deepEqual(t.converterCurves(c), { shafts: [0, 1, 2], capacity, torqueRatio });
    }
}
assert.equal(count, rows.length);
assert.ok(warnings.every(n => n > 0));

// Reverse at 0.536 s. The squared capacity-scaled pump speed is just above a rounding midpoint.
{
    const t = await createShaftSystem(module);
    for (const speed of [60.38322788211137, 8.79188373892562, 0.0033238252909882585]) {
        t.addShaft({ inertia: 1, speed });
    }
    const c = t.addTorqueConverter(0, 1, 2, [[0, 15], [0.25, 15]], [[0, 2], [0.25, 1.8]]);
    assert.deepEqual(t.converterState(c).torques, [-16.205040930946634, 30.523110024501765, -14.318069093555131]);
}
console.log({ steps: count, warnings, maxError });
