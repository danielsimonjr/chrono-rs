// ChShaftsTorsionSpring and ChShaftsAppliedTorque. See shaft-torque.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-torque.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
let index = 0, maxError = 0;
for (const fixed of [false, true]) {
    const t = await createShaftSystem(module);
    t.addShaft({ inertia: 2, angle: 0.375, speed: 0.25 });
    t.addShaft({ inertia: 0.5, angle: -0.125, speed: -0.125 });
    t.addShaft({ inertia: 1.25, angle: 0.5, speed: fixed ? 0 : -0.5, fixed });
    const spring = t.addTorsionLoad(0, 1);
    const motor = t.addMotor(1, 2, "torque", 0);
    assert.equal(t.torqueState(spring).acceleration, null);
    const ids = [0, 1, 2];
    for (const i of ids) t.setShaftMotion(i);
    for (let n = 1; n <= 96; ++n) {
        const row = rows[index++];
        assert.equal(row.length, 27);
        assert.deepEqual(row.slice(0, 3), [+fixed, n, n * dt]);
        if ([2, 13, 33, 49, 65, 81].includes(n)) t.setTorsionCoefficients(spring, row[3], row[4]);
        t.setTorque(0, row[5]);
        t.setMotorTarget(motor, row[7]);
        const applied = t.torsionState(spring).torque;
        const initial = ids.map(i => t.state(i).speed);
        t.step(dt);
        const a = t.torqueState(spring), b = t.torqueState(motor);
        assert.deepEqual(a.shafts, [0, 1]);
        assert.deepEqual(b.shafts, [1, 2]);
        assert.equal(b.spring, null);
        assert.equal(a.bilateralConstraints, 0);
        assert.equal(b.bilateralConstraints, 0);
        assert.equal(t.reaction(spring), applied);
        assert.equal(t.reaction(motor), b.reactions[0]);
        const values = [...a.spring, t.shaftMotion(0).torque, applied, t.motorState(motor).target];
        const torques = [applied, b.reactions[0] - applied, b.reactions[1]];
        for (const i of ids) {
            const s = t.shaftMotion(i);
            values.push(s.angle, s.speed, s.acceleration);
            const delta = s.inertia * (s.speed - initial[i]);
            if (!s.fixed) assert.ok(Math.abs(delta - dt * (s.torque + torques[i])) < 1e-12);
        }
        for (const s of [a, b]) values.push(s.angle, s.speed, s.acceleration, ...s.reactions);
        values.forEach((x, i) => {
            const error = Math.abs(x - row[i + 3]);
            assert.ok(error < 1e-10, `row ${index} column ${i + 3}: ${x} vs ${row[i + 3]}`);
            maxError = Math.max(maxError, error);
        });
        const bytes = t.checkpoint();
        t.restore(bytes);
        assert.deepEqual(t.checkpoint(), bytes);
    }
    const before = t.checkpoint();
    assert.throws(() => t.setTorsionCoefficients(spring, -1, 1), RangeError);
    assert.throws(() => t.setTorsionCoefficients(spring, 1, NaN), RangeError);
    assert.throws(() => t.setTorsionCoefficients(motor, 1, 1), RangeError);
    assert.throws(() => t.addTorsionLoad(0, 0), RangeError);
    assert.throws(() => t.addTorsionLoad(0, 1, 2, -3), RangeError);
    assert.deepEqual(t.checkpoint(), before);
}
assert.equal(index, rows.length);
console.log(`Torque couples: ${index} Chrono steps, max absolute error ${maxError}`);
