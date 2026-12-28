// Setpoint motors through Wasm: the table of motor_setpoint_residual.rs (compiled ChLinkMotorRotationAngle and
// ChLinkMotorLinearPosition with a ChFunctionSetpoint, corrected toward the setpoint of the last step, the default). Tolerance 1e-11
// relative to the larger of one and the expected value. Rejected calls leave the motor as it was.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-setpoint-residual.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 180);
const TOLERANCE = 1e-11, TRAVEL = 1;
let worst = 0;
for (let scene = 0; scene < 2; scene++) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const body = world.addBody({ mass: scene === 0 ? 2 : 3 });
    world.setInertia(body, [0.1, 0.1, 0.2]);
    const truss = world.addBody({ mass: 1, fixed: true });
    let motor;
    if (scene === 0) {
        assert.throws(() => world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], 7), RangeError);
        assert.throws(() => world.addAngleSetpointMotor(body, body, [0, 0, 0], [1, 0, 0, 0], TRAVEL), RangeError);
        assert.throws(() => world.addAngleSetpointMotor(body, truss, [0, 0, 0], [0, 0, 0, 0], TRAVEL), RangeError);
        assert.throws(() => world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], NaN), RangeError);
        assert.throws(() => world.addAngleSetpointMotor(body, truss, [Infinity, 0, 0], [1, 0, 0, 0], TRAVEL), RangeError);
        motor = world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], TRAVEL);
        assert.equal(motor, 1);
        assert.throws(() => world.setPositionSetpoint(motor, 0.1), RangeError);
    } else {
        assert.throws(() => world.addLinearSetpointMotor(truss, body, [0, 0, 0], [0, 0, 0]), RangeError);
        motor = world.addLinearSetpointMotor(truss, body, [0, 0, 0], [0, 0, 1]);
        assert.equal(motor, 0);
        assert.throws(() => world.setPositionSetpoint(motor, NaN), RangeError);
        assert.throws(() => world.setPositionSetpoint(motor, Infinity), RangeError);
        assert.throws(() => world.setSteering(motor, 0.1), RangeError);
    }
    assert.throws(() => world.setStaleResidual(motor, 1), RangeError);
    assert.throws(() => world.setStaleResidual(motor + 1, true), RangeError);
    // The residual of the last Update is the default; switching off and on again changes nothing.
    world.setStaleResidual(motor, false);
    world.setStaleResidual(motor, true);
    for (const v of rows.filter(r => r[0] === scene)) {
        if (scene === 0) world.setSteering(motor, -v[3] / TRAVEL);
        else world.setPositionSetpoint(motor, v[3]);
        world.step(1e-3);
        const s = world.state(body);
        const q = s.orientation[0] * v[5] < 0 ? s.orientation.map(x => -x) : s.orientation;
        const actual = [world.time, ...q, ...s.position, ...s.velocity, ...s.angularVelocity,
            scene === 0 ? 2 * Math.atan2(q[3], q[0]) : s.position[2]];
        const expected = [v[2], ...v.slice(5, 18), v[4]];
        actual.forEach((a, i) => {
            const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
            worst = Math.max(worst, error);
            assert.ok(error < TOLERANCE, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${expected[i]}`);
        });
    }
}
// An angle setpoint motor without the residual of the last Update keeps its history and that switch through a
// checkpoint (drive tag 15): the restored world takes the next step as the one that was not restored.
{
    const make = async () => {
        const w = await createSystem(module, [0, 0, 0]);
        const b = w.addBody({ mass: 2 });
        w.setInertia(b, [0.1, 0.1, 0.2]);
        const t = w.addBody({ mass: 1, fixed: true });
        const m = w.addAngleSetpointMotor(b, t, [0, 0, 0], [1, 0, 0, 0], 1);
        w.setStaleResidual(m, false);
        return { w, b, m };
    };
    const kept = await make(), restored = await make();
    for (const input of [0.1, 0.3]) {
        for (const s of [kept, restored]) {
            s.w.setSteering(s.m, input);
            s.w.step(1e-3);
        }
    }
    restored.w.restore(restored.w.checkpoint());
    assert.deepEqual(restored.w.setpointState(restored.m), kept.w.setpointState(kept.m));
    for (const s of [kept, restored]) {
        s.w.setSteering(s.m, 0.6);
        s.w.step(1e-3);
    }
    assert.deepEqual(restored.w.state(restored.b), kept.w.state(kept.b));
}
console.log(`motor-setpoint-residual: ${rows.length} samples, largest error ${worst}`);

// Two tangential sphere passes refresh all NSC motors on steps 1, 2, 4 and 5.
// The second free step of each pass still uses the previous setpoint.
const contactRows = (await readFile(new URL("motor-setpoint-contact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(contactRows.length, 12);
for (let scene = 0; scene < 2; scene++) {
    const w = await createSystem(module, [0, 0, 0]);
    w.setNsc();
    w.setJointSolver("chrono-psor");
    w.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const body = w.addBody({ mass: scene === 0 ? 2 : 3 });
    w.setInertia(body, [0.1, 0.1, 0.2]);
    const fixed = w.addBody({ mass: 1, fixed: true });
    const drive = scene === 0 ? w.addAngleSetpointMotor(body, fixed, [0, 0, 0], [1, 0, 0, 0], TRAVEL)
        : w.addLinearSetpointMotor(fixed, body, [0, 0, 0], [0, 0, 1]);
    for (const [x, y] of [[10, 0], [20, -1.8]]) {
        w.addBody({ mass: 1, position: [x, 0, 0], fixed: true, radius: 0.5 });
        const moving = w.addBody({ mass: 1, position: [x + 0.98, y, 0], radius: 0.5 });
        w.setVelocity(moving, [0, 600, 0]);
    }
    for (let i = 0; i < 6; i++) {
        if (i % 3 === 1) {
            assert.equal(w.contacts().length, 0);
            assert.throws(() => w.step(0));
            assert.equal(w.contactReports().length, 1);
            if (i === 4) w.restore(w.checkpoint());
        }
        const row = contactRows[6 * scene + i];
        assert.deepEqual(row.slice(0, 3), [scene, i + 1, i % 3 === 0 ? 1 : 0]);
        if (scene === 0) w.setSteering(drive, -row[3] / TRAVEL);
        else w.setPositionSetpoint(drive, row[3]);
        w.step(1e-3);
        assert.equal(w.contactReports().length, row[2]);
        const s = w.state(body);
        const q = s.orientation;
        const state = scene === 0 ? [2 * Math.atan2(q[3], q[0]), s.angularVelocity[2]] : [s.position[2], s.velocity[2]];
        state.forEach((value, j) => assert.ok(Math.abs(value - row[4 + j]) < TOLERANCE,
            `scene ${scene} step ${i + 1}: ${value} vs ${row[4 + j]}`));
    }
}
console.log(`motor-setpoint-contact: ${contactRows.length} samples including checkpoint restarts`);
