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
        assert.throws(() => world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], 4), RangeError);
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
console.log(`motor-setpoint-residual: ${rows.length} samples, largest error ${worst}`);
