// Setpoint motors commanded every fourth step through Wasm: the table of motor_setpoint_substeps.rs (compiled
// ChLinkMotorRotationAngle and ChLinkMotorLinearPosition with a ChFunctionSetpoint that holds its value and rate through
// the steps without a call; a second call at the same time keeps the rate; scene 3 is commanded before every step from
// step 3 on). setpointState gives the value and rate of the function, compared bit for bit: the rate is the difference
// over the difference of the summed system times. Tolerance of the other columns 1e-11 relative to the larger of one
// and the expected value. Rejected calls leave the motor as it was.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-setpoint-substeps.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 240);
assert.ok(rows.every(r => r.length === 19));
// Scene 2 is the angle motor with 6.5 times the schedule and a travel of 6 rad: it turns beyond pi.
const TOLERANCE = 1e-11, DT = 1e-3, TAU = 2 * Math.PI;
const travel = scene => scene === 2 ? 6 : 1;
// The setpoints that the generator gives SetSetpoint before a step.
const everyStep = k => 0.1 + 0.02 * (k - 3) - 0.0003 * (k - 3) * (k - 3);
const calls = (scene, step, scheduled) => {
    const [called, twice, first] = scene === 3 ? [step >= 3 && (step < 40 || step > 44), step === 30 || step === 50, 0.7] :
        [(step - 1) % 4 === 0 && step < 49, step === 21, [1, 0.5, 6.5][scene] * 0.9];
    return !called ? [] : twice ? [first, scheduled] : [scheduled];
};
const frames = (await readFile(new URL("system-output-setpoint.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(frames.length, rows.length);
let frameIndex = 0;
let worst = 0;
for (let scene = 0; scene < 4; scene++) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const body = world.addBody({ mass: scene === 1 ? 3 : 2 });
    world.setInertia(body, [0.1, 0.1, 0.2]);
    const truss = world.addBody({ mass: 1, fixed: true });
    const motor = scene !== 1 ? world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], travel(scene)) :
        world.addLinearSetpointMotor(truss, body, [0, 0, 0], [0, 0, 1]);
    const command = value => scene !== 1 ? world.setAngleSetpoint(motor, -value) :
        world.setPositionSetpoint(motor, value);
    assert.deepEqual(world.setpointState(motor), { value: 0, rate: 0, since: 0, updated: null });
    if (scene !== 1) assert.throws(() => world.setpointState(0), RangeError);
    assert.throws(() => world.setpointState(motor + 1), RangeError);
    for (const v of rows.filter(r => r[0] === scene)) {
        for (const setpoint of calls(scene, v[1], scene === 3 ? everyStep(v[1]) : v[3])) command(setpoint);
        world.step(DT);
        // Restore the command history, turn count and torque projection before writing the frame.
        const kept = world.setpointState(motor);
        world.restore(world.checkpoint());
        assert.deepEqual(world.setpointState(motor), kept);
        const before = world.setpointState(motor);
        assert.throws(() => command(NaN), RangeError);
        assert.deepEqual(world.setpointState(motor), before);
        const s = world.state(body);
        const q = s.orientation[0] * v[6] < 0 ? s.orientation.map(x => -x) : s.orientation;
        const sign = scene !== 1 ? -1 : 1;
        // Angular drives measure the truss relative to the moving body in these scenes.
        // Read the actual output coordinate without inferring turns from the reference.
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(v[1]), true);
        const format = scene === 1 ? /POS\/VEL: (\S+) (\S+)\s+FORCE: +(\S+)/ : /ANG\/VEL: (\S+) (\S+)\s+TORQUE: *(\S+)/;
        const output = format.exec(world.finishOutput());
        assert.ok(output);
        const frame = frames[frameIndex++];
        assert.equal(frame.length, 5);
        assert.deepEqual(frame.slice(0, 2), v.slice(0, 2));
        for (let i = 0; i < 3; i++) {
            const value = sign * Number(output[i + 1]), expected = frame[i + 2];
            // Six significant digits in ASCII, seventeen in the C++ reference.
            assert.ok(Math.abs(value - expected) <= 1e-9 + 5e-6 * Math.abs(expected),
                `output scene ${scene} step ${v[1]} field ${i}: ${value} vs ${expected}`);
        }
        assert.ok(sign * before.value === v[3] && sign * before.rate === v[4],
            `scene ${scene} step ${v[1]}: function ${[sign * before.value, sign * before.rate]} vs ${v.slice(3, 5)}`);
        // GetMotorAngle counts the turns: the angle takes the turn of the expected value.
        const angle = 2 * Math.atan2(q[3], q[0]);
        const actual = [world.time, sign * before.value, sign * before.rate,
            scene !== 1 ? angle + TAU * Math.round((v[5] - angle) / TAU) : s.position[2], ...q, ...s.position,
            ...s.velocity, ...s.angularVelocity];
        actual.forEach((a, i) => {
            const e = v[2 + i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst = Math.max(worst, error);
            assert.ok(error < TOLERANCE, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
        });
    }
}
assert.equal(frameIndex, frames.length);

// ChFunctionSetpoint starts with last_x = 0 and last_Y = 0, so a motor added at system time T and commanded with Y at
// once takes the rate Y / T; the clock of a motor added at time zero starts at zero.
for (const angle of [true, false]) {
    const world = await createSystem(module, [0, 0, 0]);
    const body = world.addBody({ mass: 2 });
    const truss = world.addBody({ mass: 1, fixed: true });
    for (let k = 0; k < 4; k++) world.step(DT);
    const T = world.time;
    const motor = angle ? world.addAngleSetpointMotor(body, truss, [0, 0, 0], [1, 0, 0, 0], 1) :
        world.addLinearSetpointMotor(truss, body, [0, 0, 0], [0, 0, 1]);
    assert.deepEqual(world.setpointState(motor), { value: 0, rate: 0, since: T, updated: null });
    if (angle) world.setSteering(motor, 0.4);
    else world.setPositionSetpoint(motor, 0.4);
    assert.deepEqual(world.setpointState(motor), { value: 0.4, rate: 0.4 / T, since: 0, updated: null });
}
// A train position motor with the law { kind: "setpoint" } holds value and rate through steps without a command; its
// state round-trips through setMotorFunction, and records that are not a valid state are refused.
{
    const t = await createShaftSystem(module);
    const a = t.addShaft({ inertia: 1 }), b = t.addShaft({ inertia: 1, fixed: true });
    const id = t.addDrivenMotor(a, b, "position", { kind: "setpoint" });
    t.setMotorSetpoint(id, 0.1);
    t.step(DT);
    t.setMotorSetpoint(id, 0.2);
    for (let k = 0; k < 3; k++) {
        t.step(DT);
        assert.deepEqual(t.drivenMotorState(id).command, [0.2, (0.2 - 0.1) / DT]);
    }
    const { law } = t.drivenMotorState(id);
    assert.deepEqual(law,
        { kind: "setpoint", value: 0.2, rate: (0.2 - 0.1) / DT, clock: DT + DT + DT + DT, lastCall: DT, updated: 0.2 });
    t.setMotorFunction(id, law);
    assert.deepEqual(t.drivenMotorState(id).law, law);
    t.setMotorFunction(id, { ...law, updated: null });
    assert.deepEqual(t.drivenMotorState(id).law, { ...law, updated: null });
    // A value of the last Update apart from the value needs a command at the clock.
    t.setMotorFunction(id, { ...law, updated: 0.1, lastCall: law.clock });
    assert.deepEqual(t.drivenMotorState(id).law, { ...law, updated: 0.1, lastCall: law.clock });
    t.setMotorFunction(id, law);
    for (const bad of [{ rate: NaN }, { clock: -1 }, { lastCall: 1 }, { updated: 0.1 }, { updated: Infinity },
        { value: Infinity }]) {
        assert.throws(() => t.setMotorFunction(id, { ...law, ...bad }), RangeError);
    }
    assert.throws(() => t.setMotorSetpoint(id, NaN), RangeError);
}
console.log(`motor-setpoint-substeps: ${rows.length} samples, largest error ${worst}`);
