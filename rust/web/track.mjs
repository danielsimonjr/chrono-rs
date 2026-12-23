// M113 brake differential steering. Accelerate straight, then slow the left
// sprocket to rest while the open differential drives the right sprocket.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spec = await readFile(process.argv[4] ?? new URL("M113_TrackDrivelineBDS.json", import.meta.url), "utf8");
const brake = await readFile(process.argv[5] ?? new URL("M113_TrackBrakeShafts.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true });
const inertia = 4, torque = 500, ratio = -0.5;
const axles = [train.addShaft({ inertia }), train.addShaft({ inertia })];
const line = system.addTrackDriveline(chassis, axles, spec);
const brakes = axles.map(id => system.addBrake(chassis, id, brake));
train.setTorque(line.drive, torque);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

const dt = 0.0025, start = 80, steering = 0.1;
const capacity = JSON.parse(brake)["Maximum Torque"] * steering;
const longitudinal = 0.5 + 0.6 * ratio ** 2;
const total = longitudinal + 2 * inertia * ratio ** 2;
const straight = torque / total, turning = (torque + ratio * capacity) / total;
function near(actual, expected, tolerance = 1e-7) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

let lastLeft = 0, lastRight = 0;
console.log("time_s,steering,drive_rad_s,left_sprocket_rad_s,right_sprocket_rad_s,left_brake_Nm,right_brake_Nm,left_sprocket_Nm,right_sprocket_Nm");
for (let i = 1; i <= 320; i++) {
    const command = i > start ? steering : 0;
    const inputs = system.trackBraking(command, 0);
    near(inputs[0], command);
    near(inputs[1], 0);
    brakes.forEach((b, j) => train.setModulation(b.clutch, inputs[j]));
    system.step(dt);
    const t = i * dt;
    const drive = train.state(line.drive).speed;
    // Forward sprocket speeds and torques have the opposite sign to the shafts.
    const [left, right] = axles.map(id => -train.state(id).speed);
    const [a, b] = system.sprocketTorques(line);
    const [brakeLeft, brakeRight] = brakes.map(system.brakeTorque);

    // While sliding, the brake changes the L-R speed difference by -B dt/I.
    // The left speed stops at zero. Eliminating the right speed from the
    // angular impulse balance gives the drive speed even during engagement.
    const straightTime = Math.min(i, start) * dt;
    const expectedLeft = Math.max(0, -ratio * straight * straightTime
        + (-ratio * turning - capacity / (2 * inertia)) * (t - straightTime));
    const expectedDrive = (torque * t - 2 * ratio * inertia * expectedLeft)
        / (longitudinal + 4 * ratio ** 2 * inertia);
    const expectedRight = -2 * ratio * expectedDrive - expectedLeft;
    const effort = inertia * (expectedRight - lastRight) / dt;
    near(drive, expectedDrive);
    near(left, expectedLeft);
    near(right, expectedRight);
    near(left + right, -2 * ratio * drive);
    near(a, effort, 1e-5);
    near(b, effort, 1e-5);
    near(brakeLeft, effort - inertia * (expectedLeft - lastLeft) / dt, 1e-5);
    near(brakeRight, 0);
    if (i === 320) assert.ok(Math.abs(left) < 1e-7 && right > 0 && brakeLeft < capacity);
    lastLeft = expectedLeft;
    lastRight = expectedRight;
    console.log([t, command, drive, left, right, brakeLeft, brakeRight, a, b]
        .map(value => value.toFixed(9)).join(","));
}
