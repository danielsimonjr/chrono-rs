// Load the FMTV driveline and two front brakes from Chrono JSON. A short
// brake pulse splits the branch speeds through the open center differential.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spec = await readFile(process.argv[4] ?? new URL("FMTV_Driveline4WD.json", import.meta.url), "utf8");
const brake = await readFile(process.argv[5] ?? new URL("FMTV_BrakeShafts.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true });
const wheelInertia = 4, torque = 300;
const axles = Array.from({ length: 4 }, () => train.addShaft({ inertia: wheelInertia }));
const line = system.addDrivelineJSON(chassis, axles, spec);
const brakes = axles.slice(0, 2).map(id => system.addBrake(chassis, id, brake));
train.setTorque(line.drive, torque);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

// The FMTV uses matching branches. The central differential carrier is
// the driveshaft itself, so only the two axle boxes add reflected inertia.
const config = JSON.parse(spec), inertia = config["Shaft Inertia"];
const ratio = -config["Gear Ratio"]["Front Conical Gear"];
const branch = inertia["Front Driveshaft"] + ratio ** 2 * (inertia["Front Differential Box"] + 2 * wheelInertia);
const total = inertia.Driveshaft + 2 * branch;
const capacity = JSON.parse(brake)["Maximum Torque"];
const dt = 0.005, start = 80, end = 120, pulse = 0.1;
function near(actual, expected, tolerance = 1e-7) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

console.log("time_s,front_command,drive_rad_s,front_rad_s,rear_rad_s,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,fl_brake_Nm,fr_brake_Nm,fl_Nm,fr_Nm,rl_Nm,rr_Nm");
for (let i = 1; i <= 200; i++) {
    const command = i > start && i <= end ? pulse : 0;
    for (const b of brakes) train.setModulation(b.clutch, command);
    system.step(dt);
    const speed = id => train.state(id).speed;
    const drive = speed(line.drive), [front, rear] = line.branches.map(speed);
    const wheels = axles.map(speed), spindle = system.drivelineSpindleTorques(line);
    const braking = brakes.map(system.brakeTorque);

    // The two reflected brake impulses reduce the mean speed. Equal
    // center-differential torques cancel in the branch speed difference.
    const duration = Math.max(0, Math.min(i, end) - start) * dt;
    const impulse = 2 * ratio * capacity * pulse * duration;
    near(drive, (torque * i * dt + impulse) / total);
    near((front + rear) / 2, drive);
    near(front - rear, impulse / branch);
    for (const value of braking) near(value, capacity * command);

    const reflectedBrake = 2 * ratio * capacity * command;
    const meanAcceleration = (torque + reflectedBrake) / total;
    for (const [j, omega] of wheels.entries()) {
        const isFront = j < 2;
        const acceleration = meanAcceleration + (isFront ? 1 : -1) * reflectedBrake / (2 * branch);
        const brakeTorque = isFront ? capacity * command : 0;
        assert.ok(omega < 0);
        near(omega, ratio * (isFront ? front : rear));
        near(spindle[j], brakeTorque - wheelInertia * ratio * acceleration, 1e-6);
    }
    console.log([i * dt, command, drive, front, rear, ...wheels, ...braking, ...spindle]
        .map(value => value.toFixed(9)).join(","));
}
