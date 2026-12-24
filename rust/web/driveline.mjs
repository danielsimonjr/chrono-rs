// Launch under unequal wheel loads, then engage all three HMMWV locks.
// Axle shaft speeds are negative in forward motion. Chrono's spindle torque
// has the opposite sign to the internal torque applied to each axle shaft.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const system = await createShaftCoupledSystem(bytes);
const { train, world } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true });
const loads = [10, 22, 15, 43], inertia = 2, torque = 120, ratio = -0.2;
const axles = loads.map(torque => train.addShaft({ inertia, torque }));
const line = system.addHmmwv4WD(chassis, axles);
train.setTorque(line.drive, torque);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

// Equal branch inertias decouple the mean motion from the wheel-speed
// differences. Internal clutch torques cancel in this balance even in slip.
const reflected = 3 * 0.5 + ratio ** 2 * (2 * 0.6 + 4 * inertia);
const acceleration = (torque + ratio * loads.reduce((a, b) => a + b)) / reflected;
const dt = 0.002, engage = 501;
const speed = id => train.state(id).speed;
function near(actual, expected, tolerance = 1e-7) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

console.log("time_s,lock_command,drive_rad_s,front_rad_s,rear_rad_s,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,fl_Nm,fr_Nm,rl_Nm,rr_Nm");
for (let i = 1; i <= 1000; i++) {
    if (i === engage) {
        for (const id of line.locks) train.setModulation(id, 1);
    }
    const previous = axles.map(speed);
    system.step(dt);
    const drive = speed(line.drive), branches = line.branches.map(speed);
    const wheels = axles.map(speed), spindle = system.drivelineSpindleTorques(line);
    const locked = i >= engage;
    near(drive, acceleration * i * dt);
    near(drive, (branches[0] + branches[1]) / 2);
    for (let j = 0; j < 2; j++) {
        const carrier = speed(line.carriers[j]);
        near(carrier, ratio * branches[j]);
        near(carrier, (wheels[2 * j] + wheels[2 * j + 1]) / 2);
    }
    for (let j = 0; j < 4; j++) {
        const net = inertia * (wheels[j] - previous[j]) / dt;
        near(spindle[j], loads[j] - net, 1e-6);
    }
    for (const id of line.locks) assert.ok(Math.abs(train.reaction(id)) <= (locked ? 100 : 0) + 1e-8);
    if (!locked) {
        // An open differential splits torque equally, leaving the external
        // load difference to accelerate the two wheels relative to each other.
        for (const j of [0, 2]) {
            near(spindle[j], spindle[j + 1]);
            near(wheels[j] - wheels[j + 1], (loads[j] - loads[j + 1]) * i * dt / inertia);
        }
    } else if (i === engage) {
        assert.ok(line.locks.every(id => Math.abs(train.reaction(id)) > 99.99));
    } else if (i >= 650) {
        // Once the clutches have synchronized, the torques differ instead.
        for (let j = 0; j < 4; j++) {
            near(wheels[j], ratio * drive);
            near(spindle[j], loads[j] - inertia * ratio * acceleration, 1e-6);
        }
    }
    if (i % 5 === 0 || i === engage) {
        console.log([i * dt, Number(locked), drive, ...branches, ...wheels, ...spindle]
            .map(value => value.toFixed(9)).join(","));
    }
}
