// MROLE 6WD launch. The middle and rear axles drive first. After one second
// the hang-on clutch spins up the unloaded front axle and then holds it.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true });
const loads = [0, 0, 20, 20, 35, 35], inertia = 2, torque = 120, ratio = -0.2;
const axles = loads.map(torque => train.addShaft({ inertia, torque }));
const line = system.addDriveline("mrole", chassis, axles);
train.setTorque(line.drive, torque);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

// Reduce each branch to its longitudinal shaft. The two rear branches
// share a differential, so the drive speed is their mean throughout.
const branch = 0.5 + ratio ** 2 * (0.6 + 2 * inertia);
const tandem = 0.5 + 2 * branch;
const net = torque + ratio * loads.reduce((a, b) => a + b);
const dt = 0.002, engage = 501, capacity = 100;
const speed = id => train.state(id).speed;
function near(actual, expected, tolerance = 1e-7) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

let previousFront = 0;
console.log("time_s,engaged,drive_rad_s,front_rad_s,middle_rad_s,rear_rad_s,slip_rad_s,clutch_Nm,fl_Nm,fr_Nm,ml_Nm,mr_Nm,rl_Nm,rr_Nm");
for (let i = 1; i <= 1000; i++) {
    if (i === engage) train.setModulation(line.hangOn, 1);
    const previous = axles.map(speed);
    system.step(dt);
    const t = i * dt, drive = speed(line.drive);
    const [front, middle, rear] = line.branches.map(speed);
    const spindle = system.drivelineSpindleTorques(line);
    const clutch = train.reaction(line.hangOn);

    // During slip the clutch accelerates the front branch at its torque
    // limit. At synchronization all three branches share the mean motion.
    const freeFront = capacity * Math.max(0, i - engage + 1) * dt / branch;
    const synchronized = net * t / (tandem + branch);
    const expectedFront = Math.min(freeFront, synchronized);
    near(front, expectedFront);
    near(drive, (net * t - branch * expectedFront) / tandem);
    near(clutch, -branch * (expectedFront - previousFront) / dt, 1e-6);
    near(drive, (middle + rear) / 2);
    previousFront = expectedFront;
    for (const [j, branchSpeed] of [front, middle, rear].entries()) {
        near(speed(line.carriers[j]), ratio * branchSpeed);
        for (const wheel of [2 * j, 2 * j + 1]) {
            const omega = speed(axles[wheel]);
            near(omega, ratio * branchSpeed);
            near(spindle[wheel], loads[wheel] - inertia * (omega - previous[wheel]) / dt, 1e-6);
        }
    }
    if (i < engage) near(spindle[0], 0);
    if (i === 1000) {
        near(front, drive);
        assert.ok(spindle[0] > 0 && Math.abs(clutch) < capacity);
    }
    if (i % 5 === 0 || i === engage) {
        console.log([t, Number(i >= engage), drive, front, middle, rear, drive - front, clutch, ...spindle]
            .map(value => value.toFixed(9)).join(","));
    }
}
