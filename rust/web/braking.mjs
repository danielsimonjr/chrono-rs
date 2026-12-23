// Four shaft brakes stop an HMMWV driveline against continuing drive torque.
// The negative axle speeds correspond to forward wheel rotation.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spec = await readFile(process.argv[4] ?? new URL("BrakeShafts.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true });
const ratio = -0.2, inertia = 2, initial = 100, drive = 200, pedal = 0.2;
const axles = Array.from({ length: 4 }, () => train.addShaft({ inertia, speed: ratio * initial }));
const line = system.addHmmwv4WD(chassis, axles);
train.setTorque(line.drive, drive);
const brakes = axles.map(id => system.addBrake(chassis, id, spec));
for (const brake of brakes) train.setModulation(brake.clutch, pedal);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

// Reflect the two carriers and four wheels to the driveshaft. The four
// brake shafts are attached to the fixed chassis, so they do not spin up.
const reflected = 3 * 0.5 + ratio ** 2 * (2 * 0.6 + 4 * inertia);
const limit = pedal * JSON.parse(spec)["Maximum Torque"];
const acceleration = (drive + 4 * ratio * limit) / reflected;
const holding = -drive / (4 * ratio);
assert.ok(acceleration < 0 && holding < limit);
const dt = 0.005;
function near(actual, expected, tolerance = 1e-6) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

console.log("time_s,drive_rad_s,expected_rad_s,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,limit_Nm,expected_Nm,fl_Nm,fr_Nm,rl_Nm,rr_Nm");
let previous = initial;
for (let i = 1; i <= 160; i++) {
    system.step(dt);
    const time = i * dt;
    const speed = train.state(line.drive).speed;
    const wheels = axles.map(id => train.state(id).speed);
    const efforts = brakes.map(system.brakeTorque);
    const expected = Math.max(0, initial + acceleration * time);
    // The last sliding step needs only the remaining stopping impulse.
    const braking = (reflected * (expected - previous) / dt - drive) / (4 * ratio);
    near(speed, expected);
    for (const [j, brake] of brakes.entries()) {
        near(wheels[j], ratio * expected);
        near(train.state(brake.shaft).speed, 0);
        near(system.brakeLimit(brake), limit);
        near(efforts[j], braking, 1e-5);
        assert.ok(efforts[j] >= 0 && efforts[j] <= limit + 1e-6);
        if (previous === 0) near(efforts[j], holding, 1e-5);
    }
    console.log([time, speed, expected, ...wheels, limit, braking, ...efforts]
        .map(value => value.toFixed(9)).join(","));
    previous = expected;
}
assert.equal(previous, 0);
