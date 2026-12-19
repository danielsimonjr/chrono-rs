// Gator rear-wheel-drive rig in zero gravity. Spin the bare rear rims,
// coast with the torque released, then apply the four shaft brakes.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = file => readFile(process.argv[4] ? join(process.argv[4], file) : new URL(file, import.meta.url), "utf8");
const parts = {};
for (const name of ["Chassis", "SingleWishboneFront", "RigidSuspensionRear", "Wheel",
    "BrakeShafts", "RackPinion", "Driveline2WD"]) {
    const file = `Gator_${name}.json`;
    parts[`gator/json/${file}`] = await read(file);
}
const sim = await createShaftCoupledSystem(bytes);
const { world, train } = sim;
world.setJointSolver("bb");
const car = sim.addWheeledVehicle(await read("Gator_Vehicle.json"), parts);
assert.deepEqual(car.driven, [1]);
const dt = 0.00025;

function advance(scene, i, input) {
    scene.world.setSteering(car.steering.actuator, input);
    // The checkpoint must preserve the applied torque until step 121.
    if (i === 1 || i === 121) scene.train.setTorque(car.line.drive, i === 1 ? 160 : 0);
    if (i === 181) {
        for (const brake of car.brakes) scene.train.setModulation(brake.clutch, 0.06);
    }
    scene.step(dt);
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function heading(spindle) {
    const axle = world.directionToWorld(spindle, [0, 1, 0]);
    const [x, y] = world.directionToLocal(car.chassis.body, axle);
    return Math.atan2(-x, y) * 180 / Math.PI;
}

let replay, peak;
console.log("time_s,input,rack_mm,front_yaw_deg,drive_Nm,drive_rad_s,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,rl_brake_Nm,rr_brake_Nm");
for (let i = 0; i <= 300; i++) {
    const input = 0.1 * Math.sin(Math.PI * i / 300) ** 2;
    if (i) advance(sim, i, input);
    if (replay) advance(replay, i, input);
    if (i === 100) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 5 !== 0) continue;
    const rack = world.steeringState(car.steering.actuator).displacement * 1000;
    near(rack, -35 * (55 * Math.PI / 180) * input, 1e-4);
    const [left, right] = car.front.spindles.map(heading);
    const yaw = (left + right) / 2;
    const spin = car.wheels.map(id => world.wheelState(id).omega);
    const rear = (spin[2] + spin[3]) / 2;
    const brake = car.brakes.slice(2).map(id => i ? sim.brakeTorque(id) : 0);
    for (const torque of brake) near(torque, i > 180 ? 800 * 0.06 : 0, 1e-5);
    if (i === 120) {
        peak = rear;
        assert.ok(peak > 1 && Math.max(Math.abs(spin[0]), Math.abs(spin[1])) < 0.1);
    }
    if (i === 150) assert.ok(yaw > 1);
    if (i === 180) near(rear, peak, 0.01);
    if (i === 300) assert.ok(rear > 0 && rear < peak / 2);
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    const command = i > 0 && i <= 120 ? 160 : 0;
    console.log([i * dt, input, rack, yaw, command, train.state(car.line.drive).speed, ...spin, ...brake]
        .map(value => value.toFixed(10)).join(","));
}
