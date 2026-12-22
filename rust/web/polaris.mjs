// Free-spin test of Polaris.json in zero gravity. With bare rims there is
// no road traction, so measure wheel spin rather than vehicle acceleration.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = file => readFile(process.argv[4] ? join(process.argv[4], file) : new URL(file, import.meta.url), "utf8");
const json = await read("Polaris.json");
const manifest = JSON.parse(json);
const sections = [manifest.Chassis, ...manifest.Axles, ...manifest["Steering Subsystems"], manifest.Driveline];
const parts = Object.create(null);
for (const section of sections) {
    for (const [key, name] of Object.entries(section)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(basename(name));
    }
}
const sim = await createShaftCoupledSystem(bytes);
sim.world.setJointSolver("bb");
const car = sim.addSimpleVehicle(json, parts);
const shafts = [...car.front.shafts, ...car.rear.shafts];
const dt = 0.0001;
const mean = values => values.reduce((a, b) => a + b, 0) / values.length;
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

function advance(scene, i, input, command, pedal) {
    const { world, train } = scene;
    world.setSteering(car.steering.actuator, input);
    // Below 20 N m Chrono leaves the previous shaft torques in place.
    // Explicitly clear them before engaging the four shaft brakes.
    if (i === 121) scene.releaseSimpleTorque(car.line);
    const { speed, torques } = scene.applySimpleTorque(car.line, command);
    const rates = shafts.map(id => train.state(id).speed);
    near(speed, 0.25 * mean(rates), 1e-9);
    if (command >= 20) {
        // Equal axle split, then a 0.25 conical gear ratio at each axle.
        near(torques[0] + torques[1], 2 * command, 1e-9);
        near(torques[2] + torques[3], 2 * command, 1e-9);
    } else {
        assert.equal(torques, null);
    }
    for (const brake of car.brakes) train.setModulation(brake.clutch, pedal);
    scene.step(dt);
}

const law = steeringLaw(-28 * Math.PI / 180, dt);
let replay, beforeHold, beforeBraking;
console.log("time_s,command_Nm,brake_fraction,steer_input,arm_deg,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,mean_brake_Nm");
for (let i = 0; i <= 240; i++) {
    const input = 0.015 * Math.sin(Math.PI * i / 120) ** 3;
    const command = i === 0 || i > 120 ? 0 : i <= 96 ? 180 : 10;
    const pedal = i > 120 ? 0.04 : 0;
    if (i) advance(sim, i, input, command, pedal), law.step(input);
    if (replay) advance(replay, i, input, command, pedal);
    if (i === 100) {
        const checkpoint = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 4 !== 0) continue;
    const arm = sim.world.steeringState(car.steering.actuator).displacement * 180 / Math.PI;
    near(arm, law.angle * 180 / Math.PI, 1e-7);
    const spin = car.wheels.map(id => sim.world.wheelState(id).omega);
    const torque = i ? mean(car.brakes.map(brake => sim.brakeTorque(brake))) : 0;
    near(torque, 2000 * pedal, 1e-5);
    if (i === 96) beforeHold = mean(spin);
    if (i === 120) {
        beforeBraking = mean(spin);
        assert.ok(beforeHold > 0 && beforeBraking > beforeHold);
    }
    if (i === 240) assert.ok(mean(spin) > 0 && mean(spin) < beforeBraking);
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    console.log([i * dt, command, pedal, input, arm, ...spin, torque].map(x => x.toFixed(10)).join(","));
}
