// Sweep the ACV articulation while a smooth torque pulse spins the front
// rims. The rear axle is undriven and all four rims are clear of the road.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = file => readFile(process.argv[4] ? join(process.argv[4], file) : new URL(file, import.meta.url), "utf8");
const parts = {};
for (const name of ["FrontChassis", "RearChassis", "Connector", "RigidSuspension", "Wheel", "BrakeSimple", "Driveline2WD"]) {
    const file = `ACV_${name}.json`;
    parts[`articulated_chassis/${file}`] = await read(file);
}
const sim = await createShaftCoupledSystem(bytes);
const { world, train } = sim;
const car = sim.addWheeledVehicle(await read("ACV_Vehicle.json"), parts);
const { chassis, rearChassis, steering, line } = car;
assert.deepEqual(car.driven, [0]);
assert.equal(steering.link, rearChassis.body);
const initial = world.massProperties().center;
const dt = 0.001;
function advance(scene, input, torque) {
    scene.world.setSteering(steering.actuator, input);
    scene.train.setTorque(line.drive, torque);
    scene.step(dt);
}
function distance(a, b) {
    return Math.hypot(...a.map((x, i) => x - b[i]));
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

const law = steeringLaw(-30 * Math.PI / 180, dt, { rate: false });
let replay;
console.log("time_s,input,angle_deg,hitch_gap_m,drive_Nm,drive_rad_s,fl_rad_s,fr_rad_s,rl_rad_s,rr_rad_s,fl_Nm,fr_Nm");
for (let i = 0; i <= 480; i++) {
    const phase = Math.PI * i / 480;
    const input = 0.25 * Math.sin(2 * phase) ** 3;
    const torque = 120 * Math.sin(phase) ** 2;
    if (i) advance(sim, input, torque), law.step(input);
    if (replay) advance(replay, input, torque);
    if (i === 192) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 6 !== 0) continue;
    const angle = world.steeringState(steering.actuator).displacement * 180 / Math.PI;
    near(angle, law.angle * 180 / Math.PI, 1e-7);
    const gap = distance(world.pointToWorld(chassis.body, chassis.rear),
        world.pointToWorld(rearChassis.body, rearChassis.front));
    near(gap, 0, 1e-5);
    near(distance(initial, world.massProperties().center), 0, 1e-9);

    // The open differential splits torque evenly and constrains the carrier
    // to the mean speed of the two front shafts, even as the chassis moves.
    const [a, b] = car.front.shafts.map(id => train.state(id).speed);
    near(train.state(line.carriers[0]).speed, (a + b) / 2, 1e-6);
    const [left, right] = i ? sim.drivelineSpindleTorques(line) : [0, 0];
    near(left, right, 1e-8);
    const spin = car.wheels.map(id => world.wheelState(id).omega);
    if (i === 480) {
        assert.ok(spin[0] > 5 && spin[1] > 5);
        assert.ok(Math.abs(spin[2]) < 0.01 && Math.abs(spin[3]) < 0.01);
    }
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    console.log([i * dt, input, angle, gap, torque, train.state(line.drive).speed, ...spin, left, right]
        .map(value => value.toFixed(12)).join(","));
}
