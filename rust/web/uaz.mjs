// UAZBUS bare-rim test in zero gravity. Steer through the rotary arm while
// a vertical pulse on the front left spindle rolls the solid axle.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = path => readFile(process.argv[4] ? join(process.argv[4], path)
    : new URL(basename(path), import.meta.url), "utf8");
const json = await read("uaz/vehicle/UAZBUS_Vehicle.json");
const manifest = JSON.parse(json);
const parts = Object.create(null);
for (const section of [manifest.Chassis, ...manifest.Axles, ...manifest["Steering Subsystems"], manifest.Driveline]) {
    for (const [key, name] of Object.entries(section)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(name);
    }
}
const sim = await createShaftCoupledSystem(bytes);
const { world } = sim;
world.setJointSolver("bb");
const { chassis, steering, front, rear } = sim.addWheeledVehicle(json, parts);
assert.ok(front.steering && !rear.steering);
const dt = 0.0001;
function advance(scene, input, load) {
    scene.world.setSteering(steering.actuator, input);
    scene.world.applyForce(front.spindles[0], [0, 0, load]);
    scene.step(dt);
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function heading(spindle) {
    const axle = world.directionToWorld(spindle, [0, 1, 0]);
    const [x, y] = world.directionToLocal(chassis.body, axle);
    return Math.atan2(-x, y) * 180 / Math.PI;
}

const law = steeringLaw(-12.5 * Math.PI / 180, dt);
let replay;
console.log("time_s,input,left_load_N,arm_deg,left_yaw_deg,right_yaw_deg,fl_mm,fr_mm,rl_mm,rr_mm,fl_spring_N,fl_shock_N");
for (let i = 0; i <= 160; i++) {
    const input = 0.12 * Math.sin(Math.PI * i / 160) ** 2;
    const load = i > 32 && i <= 128 ? 9000 : 0;
    if (i) advance(sim, input, load), law.step(input);
    if (replay) advance(replay, input, load);
    if (i === 64) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 4 !== 0) continue;
    const angle = world.steeringState(steering.actuator).displacement * 180 / Math.PI;
    near(angle, law.angle * 180 / Math.PI, 1e-7);
    const [left, right] = front.spindles.map(heading);
    const springs = [...front.springs, ...rear.springs].map(id => world.springState(id));
    const shock = world.springState(front.shocks[0]);
    // The degressive shock uses different compression and extension factors.
    const v = shock.velocity;
    near(shock.force, -16336.2817986669 * v / (1 + (v < 0 ? 3 : 1) * Math.abs(v)), 1e-7);
    // Both stops are on their flat 125 kN branches throughout this test:
    // 0.28 - length and length - 0.12 are each at least 60 mm.
    for (const spring of springs) {
        if (i === 0) near(spring.length, 0.2, 1e-10);
        assert.ok(spring.length >= 0.18 && spring.length <= 0.22);
        near(spring.force, 102643.885771329 * (0.2621225507207084 - spring.length), 1e-6);
    }
    if (i === 80) assert.ok(left > 0.5 && right > 0.5);
    if (i === 128) assert.ok(springs[1].length - springs[0].length > 0.001);
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    console.log([i * dt, input, load, angle, left, right, ...springs.map(s => 1000 * s.length),
        springs[0].force, shock.force].map(x => x.toFixed(10)).join(","));
}
