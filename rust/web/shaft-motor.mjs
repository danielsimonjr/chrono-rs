// Three turns in two seconds against a constant load through a reversing gear.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const train = await createShaftSystem(bytes);
const ratio = -0.5, load = 20;
const input = train.addShaft({ inertia: 2 });
const output = train.addShaft({ inertia: 4, torque: load });
const base = train.addShaft({ inertia: 1, fixed: true });
const motor = train.addMotor(input, base, "position", 0);
const gear = train.addGear(input, output, ratio);
if (process.argv[3]) await writeFile(process.argv[3], train.checkpoint(), { flag: "wx" });

const dt = 0.001, steps = 2000;
// Quintic motion with zero velocity and acceleration at both endpoints.
function angle(i) {
    const u = i / steps;
    return 6 * Math.PI * u * u * u * (10 + u * (-15 + 6 * u));
}
function near(actual, expected, tolerance = 1e-8) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

console.log("time_s,target_rad,input_rad,output_rad,input_rad_s,output_rad_s,motor_Nm,gear_Nm");
let previousSpeed = 0;
for (let i = 1; i <= steps; i++) {
    const target = angle(i);
    train.setMotorTarget(motor, target);
    train.step(dt);
    const a = train.state(input), b = train.state(output);
    const effort = train.reaction(motor), multiplier = train.reaction(gear);

    // The position motor enforces the end angle. Its discrete speed is the
    // interval average and its torque accelerates both reflected inertias.
    const speed = (target - angle(i - 1)) / dt;
    const acceleration = (speed - previousSpeed) / dt;
    const expectedTorque = (2 + 4 * ratio ** 2) * acceleration - ratio * load;
    near(a.angle, target);
    near(b.angle, ratio * target);
    near(a.speed, speed);
    near(b.speed, ratio * speed);
    near(effort, expectedTorque, 3e-6);
    // The gear's constraint row is ratio * speedA - speedB, so its
    // multiplier acts with a minus sign on the loaded output shaft.
    near(multiplier, load - 4 * ratio * acceleration, 3e-6);
    previousSpeed = speed;
    if (i % 10 === 0) {
        console.log([i * dt, target, a.angle, b.angle, a.speed, b.speed, effort, multiplier]
            .map(value => value.toFixed(8)).join(","));
    }
}
