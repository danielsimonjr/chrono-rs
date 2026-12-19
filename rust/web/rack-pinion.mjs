// A pinion drives a guided rack one turn forward and back under constant load.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
const radius = 0.05, mass = 2, inertia = 0.02, load = 10;
const center = [0, 0, 0], shaft = [0, 0, 1], direction = [1, 0, 0];
const start = [0, -radius, 0];
const base = scene.addBody({ fixed: true });
const pinion = scene.addBody({ position: center });
const rack = scene.addBody({ mass, position: start });
scene.setInertia(pinion, [0.01, 0.01, inertia]);
scene.addRevolute(base, pinion, center, shaft);
scene.addPrismatic(base, rack, start, direction);
const motor = scene.addRotationMotor(base, pinion, shaft, 0);
const mesh = scene.addRackPinion(pinion, rack, shaft, direction, radius);
scene.addLoad(rack, { force: [-load, 0, 0] });

const steps = 500, dt = 1 / steps;
const angle = t => Math.PI * (1 - Math.cos(2 * Math.PI * t));
function near(actual, expected, tolerance = 1e-8) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

console.log("time_s,command_rad_s,rack_m,expected_m,rack_m_s,mesh_N,expected_N,motor_Nm,expected_Nm");
let previous = 0;
for (let i = 1; i <= steps; i++) {
    const t = i * dt;
    // Command the interval-average speed so each step lands on the cosine trajectory.
    const command = (angle(t) - angle(t - dt)) / dt;
    scene.setMotorSpeed(motor, command);
    scene.step(dt);

    // The mesh accelerates the rack and balances the applied force. The
    // motor supplies both the mesh torque and the pinion's angular impulse per second.
    const alpha = (command - previous) / dt;
    const expectedForce = load + mass * radius * alpha;
    const expectedTorque = inertia * alpha + radius * expectedForce;
    const force = scene.driveReaction(mesh), torque = scene.driveReaction(motor);
    const { position, velocity } = scene.state(rack);
    near(scene.state(pinion).angularVelocity[2], command);
    near(position[0], radius * angle(t));
    near(position[1], -radius);
    near(position[2], 0);
    near(velocity[0], radius * command);
    near(force, expectedForce, 1e-6);
    near(torque, expectedTorque, 1e-6);
    if (i % 5 === 0 || i === 1 || i === steps / 2 + 1) {
        console.log([t, command, position[0], radius * angle(t), velocity[0], force, expectedForce,
            torque, expectedTorque].map(x => x.toFixed(9)).join(","));
    }
    previous = command;
}
