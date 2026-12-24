// Two identical spheres start in pure rolling. The second has a Schwartz
// rolling resistance torque. Both have the same sliding friction law.
import { readFile } from "node:fs/promises";
import { createDem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.1, mass = 0.5, stiffness = 5e6, g = 9.81;
const dt = 0.0001, initialSpeed = 0.4, wall = 0.05;
// Balance the normal Hertz spring against gravity to hold the lever arm fixed.
const overlap = (mass * g * Math.sqrt(radius) / stiffness) ** (2 / 3);
const arm = radius - overlap;
const inertia = 0.4 * mass * radius ** 2;
const friction = { mode: "single", coefficient: 0.35, stiffness: 1e7, damping: 4000 };
const config = {
    radius, mass, stiffness, friction, damping: 1000, gravity: [0, 0, -g],
    min: [-1, -1, 0], max: [1, 1, 1],
    particles: [{ position: [0, 0, arm], velocity: [initialSpeed, 0, 0],
        angularVelocity: [0, initialSpeed / arm, 0] }],
};
const free = await createDem(bytes, config);
const resisted = await createDem(bytes, { ...config, rollingResistance: { pair: 0, wall } });

// About the floor contact, sliding friction contributes no moment. The
// rolling torque removes angular momentum at a constant rate while moving.
const torque = wall * mass * g * arm;
const momentumPerSpeed = mass * arm + inertia / arm;
const deceleration = torque / momentumPerSpeed;
// For unsaturated sliding friction F = -drag*slip, the torque adds a
// constant slip increment per step, opposed by a geometric relaxation.
const drag = Math.sqrt(overlap / radius) * (friction.stiffness * dt + friction.damping * mass);
const relaxation = drag * dt * (1 / mass + arm ** 2 / inertia);
const steadySlip = dt * arm * torque / (inertia * relaxation);
let maxImpulseError = 0, maxSpeedError = 0, maxFreeError = 0, finalSpeed;
console.log("time_s,free_m_s,resisted_m_s,analytic_m_s,spin_rad_s,slip_m_s,angular_impulse_Nms,analytic_impulse_Nms");
for (let step = 0; step <= 5000; step += 20) {
    if (step) {
        await free.step(dt, 20);
        await resisted.step(dt, 20);
    }
    const time = step * dt;
    const control = free.particle(0).velocity[0];
    const speed = resisted.particle(0).velocity[0];
    const spin = resisted.angularVelocity(0)[1];
    const slip = speed - arm * spin;
    const impulse = mass * arm * (initialSpeed - speed) + inertia * (initialSpeed / arm - spin);
    const expectedSlip = steadySlip * (1 - (1 - relaxation) ** step);
    const expected = initialSpeed - deceleration * time + inertia * expectedSlip / (arm * momentumPerSpeed);
    maxImpulseError = Math.max(maxImpulseError, Math.abs(impulse - torque * time));
    maxSpeedError = Math.max(maxSpeedError, Math.abs(speed - expected));
    maxFreeError = Math.max(maxFreeError, Math.abs(control - initialSpeed),
        Math.abs(arm * free.angularVelocity(0)[1] - initialSpeed));
    if (!(arm * spin >= 1e-4 && drag * Math.abs(slip) < friction.coefficient * mass * g)) {
        throw new Error("Sphere stopped or sliding friction saturated");
    }
    finalSpeed = speed;
    console.log([time, control, speed, expected, spin, slip, impulse, torque * time].join(","));
}
free.dispose();
resisted.dispose();
console.error(JSON.stringify({ deceleration, finalSpeed, maxImpulseError, maxSpeedError, maxFreeError }));
if (!(finalSpeed < 0.75 * initialSpeed && maxImpulseError < 1e-10 && maxSpeedError < 1e-9 && maxFreeError < 1e-9)) {
    throw new Error("Unexpected coasting speed or rolling torque impulse");
}
