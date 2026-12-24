// A mass on a damped isolation mount under a persistent sinusoidal force.
// Choose the input phase and initial velocity for a pure steady-state response.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const world = await createSystem(source);
const mass = 2, stiffness = 800, damping = 12;
const base = world.addBody({ fixed: true });
const payload = world.addBody({ mass });
const mount = world.addBushing(payload, base, {
    stiffness: [stiffness, 0, 0, 0, 0, 0],
    damping: [damping, 0, 0, 0, 0, 0],
    // Without this option the damper acts twice in a step, as in Chrono.
    consistentDamping: true,
});

// x = A sin(ωt) solves m x'' + c x' + k x = F sin(ωt + phase).
const frequencyHz = 5, omega = 2 * Math.PI * frequencyHz;
const force = 10;
const real = stiffness - mass * omega ** 2;
const imaginary = damping * omega;
const amplitude = force / Math.hypot(real, imaginary);
const phase = Math.atan2(imaginary, real);
world.setVelocity(payload, [amplitude * omega, 0, 0]);
world.addLoad(payload, {
    force: [force, 0, 0],
    modulation: { type: "sine", amplitude: 1, frequencyHz, phase },
});

// The implicit terms of the mount are first order in the step.
const dt = 0.00002;
let maxPositionError = 0, maxForceError = 0;
console.log("time_s,drive_N,x_m,analytic_x_m,base_force_N,analytic_base_force_N");
for (let i = 0; i <= 50000; i++) {
    if (i) world.step(dt);
    const time = world.time;
    const x = world.state(payload).position[0];
    const transmitted = world.bushingState(mount).wrench[0];
    const expectedX = amplitude * Math.sin(omega * time);
    const expectedForce = stiffness * expectedX + damping * amplitude * omega * Math.cos(omega * time);
    maxPositionError = Math.max(maxPositionError, Math.abs(x - expectedX));
    maxForceError = Math.max(maxForceError, Math.abs(transmitted - expectedForce));
    if (i % 250 === 0) {
        const drive = force * Math.sin(omega * time + phase);
        console.log([time, drive, x, expectedX, transmitted, expectedForce].map(v => v.toFixed(10)).join(","));
    }
}
console.error(JSON.stringify({ amplitude, maxPositionError, maxForceError }));
if (!(maxPositionError < 2e-5 && maxForceError < 0.03)) {
    throw new Error("Bushing response exceeded harmonic solution tolerance");
}
