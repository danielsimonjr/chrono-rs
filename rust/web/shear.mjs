// A small horizontal kick excites a sphere's tangential contact spring.
// Both runs stay below the Coulomb limit. Only one retains spring stretch.
import { readFile } from "node:fs/promises";
import { createDem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.1, mass = 0.5, stiffness = 5e6, g = 9.81, kick = 0.02;
const friction = { coefficient: 0.5, stiffness: 1e6, damping: 0 };
const overlap = (mass * g * Math.sqrt(radius) / stiffness) ** (2 / 3);
const arm = radius - overlap; // Hertz equilibrium height above the floor
const inertia = 0.4 * mass * radius ** 2;
const config = {
    radius, mass, stiffness, damping: 0, gravity: [0, 0, -g],
    min: [-1, -1, 0], max: [1, 1, 1],
    particles: [{ position: [0, 0, arm], velocity: [kick, 0, 0] }],
};
const run = mode => createDem(bytes, { ...config, friction: { ...friction, mode } });
const multi = await run("multi"), single = await run("single");
const slip = sim => sim.particle(0).velocity[0] - arm * sim.angularVelocity(0)[1];

// For contact slip v and accumulated stretch x, the undamped updates are
// x' = x + dt*v, v' = v - dt*omega²*x'. Choose a step that resolves one
// discrete period in exactly 320 updates, with 2 sin(theta/2) = omega*dt.
const reducedMass = 1 / (1 / mass + arm ** 2 / inertia);
const k = friction.stiffness * Math.sqrt(overlap / radius);
const omega = Math.sqrt(k / reducedMass);
const stepsPerPeriod = 320, theta = 2 * Math.PI / stepsPerPeriod;
const dt = 2 * Math.sin(theta / 2) / omega;
const initialEnergy = 0.5 * reducedMass * kick ** 2;
let slipError = 0, forceError = 0, energyError = 0, peakElastic = 0, peakForce = 0;
console.log("time_s,multi_slip_m_s,analytic_multi_m_s,single_slip_m_s,analytic_single_m_s," +
    "stretch_m,floor_shear_N,slip_energy_J,spring_energy_J");
for (let i = 0; i <= 3 * stepsPerPeriod; i += 4) {
    if (i) {
        await multi.step(dt, 4);
        await single.step(dt, 4);
    }
    const v = slip(multi), control = slip(single);
    const expected = kick * Math.cos((i + 0.5) * theta) / Math.cos(theta / 2);
    const expectedStretch = dt * kick * Math.sin(i * theta) / Math.sin(theta);
    // Without history, the spring uses only the latest slip increment.
    const expectedControl = kick * (1 - (omega * dt) ** 2) ** i;
    const force = multi.wallForces()[12]; // lower Z wall, X component
    const stretch = force / k;
    const kinetic = 0.5 * reducedMass * v ** 2;
    const elastic = 0.5 * k * stretch ** 2;
    // The cross term accounts for the staggered displacement and speed
    // updates. Their discrete energy is invariant without damping or slip caps.
    const invariant = kinetic + elastic + 0.5 * dt * force * v;
    energyError = Math.max(energyError, Math.abs(invariant / initialEnergy - 1));
    slipError = Math.max(slipError, Math.abs(v - expected), Math.abs(control - expectedControl));
    forceError = Math.max(forceError, Math.abs(force - k * expectedStretch));
    peakForce = Math.max(peakForce, Math.abs(force));
    peakElastic = Math.max(peakElastic, elastic);
    console.log([multi.time, v, expected, control, expectedControl, stretch, force, kinetic, elastic].join(","));
}
multi.dispose();
single.dispose();
console.error(JSON.stringify({ period: dt * stepsPerPeriod, peakForce, slipError, forceError, energyError }));
if (!(peakForce < friction.coefficient * mass * g && peakElastic > 0.99 * initialEnergy
    && slipError < 1e-9 && forceError < 1e-8 && energyError < 1e-8)) {
    throw new Error("Unexpected shear oscillation, spring energy or single-step response");
}
