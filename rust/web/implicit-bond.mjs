// A stiff axial bond between a fixed node and a moving mass. Backward
// Euler stays stable at omega*dt = 2.5 but damps the motion substantially.
// Compare with a smaller step and the continuous damped oscillator.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const rest = 0.1, volume = 0.001, young = 2e6, density = 1200, damping = 0.0002;
const initialSpeed = 0.5, dt = 0.0025, refinement = 100;
const config = {
    nodes: [
        { position: [0, 0, 0], volume, fixed: true },
        { position: [rest, 0, 0], volume, velocity: [initialSpeed, 0, 0] },
    ],
    young, density, damping, horizon: 0.15, maxStretch: 0.02,
    implicit: { tolerance: 1e-12, maxIterations: 200 },
};
const coarse = await createPeridynamics(source, config);
const fine = await createPeridynamics(source, config);

// For equal node volumes, ChMatterPeriBBimplicit gives K = 6 E V / L².
// Solve m x'' + damping K x' + K x = 0 with x(0) = 0 and x'(0) = v0.
const k = 6 * young * volume / rest ** 2, mass = density * volume;
const decay = damping * k / (2 * mass);
const wd = Math.sqrt(k / mass - decay ** 2);
function reference(step, h) {
    // Backward Euler maps each continuous eigenvalue lambda to
    // 1 / (1 - h lambda). Raise the polar form to the step number.
    const angle = step * Math.atan2(h * wd, 1 + h * decay);
    const scale = initialSpeed * Math.hypot(1 + h * decay, h * wd) ** (-step);
    const x = scale * Math.sin(angle) / wd;
    return { x, v: scale * Math.cos(angle) - decay * x };
}

let positionError = 0, speedError = 0, coarseError = 0, fineError = 0;
let physicalLoss = 0, numericalLoss = 0, balanceError = 0;
let lastX = 0, lastV = initialSpeed;
const initialEnergy = 0.5 * mass * initialSpeed ** 2;
console.log("time_s,coarse_m,discrete_exact_m,fine_m,continuous_m,speed_m_s,energy_J,damper_loss_J,numerical_loss_J");
for (let i = 0; i <= 20; i++) {
    if (i) {
        coarse.step(dt);
        for (let j = 0; j < refinement; j++) fine.step(dt / refinement);
    }
    const state = coarse.state(), node = state.nodes[1];
    const x = node.position[0] - rest, v = node.velocity[0];
    const refined = fine.state().nodes[1].position[0] - rest;
    const exact = initialSpeed * Math.exp(-decay * state.time) * Math.sin(wd * state.time) / wd;
    const expected = reference(i, dt);
    const fineExpected = reference(i * refinement, dt / refinement);
    positionError = Math.max(positionError, Math.abs(x - expected.x), Math.abs(refined - fineExpected.x));
    speedError = Math.max(speedError, Math.abs(v - expected.v));
    coarseError = Math.max(coarseError, Math.abs(x - exact));
    fineError = Math.max(fineError, Math.abs(refined - exact));

    // Multiplying the discrete force balance by the displacement increment
    // separates viscous dissipation from the quadratic loss of backward Euler.
    const energy = state.elasticEnergy + 0.5 * mass * v ** 2;
    if (i) {
        physicalLoss += dt * damping * k * v ** 2;
        numericalLoss += 0.5 * (mass * (v - lastV) ** 2 + k * (x - lastX) ** 2);
    }
    balanceError = Math.max(balanceError, Math.abs(initialEnergy - energy - physicalLoss - numericalLoss));
    lastX = x;
    lastV = v;
    console.log([state.time, x, expected.x, refined, exact, v, energy, physicalLoss, numericalLoss].join(","));
}
console.error(JSON.stringify({ positionError, speedError, coarseError, fineError, balanceError }));
if (!(positionError < 1e-10 && speedError < 1e-9 && balanceError < 1e-9 && fineError < 0.1 * coarseError)) {
    throw new Error("Unexpected implicit bond motion, refinement or energy balance");
}
