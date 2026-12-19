// A stretched bar pivots freely about a fixed end. Choose the transverse
// speed so the tension supplies exactly the tip's centripetal force.
import { readFile } from "node:fs/promises";
import { createTrussNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const rest = 1, radius = 1.1, area = 0.002, density = 1000, young = 55000;
const model = await createTrussNetwork(bytes, {
    nodes: [{ position: [0, 0, 0], fixed: true }, { position: [rest, 0, 0] }],
    bars: [{ a: 0, b: 1, area, density, young }],
    gravity: [0, 0, 0], hhtAlpha: 0,
});

const mass = density * area * rest / 2; // half the bar mass at each node
const stiffness = young * area / rest;
const tension = stiffness * (radius - rest);
const omega = Math.sqrt(tension / (mass * radius));
const speed = omega * radius;
const momentum0 = mass * radius * speed;
const energy0 = 0.5 * (mass * speed ** 2 + stiffness * (radius - rest) ** 2);

function orbit(steps, output) {
    const dt = 2 * Math.PI / (omega * steps);
    model.initialize({ displacement: [radius - rest, 0, 0], velocity: [0, speed, 0] });
    let positionError = 0, energyError = 0, momentumError = 0, tensionError = 0;
    for (let i = 0; i <= steps; i++) {
        if (i) model.step(dt);
        const { time, displacement: [ux, y, z], velocity: [vx, vy, vz] } = model.state();
        const x = rest + ux;
        const { force } = model.bar(0);
        const extension = Math.hypot(x, y, z) - rest;
        const energy = 0.5 * (mass * (vx ** 2 + vy ** 2 + vz ** 2) + stiffness * extension ** 2);
        const momentum = mass * (x * vy - y * vx);
        const exactX = radius * Math.cos(omega * time), exactY = radius * Math.sin(omega * time);
        positionError = Math.max(positionError, Math.hypot(x - exactX, y - exactY, z));
        energyError = Math.max(energyError, Math.abs(energy - energy0));
        momentumError = Math.max(momentumError, Math.abs(momentum - momentum0));
        tensionError = Math.max(tensionError, Math.abs(force - tension));
        if (output) console.log([time, x, y, exactX, exactY, force, momentum, energy].join(","));
    }
    // Average-acceleration Newmark preserves this circle but advances the
    // phase by 2 atan(omega dt / 2) each step. Check the final chord error.
    const phaseLag = 2 * Math.PI - steps * 2 * Math.atan(omega * dt / 2);
    const expectedError = 2 * radius * Math.sin(phaseLag / 2);
    console.error(JSON.stringify({ steps, positionError, expectedError, energyError, momentumError, tensionError }));
    if (!(Math.abs(positionError - expectedError) < 1e-7 && energyError < 1e-7
        && momentumError < 1e-7 && tensionError < 1e-6)) {
        throw new Error("Unexpected orbit phase, energy, angular momentum or tension");
    }
    return positionError;
}

console.log("time_s,x_m,y_m,exact_x_m,exact_y_m,tension_N,angular_momentum_kg_m2_s,energy_J");
const errors = [orbit(80, false), orbit(160, false), orbit(320, true)];
for (let i = 1; i < errors.length; i++) {
    const order = Math.log2(errors[i - 1] / errors[i]);
    if (!(Math.abs(order - 2) < 0.02)) throw new Error("Expected second-order orbital convergence");
}
