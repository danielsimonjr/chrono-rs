// Free vibration of a cantilever with equal initial energies in two modes.
// With no material damping, all energy loss comes from the time integrator.
import { readFile } from "node:fs/promises";
import { createDynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const model = await createDynamics(bytes, {
    nodes: [{ position: [0, 0, 0], fixed: true }, { position: [1, 0, 0] }],
    beams: [{
        a: 0, b: 1, up: [0, 1, 0], ea: 100, gj: 10000, eiy: 1e5, eiz: 2e5,
        massPerLength: 3, polarInertiaPerLength: 3,
    }],
    modes: 2,
});

// For this unit beam the axial mass and torsional inertia at the free
// node are each 3/3 = 1. The two mass-normalized coordinates are therefore
// the tip extension and twist, with angular frequencies 10 and 100 rad/s.
const omega = [10, 100], dt = 0.02, steps = 100;
const displacement = [0.01, 0, 0, 0.001, 0, 0];
const initialEnergy = 0.005;
for (const [i, mode] of model.modes.entries()) {
    if (!(Math.abs(2 * Math.PI * mode.frequency - omega[i]) < 1e-9)) {
        throw new Error("Unexpected axial or torsional mode frequency");
    }
}

function energies(hhtAlpha) {
    model.initialize({ dt, retain: 2, displacement, hhtAlpha });
    return Array.from({ length: steps + 1 }, (_, i) => {
        if (i) model.step();
        const { displacement: q, velocity: v } = model.state();
        return [0, 3].map((index, j) => 0.5 * (v[index] ** 2 + (omega[j] * q[index]) ** 2));
    });
}

const newmark = energies(0), hht = energies(-0.25);
console.log("time_s,newmark_axial_J,newmark_torsion_J,hht_axial_J,hht_torsion_J");
let maxEnergyError = 0;
for (let i = 0; i <= steps; i++) {
    console.log([i * dt, ...newmark[i], ...hht[i]].join(","));
    for (const energy of newmark[i]) {
        maxEnergyError = Math.max(maxEnergyError, Math.abs(energy - initialEnergy));
    }
}
const [axialFraction, torsionFraction] = hht[steps].map(energy => energy / initialEnergy);
console.error(JSON.stringify({ maxEnergyError, axialFraction, torsionFraction }));
if (!(maxEnergyError < 1e-12 && hht[0].every(e => Math.abs(e - initialEnergy) < 1e-12)
    && axialFraction > 0.99 && axialFraction < 1 && torsionFraction > 0 && torsionFraction < 1e-5)) {
    throw new Error("Unexpected Newmark energy drift or HHT modal attenuation");
}
