// Free oscillation of a two-metre cantilever in the first bending mode.
import { readFile } from "node:fs/promises";
import { createDynamics } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const nodes = Array.from({length: 7}, (_, i) => ({position: [i / 3, 0, 0], fixed: i === 0}));
const beams = Array.from({length: 6}, (_, a) => ({
    a, b: a + 1, up: [0, 1, 0], ea: 2000, gj: 10, eiy: 8, eiz: 2,
    massPerLength: 2, polarInertiaPerLength: 0.02,
}));
const model = await createDynamics(source, { nodes, beams, modes: 6 });
const tip = model.dofs - 5;
const { frequency, shape } = model.modes[0];
const displacement = shape.map(x => 0.01 * x / shape[tip]);
const dt = 1 / (400 * frequency);
function response(retain) {
    model.initialize({ dt, displacement, retain });
    return Array.from({ length: 401 }, (_, step) => {
        if (step) model.step();
        return model.state().displacement[tip];
    });
}
const full = response(0), reduced = response(1);
const exactHz = 1.875104068711961 ** 2 / (8 * Math.PI);
let maxError = 0, reductionError = 0;
console.log("time_s,full_tip_m,one_mode_tip_m,analytical_tip_m");
for (let i = 0; i < full.length; i++) {
    const time = dt * i;
    const exact = 0.01 * Math.cos(2 * Math.PI * exactHz * time);
    maxError = Math.max(maxError, Math.abs(full[i] - exact));
    reductionError = Math.max(reductionError, Math.abs(full[i] - reduced[i]));
    console.log([time, full[i], reduced[i], exact].map(x => x.toFixed(12)).join(","));
}
console.error(JSON.stringify({ frequenciesHz: model.modes.map(m => m.frequency), maxError, reductionError }));
if (!(maxError < 2e-6 && reductionError < 1e-9)) throw new Error("Cantilever motion exceeded tolerance");
