// Heat the top of a unit cube with an isothermal base and insulated sides.
import { readFile } from "node:fs/promises";
import { parseMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const grid = await parseMesh(await readFile(file("chrono_rs.wasm")), "abaqus10",
    await readFile(file("quadratic.inp"), "utf8"));
const top = new Set(grid.sets.get("TOP"));
const faces = grid.boundary().filter(face => face.every(i => top.has(i)));
const sources = grid.surfaceFlux(faces, 4);
const prescribed = new Map(grid.sets.get("BASE").map(i => [i, 300]));
const material = { coefficient: 2, capacity: 4, prescribed, sources, tolerance: 1e-13 };
let previous = new Float64Array(grid.points.length).fill(300);
for (let i = 0; i < 150; ++i) {
    previous = grid.solveField({ ...material, previous, dt: 0.1 }).values;
}
const error = Math.max(...grid.points.map(([, , z], i) => Math.abs(previous[i] - (300 + 2 * z))));
console.error(JSON.stringify({ time_s: 15, maxSteadyStateError_K: error }));
if (!(error < 1e-6)) throw new Error("Heating failed to approach the steady temperature profile");
process.stdout.write(grid.fieldVtk(previous, "temperature_K", "heat_flux_W_m2", -2));
