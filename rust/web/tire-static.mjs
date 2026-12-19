// Illustrative linear elasticity check on the original Chrono tire geometry.
// Some curved cells in this file fold at a corner. Explicitly use straight
// edges while retaining the quadratic displacement degrees of freedom.
// Run with the repository's HMMWV_lugged_coarse.inp as the first argument.
import { readFile } from "node:fs/promises";
import { parseMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await readFile(file("chrono_rs.wasm"));
const path = process.argv[2] ?? file("HMMWV_lugged_coarse.inp");
const mesh = await parseMesh(source, "abaqus10-straight", await readFile(path, "utf8"));
const fixed = mesh.sets.get("BC_CONN");
const wall = new Set(mesh.sets.get("BC_INT"));
const faces = mesh.boundary().filter(face => face.every(i => wall.has(i)));
const loads = mesh.pressureLoad(faces, 1000);
const displacement = mesh.solveStatic({
    young: 1e8, poisson: 0.3, fixed, loads, tolerance: 1e-7, maxIterations: 5000,
});
const magnitude = displacement.map(v => Math.hypot(...v));
const peak = magnitude.reduce((a, b) => Math.max(a, b), 0);
if (!(peak > 0 && Number.isFinite(peak)) || fixed.some(i => magnitude[i] !== 0)) {
    throw new Error("Invalid tire displacement");
}
console.error(JSON.stringify({ nodes: mesh.points.length, elements: mesh.tetrahedra.length,
    pressureFaces: faces.length, clamped: fixed.length, peakDisplacement: peak }));
process.stdout.write(mesh.vtk({ displacement, scalar: { name: "magnitude_m", values: magnitude } }));
