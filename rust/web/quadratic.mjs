// Uniform pressure on the upper face of the quadratic cube. Write the
// undeformed mesh and its computed displacement field as VTK type 24.
import { readFile } from "node:fs/promises";
import { createDynamics, parseMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await WebAssembly.compile(await readFile(file("chrono_rs.wasm")));
const grid = await parseMesh(source, "abaqus10", await readFile(file("quadratic.inp"), "utf8"));
const base = new Set(grid.sets.get("BASE"));
const top = new Set(grid.sets.get("TOP"));
const faces = grid.boundary().filter(face => face.every(id => top.has(id)));
const forces = grid.pressureLoad(faces, 1000);
const model = await createDynamics(source, {
    nodes: grid.points.map((position, i) => ({ position, fixed: base.has(i), force: forces[i] })),
    tetrahedra: grid.tetrahedra.map(ids => ({ ids, young: 1e6, poisson: 0, density: 1000 })),
});
const { real } = model.harmonic(0);
const sparse = grid.solveStatic({ young: 1e6, poisson: 0, fixed: grid.sets.get("BASE"), loads: forces });
let offset = 0, maxError = 0, maxStressError = 0;
const displacement = grid.points.map((point, i) => {
    if (base.has(i)) return [0, 0, 0];
    const vector = real.slice(offset, offset + 3);
    offset += 3;
    maxError = Math.max(maxError, Math.hypot(...vector.map((x, j) => x - sparse[i][j])));
    maxError = Math.max(maxError, Math.hypot(vector[0], vector[1], vector[2] + 0.001 * point[2]));
    return vector;
});
for (const id of grid.tetrahedra.keys()) {
    const stress = model.stress(id, real);
    stress[2] += 1000;
    maxStressError = Math.max(maxStressError, Math.hypot(...stress));
}
console.error(JSON.stringify({ dofs: model.dofs, loadedFaces: faces.length, maxError, maxStressError }));
if (!(faces.length === 2 && maxError < 1e-10 && maxStressError < 1e-6)) {
    throw new Error("Quadratic compression check failed");
}
process.stdout.write(grid.vtk({ displacement, scalar: { name: "load_z_N", values: forces.map(f => f[2]) } }));
