// Solve the original Chrono TetGen beam and send a legacy VTK grid to stdout.
import { readFile } from "node:fs/promises";
import { parseMesh, createMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await WebAssembly.compile(await readFile(file("chrono_rs.wasm")));
const data = await parseMesh(source, "tetgen", await readFile(file("beam.node"), "utf8"),
    await readFile(file("beam.ele"), "utf8"));
const mesh = await createMesh(source);
const end = data.boundary().filter(face => face.every(i => data.points[i][1] === 1));
const loads = data.pressureLoad(end, 1000);
for (const [i, point] of data.points.entries()) {
    mesh.addNode(point, point[1] === 0);
    mesh.setLoad(i, loads[i]);
}
for (const ids of data.tetrahedra) mesh.addTetra(ids, { density: 1000, young: 1e6, poisson: 0 });
mesh.solveStatic();
const displacement = data.points.map((p, i) => mesh.node(i).position.map((x, j) => x - p[j]));
let maxError = 0;
for (const [i, [x, y, z]] of displacement.entries()) {
    const expected = -0.001 * data.points[i][1];
    maxError = Math.max(maxError, Math.hypot(x, y - expected, z));
}
console.error(JSON.stringify({ points: data.points.length, cells: data.tetrahedra.length,
    loadedFaces: end.length, maxError }));
if (!(maxError < 1e-10 && end.length === 6)) throw new Error("Unexpected compression");
process.stdout.write(data.vtk({ displacement, scalar: { name: "load_y_N", values: loads.map(v => v[1]) } }));
