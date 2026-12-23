// WebAssembly memory of the largest field models: the factor limit of
// field::model (1 million stored LU entries) and the counts of the exports
// keep one call below 96 MiB. A block of 70 × 4 × 4 hexahedra (1,775
// nodes) with the plastic material is the largest accepted block measured
// (55 MiB); 75 × 4 × 4 exceeds the factor limit and is refused after the
// factorization stops (40 MiB); 2,001 nodes are refused before any
// allocation. The same block in the thermo-deformation model and 2,000
// hexahedra stacked on 8 nodes also stay below the limit.
const LIMIT = 96 << 20;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat, createFieldStressMaterial } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const module = await WebAssembly.compile(await readFile(path));

// Hexahedra on a block, the long axis first so the bandwidth stays small;
// the x = 0 face fixed.
function block(a, b, c) {
    const id = (i, j, k) => (i * (b + 1) + j) * (c + 1) + k;
    const nodes = [], elements = [], fixed = [];
    for (let i = 0; i <= a; i++) for (let j = 0; j <= b; j++) for (let k = 0; k <= c; k++) nodes.push([0.1 * i, 0.1 * j, 0.1 * k]);
    for (let i = 0; i < a; i++) for (let j = 0; j < b; j++) for (let k = 0; k < c; k++)
        elements.push([id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k),
            id(i, j, k + 1), id(i + 1, j, k + 1), id(i + 1, j + 1, k + 1), id(i, j + 1, k + 1)]);
    for (let j = 0; j <= b; j++) for (let k = 0; k <= c; k++) fixed.push(id(0, j, k));
    return { nodes, elements, fixed };
}
const plastic = { kind: "plastic", young: 1e7, poisson: 0.3, density: 1000, yieldStrain: 1e-3 };
const operations = [{ kind: "implicit", maxIterations: 2, tolerance: 1e-30, dt: 1e-3 }, { kind: "static", maxIterations: 1 }, { kind: "linear" }];
const report = [];
const newtonRun = async (mesh, ok) => {
    const { newton } = await createFieldStressMaterial(module);
    const run = () => newton(plastic, mesh.nodes, mesh.elements, { fixed: mesh.fixed, loads: [[mesh.nodes.length - 1, [0, -10, 0]]], operations });
    if (ok) assert.equal(run().length, 4);
    else assert.throws(run, RangeError);
    assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
    report.push(memory.buffer.byteLength >> 20);
};
await newtonRun(block(70, 4, 4), true);
await newtonRun(block(75, 4, 4), false);
const tooMany = block(2000, 0, 0);
tooMany.elements = [];
tooMany.nodes.push([0, 0, 1]);
assert.equal(tooMany.nodes.length, 2002);
await newtonRun({ ...tooMany, fixed: [0] }, false);
assert.ok(memory.buffer.byteLength < 4 << 20, "the node count is refused before allocation");
const one = block(1, 1, 1);
await newtonRun({ nodes: one.nodes, elements: Array(2000).fill(one.elements[0]), fixed: one.fixed }, true);
const heat = await createFieldHeat(module);
const thermo = block(70, 4, 4);
const states = heat.thermoModel({ conductivity: 1, capacity: 1, density: 1 }, plastic, thermo.nodes, thermo.elements,
    { temperatures: thermo.nodes.map(() => 300), fixedPositions: thermo.fixed, loads: [[thermo.nodes.length - 1, [0, -10, 0]]],
        steps: 1, dt: 1e-3, maxIterations: 2, tolerance: 1e-30 });
assert.equal(states.length, 2);
assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
report.push(memory.buffer.byteLength >> 20);
console.log(`field memory: ${report.join(", ")} MiB (accepted block, refused block, refused count, stacked, thermo), limit 96 MiB`);
