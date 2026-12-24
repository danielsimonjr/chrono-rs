// WebAssembly memory of the largest field models: the factor limit of
// field::model (4 million stored LU entries, in the approximate minimum
// degree order) and the counts of the exports keep one call below 96 MiB.
// A block of 70 × 4 × 4 hexahedra (1,775 nodes, 1.1 million entries) and a
// cube of 11 × 11 × 11 (2.9 million entries) with the plastic material
// are accepted; the cube with 80 overlaid hexahedra of 2 to 9 cells
// exceeds the factor limit and is refused after the factorization stops;
// 2,001 nodes are refused before any allocation; the overlaid cube is also
// refused in the thermo-deformation model. A long block in the thermo-deformation model and 2,000
// hexahedra stacked on 8 nodes also stay below the limit, as do a thermal
// model of 2,000 nodes held by 2,000 links and 4,000 dependent links,
// which the factorization refuses.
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
const operations = [{ kind: "implicit", maxIterations: 1, tolerance: 1e-30, dt: 1e-3 }, { kind: "linear" }];
const report = [];
const newtonRun = async (mesh, ok) => {
    const { newton } = await createFieldStressMaterial(module);
    const run = () => newton(plastic, mesh.nodes, mesh.elements, { fixed: mesh.fixed, loads: [[mesh.nodes.length - 1, [0, -10, 0]]], operations });
    if (ok) assert.equal(run().length, operations.length + 1);
    else assert.throws(run, RangeError);
    assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
    report.push(memory.buffer.byteLength >> 20);
};
await newtonRun(block(70, 4, 4), true);
await newtonRun(block(11, 11, 11), true);
// Hexahedra of 2 to 9 cells over the cube couple distant nodes.
const overlaid = () => {
    const dense = block(11, 11, 11);
    const id = (i, j, k) => (i * 12 + j) * 12 + k;
    let seed = 1;
    const next = () => (seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648;
    for (let t = 0; t < 80; t++) {
        const s = 2 + Math.floor(next() * 8);
        const [i, j, k] = [next(), next(), next()].map(r => Math.floor(r * (12 - s)));
        dense.elements.push([id(i, j, k), id(i + s, j, k), id(i + s, j + s, k), id(i, j + s, k),
            id(i, j, k + s), id(i + s, j, k + s), id(i + s, j + s, k + s), id(i, j + s, k + s)]);
    }
    return dense;
};
await newtonRun(overlaid(), false);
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
{
    // The overlaid cube in the thermo-deformation model: its mechanical system passes the factor limit.
    const heat = await createFieldHeat(module);
    const dense = overlaid();
    assert.throws(() => heat.thermoModel({ conductivity: 1, capacity: 1, density: 1 }, plastic, dense.nodes, dense.elements,
        { temperatures: dense.nodes.map(() => 300), fixedPositions: dense.fixed, loads: [[dense.nodes.length - 1, [0, -10, 0]]],
            steps: 1, dt: 1e-3, maxIterations: 2, tolerance: 1e-30 }), RangeError);
    assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
    report.push(memory.buffer.byteLength >> 20);
}
// The thermal model with links, in a fresh instance: 2,000 nodes held by
// one ChLinkField and a chain of 1,999 ChLinkFieldField, as many links as
// chrono.mjs accepts and as many as can be independent; the saddle-point
// system has 4,000 rows.
const chain = block(124, 3, 3);
assert.equal(chain.nodes.length, 2000);
const links = [{ node: 0, offset: 320 }, ...chain.nodes.slice(1).map((_, i) => ({ a: i + 1, b: i, offset: 0.01 }))];
const linked = await createFieldHeat(module);
const held = linked.model({ conductivity: 45, specificHeat: 480, density: 7800 }, chain.nodes, chain.elements,
    { temperatures: chain.nodes.map(() => 300), links, steps: 1, dt: 10, maxIterations: 2, tolerance: 1e-6 });
assert.ok(Math.abs(held[1].temperatures[1999] - (320 + 1999 * 0.01)) < 1e-6);
assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
report.push(memory.buffer.byteLength >> 20);
// The raw export takes up to 4,000 links: the chain twice is dependent, so
// the factorization fails and the call is refused, still below the limit.
{
    const { instance: { exports: raw } } = await WebAssembly.instantiate(module).then(i => ({ instance: i }));
    const values = [chain.nodes.length, ...chain.nodes.flatMap(p => [...p, 300, 0, 0]), chain.elements.length,
        ...chain.elements.flatMap(e => [8, ...e, 0]), 0, 7800, 0, 45, 0, 480];
    const twice = [...links, ...links.slice(1)].slice(0, 4000);
    const all = [...values, twice.length, ...twice.flatMap(l => l.node !== undefined ? [1, l.node, 0, l.offset, 0] : [2, l.a, l.b, l.offset, 0])];
    const bytes = new Uint8Array(Float64Array.from(all).buffer);
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    assert.equal(raw.field_thermal_links(1, 10, 2, 1e-6, true), 0);
    assert.ok(raw.memory.buffer.byteLength < LIMIT, `${raw.memory.buffer.byteLength >> 20} MiB`);
    report.push(raw.memory.buffer.byteLength >> 20);
}
// Work: each Newton iteration factors the system of every unknown, so one
// call takes at most 6e8 iterations times the square of the unknowns. A
// block of 2,000 nodes (6,000 positions) is refused at 17 iterations
// before any solve, its thermal model (2,000 temperatures) at 151.
{
    const big = block(124, 3, 3);
    const { newton } = await createFieldStressMaterial(module);
    const run = n => newton(plastic, big.nodes, big.elements, { fixed: big.fixed,
        operations: [{ kind: "implicit", maxIterations: n, tolerance: 1e-30, dt: 1e-3 }] });
    assert.throws(() => run(17), RangeError);
    assert.equal(run(16).length, 2);
    const heat = await createFieldHeat(module);
    const warm = n => heat.model({ conductivity: 45, specificHeat: 480, density: 7800 }, big.nodes, big.elements,
        { temperatures: big.nodes.map(() => 300), steps: 1, dt: 10, maxIterations: n, tolerance: 1e-30 });
    assert.throws(() => warm(151), RangeError);
    assert.equal(warm(150).length, 2);
    assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
}
console.log(`field memory: ${report.join(", ")} MiB (accepted block, accepted cube, refused cube, refused count, stacked, thermo, refused thermo, linked, dependent links), limit 96 MiB`);
