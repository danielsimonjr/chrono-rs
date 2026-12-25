// Replays field-models.csv (the bookkeeping of ChFEModel on ChFEModelThermal,
// ChFEModelDeformation and ChFEModelThermoDeformation of
// src/chrono/fea/multiphysics) through WebAssembly with createFieldModel, as
// field_models.rs does natively. Tolerance, declared before the comparison:
// exact (0); every value is a copy or a count. The class keeps its elements
// and nodes in unordered maps: the iterator rows are compared by element id
// and the field nodes by node index. The class reads 0 for the per-node
// coordinates and GetNumNodes before InitialDataSetup, so those columns are
// compared from stage 2 on.
const TOLERANCE = 0;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldModel } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const models = await createFieldModel(await readFile(path));
const rows = (await readFile(new URL("field-models.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const at = [[0, 0, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], [1, 1, 1], [2, 1, 1],
    [2, 2, 1], [1, 2, 1], [1, 1, 2], [2, 1, 2], [2, 2, 2], [1, 2, 2]];
const nodes = at.map((reference, k) => ({ reference, temperature: 20 + k, heat: k / 10,
    position: [reference[0] + k / 100, reference[1], reference[2] - k / 100], speed: [k, 0 - k, k / 2],
    force: [k, 0, 0 - k], fixed: k === 2 }));
const A = [0, 1, 2, 3], B = [1, 2, 3, 4], C = [4, 5, 6, 7, 8, 9, 10, 11];
const kinds = [null, "thermal", "deformation", "thermoDeformation"];
let compared = 0;
const same = (got, want, what) => {
    assert.deepEqual(got, want, what);
    compared += want.length;
};

for (const model of [1, 2, 3]) {
    const kind = kinds[model];
    const stage = s => rows.find(r => r[0] === 0 && r[1] === model && r[2] === s);
    const gravity = model === 1 ? null : { acceleration: [0, 0, -9.81], points: 2 };
    const empty = models.query(kind, { nodes });
    same([empty.numFields], [stage(0)[6]], `${kind} stage 0`);
    const all = models.query(kind, { nodes, elements: [A, B, C] });
    for (const s of [1, 2]) same([...all.isElementAdded.map(Number), all.numFields], stage(s).slice(3, 7), `${kind} stage ${s}`);
    same([all.numPerNodeCoordsPosLevel, all.numPerNodeCoordsVelLevel, all.numNodesCompiled], stage(2).slice(7), `${kind} counts`);
    assert.equal(all.numNodes, 12);
    const m = models.query(kind, { nodes, elements: [A, B, C], removed: [1] });
    same([...m.isElementAdded.map(Number), m.numFields, m.numPerNodeCoordsPosLevel, m.numPerNodeCoordsVelLevel,
        m.numNodesCompiled], stage(3).slice(3), `${kind} stage 3`);
    const iterated = rows.filter(r => r[0] === 1 && r[1] === model).sort((a, b) => a[2] - b[2]);
    assert.equal(m.elements.length, iterated.length);
    m.elements.forEach((e, i) => same([e.id, e.nodeData.length / (model === 3 ? 4 : model === 1 ? 1 : 3), ...e.nodeData],
        iterated[i].slice(2), `${kind} iterator`));
    for (const r of rows.filter(r => r[0] === 2 && r[1] === model)) {
        const f = m.fields[r[2]];
        same([f.numNodes, f.numFieldCoordsPosLevel], r.slice(3, 5), `${kind} field`);
        const width = 2 + 3 * f.numFieldCoordsPosLevel;
        const want = [];
        for (let i = 5; i < r.length; i += width) want.push(r.slice(i, i + width));
        want.sort((a, b) => a[0] - b[0]);
        f.nodes.forEach((n, k) => same([k, Number(n.fixed), ...n.state, ...n.stateDt, ...n.load], want[k], `${kind} node ${k}`));
    }
    const material = rows.find(r => r[0] === 3 && r[1] === model);
    const off = models.query(kind, { nodes, elements: [A] }).automaticGravity;
    const on = models.query(kind, { nodes, elements: [A], gravity }).automaticGravity;
    same([...m.material, Number(off), Number(on)], material.slice(2), `${kind} material`);
}

// Rejections: a degenerate element, a node or element id out of range, a
// removal twice, gravity on the thermal model and nonfinite values.
const flat = [[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]].map(reference => ({ reference }));
assert.throws(() => models.query("thermal", { nodes: flat, elements: [[0, 1, 2, 3]] }));
assert.throws(() => models.query("thermal", { nodes, elements: [[0, 1, 2, 12]] }));
assert.throws(() => models.query("thermal", { nodes, elements: [A], removed: [1] }));
assert.throws(() => models.query("thermal", { nodes, elements: [A, B], removed: [1, 1] }));
assert.throws(() => models.query("thermal", { nodes, elements: [A], gravity: { acceleration: [0, 0, -1], points: 1 } }));
assert.throws(() => models.query("deformation", { nodes: [{ reference: [NaN, 0, 0] }] }));
assert.throws(() => models.query("prism", { nodes }));

// Limits: the largest accepted node count and one above it, with the memory
// below 96 MiB.
const many = Array.from({ length: 4000 }, (_, k) => ({ reference: [k, 0, 0] }));
assert.equal(models.query("thermal", { nodes: many }).fields[0].numNodes, 4000);
assert.throws(() => models.query("thermal", { nodes: [...many, { reference: [0, 0, 0] }] }));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_models: ${rows.length} rows, ${compared} values, exact`);
