// Replays field-nodes.csv (ChField and ChFieldData of
// src/chrono/fea/multiphysics) through WebAssembly with createNodeField,
// as field_nodes.rs does natively. Tolerance: exact (0), declared before the
// comparison; every value is a copy, a sum or one product. The class keeps
// its nodes in an unordered map, so the rows of one field are compared as
// sorted lists and the offsets as a set (free nodes at 0 and n, a fixed node
// within them).
const TOLERANCE = 0;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNodeField } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const fields = await createNodeField(await readFile(path));
const expected = (await readFile(new URL("field-nodes.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kinds = [null, "scalar", "vector", "temperature", "potential", "displacement", "generic"];
const out = [];
const values = (field, op, k, v) => out.push([2, field, op, k, ...v]);
const range = n => Array.from({ length: n }, (_, j) => j);

function run(field) {
    const f = fields.field(kinds[field], 2);
    for (let k = 0; k < 3; ++k) f.addNode(k, [3 * k + 1, 3 * k + 2, 3 * k + 3]);
    const n = f.numFieldCoordsPosLevel();
    for (let k = 0; k < 3; ++k) {
        if (kinds[field] === "displacement") values(field, 0, k, f.nodeData(k).state);
        f.setState(k, range(n).map(j => 10 * k + j + 0.5));
        f.setStateDt(k, range(n).map(j => -(10 * k + j) / 4));
        f.setLoad(k, range(n).map(j => k + j / 10));
        if (kinds[field] === "displacement") {
            f.setPosDt2(k, [3 * k, 3 * k - 1, 3 * k - 2]);
            f.setNodeMass(k, 1.5 + k);
        }
    }
    f.setFixed(1, true);
    f.setup(2, 1);
    out.push([0, field, f.numNodes(), f.numFieldCoordsPosLevel(), f.numFieldCoordsVelLevel(), Number(f.isFirstOrderField()),
        f.numCoordsPosLevel(), f.numCoordsVelLevel()]);
    const data = [0, 1, 2].map(k => f.nodeData(k));
    data.forEach((d, k) => out.push([1, field, k, Number(d.fixed), d.offsetPosLevel - 2, d.offsetVelLevel - 1]));
    const nx = 2 + f.numCoordsPosLevel() + 2, nv = 1 + f.numCoordsVelLevel() + 2;
    const ox = k => data[k].offsetPosLevel, ov = k => data[k].offsetVelLevel;
    const free = [0, 1, 2].filter(k => !data[k].fixed);
    const at = (vec, off) => vec.slice(off, off + n);
    const fill = (vec, offset, value) => { for (const k of free) for (const j of range(n)) vec[offset(k) + j] = value(k, j); };
    // Gather.
    const g = f.stateGather(2, new Array(nx).fill(-1), 1, new Array(nv).fill(-1));
    out.push([3, field, 0, g.time]);
    out.push([3, field, 2, [...g.x, ...g.v].filter(e => e === -1).length]);
    for (const k of free) { values(field, 1, k, at(g.x, ox(k))); values(field, 2, k, at(g.v, ov(k))); }
    // Scatter.
    const x = g.x.slice(), v = g.v.slice();
    fill(x, ox, (k, j) => 100 + 10 * k + j);
    fill(v, ov, (k, j) => 200 + 10 * k + j);
    f.stateScatter(2, x, 1, v, 1.25);
    out.push([3, field, 1, f.time()]);
    for (let k = 0; k < 3; ++k) { const d = f.nodeData(k); values(field, 3, k, d.state); values(field, 4, k, d.stateDt); }
    // Accelerations.
    let a = f.stateGatherAcceleration(1, new Array(nv).fill(-1));
    for (const k of free) values(field, 5, k, at(a, ov(k)));
    fill(a, ov, (k, j) => 300 + 10 * k + j);
    f.stateScatterAcceleration(1, a);
    a = f.stateGatherAcceleration(1, new Array(nv).fill(-1));
    for (const k of free) values(field, 6, k, at(a, ov(k)));
    // Increments.
    const xa = new Array(nx).fill(0), dv = new Array(nv).fill(0);
    fill(xa, ox, (k, j) => 10 * k + j);
    fill(dv, ov, (k, j) => 0.5 - j);
    const xn = f.stateIncrement(2, new Array(nx).fill(0), xa, 1, dv);
    for (const k of free) values(field, 7, k, at(xn, ox(k)));
    fill(xn, ox, (k, j) => 3 * k * j);
    fill(xa, ox, (k, j) => k - j);
    const d2 = f.stateGetIncrement(2, xn, xa, 1, new Array(nv).fill(0));
    for (const k of free) values(field, 8, k, at(d2, ov(k)));
    // Residuals and masses.
    const r = f.loadResidualF(1, new Array(nv).fill(0), 2.5);
    for (const k of free) values(field, 9, k, at(r, ov(k)));
    const w = new Array(nv).fill(0);
    fill(w, ov, (k, j) => 1 + k + j);
    const rm = f.loadResidualMv(1, new Array(nv).fill(0), w, -1.5);
    for (const k of free) values(field, 10, k, at(rm, ov(k)));
    const lumped = f.loadLumpedMassMd(1, new Array(nv).fill(0), 3);
    for (const k of free) values(field, 11, k, at(lumped.md, ov(k)));
    out.push([3, field, 3, lumped.error]);
    // Descriptor.
    const vd = new Array(nv).fill(0), rd = new Array(nv).fill(0);
    fill(vd, ov, (k, j) => 7 * k + j);
    fill(rd, ov, (k, j) => -k - j);
    f.toDescriptor(1, vd, rd);
    for (const k of free) { const d = f.nodeData(k); values(field, 12, k, d.variables.state); values(field, 13, k, d.variables.force); }
    const back = f.fromDescriptor(1, new Array(nv).fill(0));
    for (const k of free) values(field, 14, k, at(back, ov(k)));
    for (let k = 0; k < 3; ++k) {
        const d = f.nodeData(k);
        if (d.vpos) values(field, 15, k, d.vpos);
        if (d.dummy !== null) values(field, 16, k, [d.dummy, d.value]);
    }
    // Removal and iteration.
    assert.equal(f.removeNode(1), true);
    out.push([3, field, 4, f.numNodes()]);
    out.push([3, field, 5, Number(f.isNodeAdded(1))]);
    const nodes = f.nodes();
    out.push([3, field, 6, nodes.length]);
    out.push([3, field, 7, nodes.reduce((s, k) => s + f.nodeData(k).state.reduce((a, b) => a + b, 0), 0)]);
}

for (let field = 1; field <= 6; ++field) run(field);
const node = fields.fieldNode([1, 2, 3], [-4, 5.5, 6], { compiledQuirks: true });
out.push([4, ...node.referencePos, Number(node.isFixed), node.numCoordsPosLevel, Number(node.supportsCheckpoint), ...node.copyReferencePos]);
assert.deepEqual(fields.fieldNode([1, 2, 3], [-4, 5.5, 6]).copyReferencePos, [-4, 5.5, 6], "a copy keeps the position");

const orderFree = row => row[0] === 1 ? row.slice(0, 4) : row;
const sorted = rows => rows.map(orderFree).sort((a, b) => {
    for (let i = 0; i < Math.min(a.length, b.length); ++i) if (a[i] !== b[i]) return a[i] - b[i];
    return a.length - b.length;
});
assert.equal(out.length, expected.length, "row count");
const [a, b] = [sorted(out), sorted(expected)];
let compared = 0;
a.forEach((row, i) => {
    assert.equal(row.length, b[i].length, `row ${b[i]}`);
    row.forEach((value, j) => { assert.ok(Math.abs(value - b[i][j]) <= TOLERANCE, `${row} vs ${b[i]}`); compared += 1; });
});
for (let field = 1; field <= 6; ++field) {
    const n = [0, 1, 3, 1, 1, 3, 2][field];
    for (const rows of [out, expected]) {
        const offsets = rows.filter(r => r[0] === 1 && r[1] === field && r[3] === 0).flatMap(r => [r[4], r[5]]).sort((p, q) => p - q);
        assert.deepEqual(offsets, [0, 0, n, n], `field ${field}`);
        const fixed = rows.find(r => r[0] === 1 && r[1] === field && r[3] === 1);
        assert.ok(fixed[4] >= 0 && fixed[4] <= n && fixed[4] === fixed[5]);
    }
}

// SetPos, SetPosDt and SetLoad of ChFieldDataPos3D: SetPos also sets Vpos.
const disp = fields.field("displacement");
disp.addNode(3, [1, 1, 1]);
disp.setPos(3, [2, 3, 4]);
disp.setPosDt(3, [0.5, 0, -0.5]);
disp.setLoad(3, [0, 0, -9.81]);
disp.setVariablesState(3, [1, 2, 3]);
const pd = disp.nodeData(3);
assert.deepEqual([pd.state, pd.vpos, pd.stateDt, pd.load, pd.variables.state, pd.offsetPosLevel],
    [[2, 3, 4], [2, 3, 4], [0.5, 0, -0.5], [0, 0, -9.81], [1, 2, 3], null]);
disp.setState(3, [7, 7, 7]);
assert.deepEqual(disp.nodeData(3).vpos, [2, 3, 4], "a write of State() leaves Vpos");
disp.addNode(3, [9, 9, 9]);
assert.deepEqual(disp.nodeData(3).state, [7, 7, 7], "a node already held keeps its data");

// Rejections leave the field unchanged.
const t = fields.field("temperature");
[0, 1, 2].forEach(k => t.addNode(k));
t.setup(2, 1);
const before = [0, 1, 2].map(k => t.nodeData(k));
assert.throws(() => t.stateGather(2, new Array(10).fill(-1), 1, new Array(3).fill(-1)));
assert.throws(() => t.stateScatter(2, new Array(10).fill(7), 1, new Array(3).fill(7), 3));
assert.throws(() => t.setPos(0, [1, 2, 3]), "a temperature has no position");
assert.throws(() => t.setState(0, [1, 2]));
assert.throws(() => t.setState(0, [NaN]));
assert.throws(() => t.setState(5, [1]), "unknown node");
assert.throws(() => t.update(NaN));
assert.throws(() => fields.field("generic", 0));
assert.throws(() => fields.field("generic", 17));
assert.deepEqual([0, 1, 2].map(k => t.nodeData(k)), before);
assert.equal(t.time(), 0);
assert.equal(t.removeNode(9), false);

// Limits: the largest accepted vector and one above it, and the node limit of
// the registry, with the memory below 96 MiB.
const big = 1 << 19;
const s = fields.field("scalar");
s.addNode(0);
s.setup(0, 0);
assert.equal(s.loadResidualF(big - 1, new Array(big).fill(0), 1).length, big);
assert.throws(() => s.loadResidualF(0, new Array(big + 1).fill(0), 1));
fields.clear();
const many = fields.field("generic", 16);
for (let k = 0; k < fields.maxNodes; ++k) many.addNode(k);
assert.throws(() => many.addNode(fields.maxNodes), "registry node limit");
many.addNode(0);
assert.equal(many.numNodes(), fields.maxNodes);
many.setup(0, 0);
const md = many.loadLumpedMassMd(0, new Array(16 * fields.maxNodes).fill(0), 1);
assert.equal(md.md.length, 16 * fields.maxNodes);
fields.clear();
for (let i = 0; i < 64; ++i) fields.field("scalar");
assert.throws(() => fields.field("scalar"), "registry field limit");
fields.clear();
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_nodes: ${out.length} rows, ${compared} values, exact`);
