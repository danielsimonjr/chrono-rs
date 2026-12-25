// Replays field-generic-model.csv, the calls of ChFEModelImpl on models derived from ChFEModelGeneric and
// ChFEModelIntegrating, through WebAssembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNodeField } from "../web/chrono.mjs";

const path = process.argv[2];
if (!path) throw new Error("Usage: node rust/tests/field_generic_model.mjs WASM");
const instantiate = WebAssembly.instantiate;
let memory;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { genericModel } = await createNodeField(await readFile(path));
WebAssembly.instantiate = instantiate;
const all = (await readFile(new URL("field-generic-model.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const names = { 1: "scalar", 2: "vector", 3: "temperature", 5: "displacement", 6: "generic" };
const TOLERANCE = 1e-14;
let compared = 0, worst = 0;
const near = (got, want, name) => {
    assert.equal(got.length, want.length, name);
    want.forEach((v, i) => {
        const e = Math.abs(got[i] - v) / Math.max(1, Math.abs(v));
        assert.ok(e <= TOLERANCE, `${name}[${i}]: ${got[i]} instead of ${v}`);
        worst = Math.max(worst, e);
        compared += 1;
    });
};

function read(row) {
    let at = 2;
    const one = () => row[at++], take = n => row.slice(at, (at += n));
    const list = f => Array.from({ length: one() }, f);
    const kinds = () => list(() => { const [k, n] = take(2); return { kind: names[k], n }; });
    const spec = k => k.kind === "generic" ? [k.kind, k.n] : k.kind;
    const fields = kinds(), points = kinds(), krm = one() === 1, law = one();
    const width = fields.reduce((sum, k) => sum + k.n, 0);
    const nodes = list(() => ({ position: take(3),
        data: fields.map(k => ({ fixed: one() === 1, state: take(k.n), stateDt: take(k.n) })) }));
    const matrices = [], orders = [];
    const elements = list(() => {
        const ids = take(one()), size = (ids.length * width) ** 2;
        orders.push(one());
        if (law === 1) matrices.push({ K: take(size), R: take(size), M: take(size) });
        return ids;
    });
    const coefficients = law === 2 ? fields.map(() => take(3)) : null;
    const states = elements.flatMap((e, i) => Array.from({ length: e.length === 8 ? orders[i] ** 3 : 1 }, () => points.map(k => ({
        fixed: one() === 1, mass: one(), state: take(k.n), stateDt: take(k.n), load: take(k.n), acceleration: take(k.n) }))).flat());
    const fieldOffsets = fields.map(() => take(2)), offsets = take(2);
    const [time, c] = take(2), factors = take(3), [nx, nv] = take(2);
    const vectors = { x: take(nx), x2: take(nx), v: take(nv), w: take(nv), a: take(nv), dv: take(nv) };
    assert.equal(at, row.length);
    return { model: { fields: fields.map(spec), pointStates: points.map(spec), krm, nodes, elements, orders, states, offsets, fieldOffsets,
        law: law === 1 ? { matrices } : { coefficients } }, call: { time, c, factors, scatterTime: time + 1, ...vectors } };
}

const cases = all.filter(r => r[0] === 1);
assert.equal(cases.length, 5);
for (const row of cases) {
    const id = row[1], { model, call } = read(row);
    const rows = kind => all.filter(r => r[0] === kind && r[1] === id).map(r => r.slice(2));
    const d = genericModel(model).evaluate(call);
    near([d.numCoordsPosLevel, d.numCoordsVelLevel, ...d.stateOffsets.flat()], rows(2)[0], "GetNumCoords and offsets");
    near([...d.stateGather.x, ...d.stateGather.v, d.stateGather.time], rows(3)[0], "IntStateGather");
    near(d.stateGatherAcceleration, rows(4)[0], "IntStateGatherAcceleration");
    near(d.stateIncrement, rows(5)[0], "IntStateIncrement");
    near(d.stateGetIncrement, rows(6)[0], "IntStateGetIncrement");
    near(d.residualF, rows(7)[0], "IntLoadResidual_F");
    near(d.residualMv, rows(8)[0], "IntLoadResidual_Mv");
    near([...d.lumpedMass.md, d.lumpedMass.error], rows(9)[0], "IntLoadLumpedMass_Md");
    const lumped = rows(10), blocks = rows(11);
    assert.equal(d.elements.length, lumped.length);
    d.elements.forEach((e, i) => {
        near([i, ...e.lumpedMass.md, e.lumpedMass.error], lumped[i], "ElementIntLoadLumpedMass_Md");
        near([i, ...(e.krm ? [1, ...e.krm.variables, ...e.krm.matrix] : [0])], blocks[i], "GetKRM");
    });
    near(d.elements.flatMap(e => [e.points, e.nodes]), rows(14)[0].slice(6), "DataPerElement");
    near([...d.toDescriptor.flatMap(s => [...s.q, ...s.f]), ...d.fromDescriptor], rows(12)[0], "descriptor");
    near([d.scattered.time, ...d.scattered.states.flatMap(s => [...s.state, ...s.stateDt, ...(s.acceleration ?? [])])],
        rows(13)[0], "IntStateScatter");
}

// Rejections: the same model with one bad entry.
const { model, call } = read(cases[0]), good = genericModel(model);
const bad = change => assert.throws(() => genericModel({ ...model, ...change }).evaluate(call), JSON.stringify(Object.keys(change)));
bad({ fields: ["temperature"] });
bad({ fields: ["temperature", "speed"] });
bad({ pointStates: [["generic", 17], "displacement"] });
bad({ elements: [[0, 1, 2, 3, 4, 5, 6, 8]] });
bad({ elements: [[0, 1, 2, 3, 4]] });
bad({ states: model.states.slice(1) });
bad({ law: { coefficients: [[1, 1, 1]] } });
bad({ law: { coefficients: [[1, 1, 1], [1, NaN, 1]] } });
bad({ offsets: [3, 1e9] });
for (const orders of [[3], [11], [-1], [1.5], [2, 2]]) bad({ orders });
for (const change of [{ x: call.x.slice(1) }, { v: call.v.slice(1) }, { time: NaN }, { factors: [1, 0] }, { x: call.x.slice(-3), x2: call.x.slice(-3) }])
    assert.throws(() => good.evaluate({ ...call, ...change }));
// A law without mass gives no lumped mass and no error.
assert.equal(genericModel({ ...model, law: { coefficients: [[1, 0, 0], [1, 0, 0]] } }).evaluate(call).lumpedMass, null);
assert.deepEqual(good.evaluate(call), genericModel(model).evaluate(call));

// The largest tangent blocks: 113 hexahedra of 12 coordinates per node hold 1,041,408 of 1,048,576 values.
const cube = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]];
const blocks = n => genericModel({ fields: [["generic", 12]], krm: true, law: { coefficients: [[1, 1, 1]] },
    nodes: cube.map(position => ({ position })), elements: Array(n).fill([0, 1, 2, 3, 4, 5, 6, 7]), fieldOffsets: [[0, 0]] });
const ones = { x: Array(96).fill(1), v: Array(96).fill(1) };
assert.equal(blocks(113).evaluate(ones).elements.length, 113);
assert.throws(() => blocks(114).evaluate(ones));
// The most point states: 1,365 hexahedra with three states per point hold 32,760 of 32,768.
const filled = n => genericModel({ fields: ["scalar"], pointStates: ["displacement", "scalar", "scalar"], law: { coefficients: [[1, 1, 1]] },
    nodes: cube.map(position => ({ position })), elements: Array(n).fill([0, 1, 2, 3, 4, 5, 6, 7]), fieldOffsets: [[0, 0]], offsets: [8, 8] });
const long = n => ({ x: Array(8 + 40 * n).fill(1), v: Array(8 + 40 * n).fill(1) });
assert.equal(filled(1365).evaluate(long(1365)).numCoordsPosLevel, 54600);
assert.throws(() => filled(1366).evaluate(long(1366)));
// The most fields, point states and coordinates per node, and one above.
const sized = (fields, pointStates, coordinates) => genericModel({ fields, pointStates, nodes: cube.map(position => ({ position })),
    law: { coefficients: fields.map(() => [1, 1, 1]) }, elements: [[0, 1, 2, 3, 4, 5, 6, 7]], fieldOffsets: fields.map(() => [0, 0]),
    offsets: [8, 8] }).evaluate({ x: Array(8 + coordinates).fill(1), v: Array(8 + coordinates).fill(1) });
const scalars = n => Array(n).fill("scalar");
assert.equal(sized(scalars(8), scalars(8), 64).elements.length, 1);
for (const [f, p] of [[9, 1], [1, 9]]) assert.throws(() => sized(scalars(f), scalars(p), 8 * p));
assert.equal(sized([["generic", 16], ["generic", 16]], [], 248).elements.length, 1);
assert.throws(() => sized([["generic", 16], ["generic", 16], "scalar"], [], 248));
// The most quadrature points: 32 hexahedra of order 10 hold 32,000 of 32,768.
const fine = n => genericModel({ fields: ["scalar"], law: { coefficients: [[1, 1, 1]] }, nodes: cube.map(position => ({ position })),
    elements: Array(n).fill([0, 1, 2, 3, 4, 5, 6, 7]), orders: Array(n).fill(10), fieldOffsets: [[0, 0]] });
const eight = { x: Array(8).fill(1), v: Array(8).fill(1) };
assert.equal(fine(32).evaluate(eight).elements.length, 32);
assert.throws(() => fine(33).evaluate(eight));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field-generic-model: ${compared} values compared through WebAssembly, largest relative error ${worst}, `
    + `${memory.buffer.byteLength >> 20} MiB after the largest models`);
