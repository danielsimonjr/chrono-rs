// Static node-to-face constraints use two area coordinates and a signed offset.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const zero = [0, 0, 0], dt = 1 / 16;
const vertices = [[1, -2, 3], [3, -2, 3], [1, 2, 6]];
const face = vertices.map(p => mesh.addNode(p, true));
const first = mesh.addNode([-2, 7, 1], false, 2);
const second = mesh.addNode([0, 0, -1], false, 3);
mesh.setVelocity(first, [1, -2, 3]);
mesh.setVelocity(second, [4, 5, 6]);
mesh.step(dt);
mesh.setLoad(first, [3, -4, 8]);
mesh.setLoad(second, [-5, 1, 2]);
const raised = { node: first, face, area: [0.25, 0.5], offset: 5 / 8 };
const outside = { node: second, face: new Uint32Array(face), area: new Float64Array([1.25, -0.25]) };
const attachments = [outside, raised];
const snapshot = () => [mesh.time, ...[...face, first, second].map(i =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(...args) {
    const before = snapshot();
    assert.throws(() => mesh.solveStaticFaces(...args), RangeError);
    assert.deepEqual(snapshot(), before);
}
function near(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-10,
        `component ${i}: ${actual[i]} vs ${x}`));
}
for (const bad of [null, raised, [outside, null], [outside, raised, raised]]) reject(bad);
for (const bad of [
    { node: -1 }, { node: 5 }, { node: 1.5 }, { node: 0 }, { node: 2 ** 32 },
    { face: null }, { face: [0, 1] }, { face: [0, 1, 2, 3] }, { face: [0, 1, 1] },
    { face: [0, 1, 5] }, { face: [0, 1, first] }, { face: [0, 1, 0.5] },
    { area: undefined }, { area: [0] }, { area: [0, 0, 1] }, { area: [NaN, 0] },
    { area: [0, Infinity] }, { area: ["1", 0] }, { offset: null }, { offset: NaN },
    { offset: Infinity }, { extra: 1 },
]) reject([outside, { ...raised, ...bad }]);
for (const n of [0, -1, 1.5, 2 ** 31, NaN, Infinity]) reject(attachments, n);
for (const tol of [0, -1, "1e-8", Infinity, NaN]) reject(attachments, 50, tol);

// A collinear target must fail atomically. Repair it and retry the same load.
mesh.setPosition(2, [5, -2, 3]);
reject(attachments);
mesh.setPosition(2, vertices[2]);
const result = mesh.solveStaticFaces(attachments, 1, 1e-11);
assert.equal(result.corrections, 1);
assert.equal(result.forces.length, 2);
near(result.forces[0], [5, -1, -2]);
near(result.forces[1], [-3, 4, -8]);
// The unit normal is (0,-3/5,4/5). A 5/8 offset adds (0,-3/8,1/2).
near(mesh.node(first).position, [1.5, -0.375, 5]);
near(mesh.node(second).position, [3.5, -3, 2.25]);
assert.equal(mesh.time, dt);
for (const i of face) assert.deepEqual(mesh.node(i).position, vertices[i]);
for (const i of [first, second]) assert.deepEqual(mesh.node(i).velocity, zero);

// Reverse winding, exchange the area coordinates and negate the offset.
// With no applied forces only the initial gap calls for a correction.
mesh.setLoad(first, zero);
mesh.setLoad(second, zero);
mesh.setPosition(first, zero);
const flipped = { node: first, face: [0, 2, 1], area: [0.5, 0.25], offset: -5 / 8 };
const unloaded = mesh.solveStaticFaces([flipped, outside]);
assert.equal(unloaded.corrections, 1);
near(mesh.node(first).position, [1.5, -0.375, 5]);
for (const f of unloaded.forces) near(f, zero);
assert.equal(mesh.solveStaticFaces([flipped, outside]).corrections, 0);
assert.deepEqual(mesh.solveStaticFaces([]), { corrections: 0, forces: [] });

// The moving face transfers half the attached load to its free X vertex.
// With axial stiffness E/6 = 64 N/m, the 8 N load stretches it by 1/8 m.
mesh.reset();
const tetra = [zero, [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ids = tetra.map((p, i) => mesh.addNode(p, i !== 1));
mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
const node = mesh.addNode([1, 1, 1], false, 1);
mesh.setLoad(node, [16, 0, 0]);
const moving = mesh.solveStaticFaces([{ node, face: ids.slice(0, 3), area: [0.5, 0.25] }]);
near(moving.forces[0], [-16, 0, 0]);
near(mesh.node(1).position, [1.125, 0, 0]);
near(mesh.node(node).position, [0.5625, 0.25, 0]);
near(mesh.tetraCorotated(0).forces[1], [-8, 0, 0]);
