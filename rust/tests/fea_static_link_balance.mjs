// Static XYZ link reactions are forces on the first node of each pair.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module, [0, 0, -2]);
const dt = 1 / 16, zero = [0, 0, 0], anchor = [1, -2, 3];
const support = mesh.addNode(anchor, false, 1);
const middle = mesh.addNode([4, 5, 6], false, 2);
const end = mesh.addNode([-1, -3, -5], false, 4);
const other = mesh.addNode(anchor, true);
mesh.step(dt);
mesh.setPosition(support, anchor);
mesh.setFixedPreservingVelocity(support, true);
const held = mesh.node(support);
mesh.setLoad(middle, [1, -3, 9]);
mesh.setLoad(end, [-4, 1, 6]);
const links = [[support, middle], new Uint32Array([end, middle])];
const snapshot = () => [mesh.time, ...[support, middle, end, other].map(i =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(...args) {
    const before = snapshot();
    assert.throws(() => mesh.solveStaticLinks(...args), RangeError);
    assert.deepEqual(snapshot(), before);
}
for (const bad of [null, [0, 1], [[0]], [[0, 1, 2]], [[1, 1]], [[0, -1]],
    [[0, 0.5]], [[0, NaN]], [[1, 4]], [[1, 2 ** 32]], [[support, other]]]) {
    reject(bad);
}
for (const n of [0, -1, 0.25, 2 ** 31, NaN, Infinity, "50"]) reject(links, n);
for (const tol of [0, -1, Infinity, NaN, "1e-10", null]) reject(links, 50, tol);

// The two net external loads including gravity are [1,-3,5] and [-4,1,-2].
// The anchor carries their sum. The terminal node receives its opposing load.
const result = mesh.solveStaticLinks(links, 1, 1e-12);
assert.equal(result.corrections, 1);
assert.deepEqual(result.forces, [[-3, -2, 3], [4, -1, 2]]);
assert.equal(mesh.time, dt);
assert.deepEqual(mesh.node(support), held);
assert.deepEqual(mesh.node(middle), { position: anchor, velocity: zero, mass: 2 });
assert.deepEqual(mesh.node(end), { position: anchor, velocity: zero, mass: 4 });

// Even with every gap closed, duplicate links, a cycle and a second fixed
// endpoint each make the reaction distribution indeterminate.
for (const extra of [[0, 1], [1, 0], [2, 0], [2, 3]]) reject([...links, extra]);
const reverse = mesh.solveStaticLinks([[middle, end], [middle, support]]);
assert.deepEqual(reverse.forces, [[-4, 1, -2], [3, 2, -3]]);
assert.deepEqual(result.forces, [[-3, -2, 3], [4, -1, 2]]);

// An open gap requires a correction even when every free force is zero.
mesh.setLoad(middle, [0, 0, 4]);
mesh.setLoad(end, [0, 0, 8]);
mesh.setPosition(end, zero);
const unloaded = mesh.solveStaticLinks(links);
assert.equal(unloaded.corrections, 1);
assert.deepEqual(mesh.node(end).position, anchor);
assert.equal(unloaded.forces.length, links.length);
for (const f of unloaded.forces) assert.equal(Math.hypot(...f), 0);
assert.equal(mesh.solveStaticLinks(links).corrections, 0);

// Empty links give the ordinary corotated static solution. Then transfer
// a transverse load through a fifth node, forcing more than one correction.
mesh.reset();
const points = [zero, [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ids = points.map((p, i) => mesh.addNode(p, i !== 1));
mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
mesh.setLoad(1, [8, 0, 0]);
assert.deepEqual(mesh.solveStaticLinks([]), { corrections: 1, forces: [] });
assert.deepEqual(mesh.node(1).position, [1.125, 0, 0]);
const tip = mesh.addNode([2, 2, 2], false, 1);
mesh.setVelocity(tip, [1, 2, 3]);
mesh.setLoad(tip, [0, 2, 0]);
const saved = [mesh.time, mesh.node(1), mesh.node(tip)];
assert.throws(() => mesh.solveStaticLinks([[1, tip]], 1), RangeError);
assert.deepEqual([mesh.time, mesh.node(1), mesh.node(tip)], saved);
const { corrections, forces } = mesh.solveStaticLinks([[1, tip]]);
assert.ok(corrections > 1 && corrections <= 50);
assert.equal(forces.length, 1);
const elastic = mesh.tetraCorotated(0).forces[1];
for (let i = 0; i < 3; i++) {
    assert.ok(Math.abs(mesh.node(1).position[i] - mesh.node(tip).position[i]) < 1e-10);
    assert.ok(Math.abs(forces[0][i] - [0, 2, 0][i]) < 1e-10);
    assert.ok(Math.abs(elastic[i] + [8, 2, 0][i]) < 1e-10);
}
