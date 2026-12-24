// Verify reactions in world coordinates for full and partial frame constraints.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0];
const origin = [1.8, -2.6, 3];
const anchor = mesh.addNode(origin, true);
const tip = mesh.addNode([1, -2, 3]);
const free = mesh.addNode([-2, 4, 5], false, 2);
mesh.addBar(anchor, tip, { area: 0.25, density: 16, young: 256 });
mesh.step(dt);
mesh.setVelocity(tip, [1, -1, 0]);
mesh.setVelocity(free, [2, 3, 4]);
mesh.setLoad(free, [3, -4, 5]);

// Rotate the frame about Z so X=(.6,.8,0) and Y=(-.8,.6,0). The bar is
// aligned with Y. Only the 8 N axial component of the load stretches it.
const rotation = new Float64Array([2 / Math.sqrt(5), 0, 0, 1 / Math.sqrt(5)]);
const guide = { node: tip, position: origin, rotation, axes: [true, false, true] };
const pin = { node: free, position: new Float64Array([4, -3, 2]) };
const frames = [pin, guide];
mesh.setLoad(tip, [-3.4, 8.8, 7]); // 5 X + 8 Y + 7 Z
const snapshot = () => [mesh.time, mesh.bar(0), ...[anchor, tip, free].map(i =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(...args) {
    const before = snapshot();
    assert.throws(() => mesh.solveStaticFrames(...args), RangeError);
    assert.deepEqual(snapshot(), before);
}
function near(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-10,
        `component ${i}: ${actual[i]} vs ${x}`));
}
for (const bad of [null, guide, [pin, null], [pin, { node: tip }]]) reject(bad);
for (const bad of [
    { node: -1 }, { node: anchor }, { node: 3 }, { node: 1.5 }, { node: 2 ** 32 },
    { position: [0, 0] }, { position: [0, 0, Infinity] }, { position: null },
    { rotation: zero }, { rotation: [0, 0, 0, 0] }, { rotation: [1, NaN, 0, 0] },
    { axes: [false, false, false] }, { axes: [true, false] }, { axes: [1, 0, 1] },
    { axes: [true, true, true, false] }, { axes: null }, { extra: true },
]) reject([pin, { ...guide, ...bad }]);
// Complementary masks still repeat a node, even though their rows are independent.
reject([pin, guide, { ...guide, axes: [false, true, false] }]);
for (const n of [0, -1, 0.5, NaN, Infinity, 2 ** 31]) reject(frames, n);
for (const tol of [0, -1, "1e-8", NaN, Infinity]) reject(frames, 50, tol);

const result = mesh.solveStaticFrames(frames);
assert.equal(result.corrections, 1);
assert.equal(result.forces.length, 2);
near(result.forces[0], [-3, 4, -5]);
near(result.forces[1], [-3, -4, -7]);
near(mesh.node(free).position, pin.position);
// K = 64 N/m. Axial extension is 1/8 m, with no motion along X or Z.
near(mesh.node(tip).position, [0.9, -1.925, 3]);
assert.ok(Math.abs(mesh.bar(0).force - 8) < 1e-10);
assert.equal(mesh.time, dt);
assert.deepEqual(mesh.node(anchor).position, origin);
for (const i of [tip, free]) {
    assert.deepEqual(mesh.node(i).velocity, zero);
    assert.equal(mesh.isFixed(i), false);
}

// Fully restraining the tip at its original position unloads the bar.
// The rotated frame must now carry all three load components.
const stop = { node: tip, position: [1, -2, 3], rotation };
const retry = mesh.solveStaticFrames([stop, pin], 1, 1e-10);
near(mesh.node(tip).position, stop.position);
near(retry.forces[0], [3.4, -8.8, -7]);
near(retry.forces[1], [-3, 4, -5]);
near(result.forces[1], [-3, -4, -7]);

mesh.setLoad(tip, zero);
mesh.setLoad(free, zero);
assert.equal(mesh.solveStaticFrames([stop, pin]).corrections, 0);
assert.deepEqual(mesh.solveStaticFrames([]), { corrections: 0, forces: [] });
