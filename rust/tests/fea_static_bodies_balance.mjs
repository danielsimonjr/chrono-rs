// Two 3-2-1 fixtures share fixed supports and split the load of one free node.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module, [0, 0, -2]);
const dt = 1 / 16, zero = [0, 0, 0];
const supports = [zero, [2, 0, 0], [0, 1, 0], [2, 2, 0]];
supports.forEach(p => mesh.addNode(p, true));
const tip = mesh.addNode([1.25, -0.25, 0.5], false, 1);
mesh.setVelocity(tip, [1, 2, 3]);
mesh.step(dt);
mesh.setLoad(tip, [3, 4, 7]);
const aroundZ = angle => [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
const bodies = [
    { position: [0.25, -0.125, 0.25], mass: 2, force: [1, 2, 7], torque: [2, -1, 6] },
    { position: [1.75, 0.125, 0], mass: 3, force: [-1, 2, 3], torque: [-4, 3, -2],
        rotation: aroundZ(Math.PI / 2 + 0.125) },
];
const yz = [false, true, true], z = [false, false, true];
const links = [
    { body: 1, node: 1, position: zero },
    { body: 0, node: 1, position: [2, 0, 0], axes: yz },
    { body: 1, node: tip, position: [0, 1, 0], axes: [true, false, false] },
    { body: 0, node: 2, position: [0, 1, 0], axes: z },
    { body: 1, node: 3, position: [2, 0, 0], axes: yz },
    { body: 0, node: 0, position: zero },
    { body: 1, node: 0, position: [0, 2, 0], axes: z },
    { body: 0, node: tip, position: [1, 0, 0], axes: [true, false, true] },
];
const snapshot = () => [mesh.time, ...[0, 1, 2, 3, tip].map(i =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(input, constraints, ...args) {
    const before = snapshot(), original = structuredClone([input, constraints]);
    assert.throws(() => mesh.solveStaticBodies(input, constraints, ...args), RangeError);
    assert.deepEqual(snapshot(), before);
    assert.deepEqual([input, constraints], original);
}
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-9,
        `component ${i}: ${actual[i]} vs ${x}`));
}
reject([], []);
reject(bodies, null);
for (const bad of [
    { mass: 0 }, { mass: NaN }, { position: undefined }, { position: [0, 1, Infinity] },
    { rotation: [0, 0, 0, 0] }, { torque: [0, 1] }, { force: [0, NaN, 0] }, { extra: 1 },
]) reject([bodies[0], { ...bodies[1], ...bad }], links);
for (const body of [undefined, -1, 0.5, 2, 2 ** 32, NaN, "1"]) {
    reject(bodies, [{ ...links[0], body }, ...links.slice(1)]);
}
reject(bodies, [...links, links[2]]);
reject(bodies, links.filter((_, i) => i !== 6)); // second body can roll
for (const n of [0, -1, 1.5, Infinity, 2 ** 31]) reject(bodies, links, n);
for (const tol of [0, -1, "1e-10", NaN, Infinity]) reject(bodies, links, 50, tol);
reject(bodies, links, 1, 1e-10);

// At equilibrium body 1's local X points along world Y. Its tip link
// balances 4 N along Y. Body 0's tip link balances 3 N along X and 5 N
// along Z. Including gravity, the fixed supports must carry the following
// world loads and moments about their respective centers of mass.
// Body 0 carries [4,2,8] N and [2,-6,6] N m.
// Body 1 carries [-1,6,-3] N and [-4,3,-6] N m.
const reactions = [
    [-4, 6, -2.5], [0, 3, 3], [0, -4, 0], [0, 0, 2],
    [3, 0, -2], [4, -1, 3], [0, 0, 1.5], [-3, 0, -5],
];
const original = structuredClone([bodies, links]);
const result = mesh.solveStaticBodies(bodies, links);
assert.deepEqual([bodies, links], original);
assert.ok(Number.isInteger(result.corrections) && result.corrections > 1);
assert.equal(result.poses.length, 2);
near(result.poses[0].position, zero);
near(result.poses[0].rotation, aroundZ(0));
near(result.poses[1].position, [2, 0, 0]);
near(result.poses[1].rotation, aroundZ(Math.PI / 2));
assert.equal(result.forces.length, links.length);
reactions.forEach((force, i) => near(result.forces[i], force));
near(mesh.node(tip).position, [1, 0, 0]);
assert.deepEqual(mesh.node(tip).velocity, zero);
supports.forEach((p, i) => assert.deepEqual(mesh.node(i).position, p));
assert.equal(mesh.time, dt);
