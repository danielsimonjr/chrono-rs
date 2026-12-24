// A 3-2-1 fixture determines a static rigid body's pose and six reaction components.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0], center = [1, -2, 3];
const aroundZ = angle => [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
const links = [
    { node: 0, position: zero },
    { node: 1, position: [2, 0, 0], axes: [false, true, true] },
    { node: 2, position: [0, 1, 0], axes: [false, false, true] },
    { node: 3, position: [0, 0, 1] },
];
const body = { mass: 2, position: [1.25, -2.25, 3.125], force: [4, -5, 9], torque: [6, -7, 8] };
function prepare(turned) {
    mesh.reset([0, 0, -4]);
    mesh.addNode(center, true);
    mesh.addNode(turned ? [1, 0, 3] : [3, -2, 3], true);
    mesh.addNode(turned ? [0, -2, 3] : [1, -1, 3], true);
    mesh.addNode([-1, 1, 0], false, 1);
    mesh.setVelocity(3, [1, 2, 3]);
    mesh.step(dt);
    mesh.setLoad(3, [2, 0, 4]);
}
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-9,
        `component ${i}: ${actual[i]} vs ${x}`));
}
const snapshot = () => [mesh.time, ...links.map(({ node }) =>
    [mesh.node(node), mesh.referencePosition(node), mesh.isFixed(node)])];
function reject(input, constraints, ...args) {
    const before = snapshot(), original = structuredClone([input, constraints]);
    assert.throws(() => mesh.solveStaticBody(input, constraints, ...args), RangeError);
    assert.deepEqual(snapshot(), before);
    assert.deepEqual([input, constraints], original);
}

prepare(false);
for (const bad of [
    { mass: undefined }, { mass: 0 }, { mass: -1 }, { mass: Infinity }, { mass: "2" },
    { position: undefined }, { position: [1, 2] }, { position: [0, NaN, 0] },
    { rotation: [0, 0, 0, 0] }, { rotation: [1, 0, 0] }, { rotation: [1, 0, Infinity, 0] },
    { force: [0, -Infinity, 0] }, { torque: [0, 1] }, { extra: 1 },
]) reject({ ...body, ...bad }, links);
for (const bad of [
    { node: 4 }, { node: -1 }, { node: 1.5 }, { position: undefined },
    { axes: [false, false, false] }, { axes: [1, 0, 0] }, { rotation: [0, 0, 0, 0] }, { extra: 1 },
]) reject(body, [{ ...links[0], ...bad }, ...links.slice(1)]);
reject(body, [links[0], links[1], links[3]]); // unconstrained rotation about X
for (const n of [0, -1, 0.5, 2 ** 31, Infinity]) reject(body, links, n);
for (const tol of [0, -1, NaN, Infinity, "1e-10"]) reject(body, links, 50, tol);

// With only gravity, the central support carries the rigid body's full weight.
mesh.setLoad(3, [0, 0, 4]);
const gravity = mesh.solveStaticBody({ position: center, mass: 2 }, links);
near(gravity.position, center);
near(gravity.rotation, [1, 0, 0, 0]);
near(gravity.forces[0], [0, 0, -8]);
for (const f of gravity.forces.slice(1)) near(f, zero);

// The free node contributes +2 N along X one metre above the COM.
// Thus the fixed nodes carry [6,-5,1] N and [6,-5,8] N m including gravity.
// The second support lies two metres along local X, the third one along Y.
for (const turned of [false, true]) {
    prepare(turned);
    const angle = turned ? Math.PI / 2 : 0;
    const input = { ...body, rotation: aroundZ(angle + 0.125) };
    const original = structuredClone([input, links]);
    const held = links.slice(0, 3).map(({ node }) => mesh.node(node));
    reject(input, links, 1, 1e-10);
    const result = mesh.solveStaticBody(input, links, 50, 1e-10);
    assert.deepEqual([input, links], original);
    assert.ok(Number.isInteger(result.corrections) && result.corrections > 1);
    near(result.position, center);
    near(result.rotation, aroundZ(angle));
    const reactions = turned
        ? [[10, -5, 3], [-4, 0, 3], [0, 0, -5]]
        : [[6, -9, -7.5], [0, 4, 2.5], [0, 0, 6]];
    assert.equal(result.forces.length, 4);
    reactions.forEach((f, i) => near(result.forces[i], f));
    near(result.forces[3], [-2, 0, 0]);
    near(mesh.node(3).position, [1, -2, 4]);
    assert.deepEqual(mesh.node(3).velocity, zero);
    assert.deepEqual(links.slice(0, 3).map(({ node }) => mesh.node(node)), held);
    assert.equal(mesh.time, dt);
}
