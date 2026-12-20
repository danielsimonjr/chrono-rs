// Reaction sums use the saved witnesses, independent of the current mesh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
assert.deepEqual(mesh.triangleReactions([], []), [zero, zero]);

const contacts = [
    { pointA: [1, 0, 0], pointB: [1, 0, 0.5] },
    { pointA: new Float32Array([0, 2, 0]), pointB: [0, 2, -1] },
];
const forces = [[2, 0, 4], new Float64Array([0, -2, 1])];
const expected = [
    { force: [-2, 2, -5], torque: [-2, 4, 0] },
    { force: [2, -2, 5], torque: [0, -3, 0] },
];
const loads = mesh.triangleReactions(contacts, forces);
assert.deepEqual(loads, expected);
assert.deepEqual(mesh.triangleReactions(contacts, forces, new Float64Array([1, 1, 1])), [
    { force: [-2, 2, -5], torque: [5, 1, -4] },
    { force: [2, -2, 5], torque: [-7, 0, 4] },
]);
assert.deepEqual(mesh.triangleReactions(
    contacts.map(({ pointA, pointB }) => ({ pointA: pointB, pointB: pointA })),
    forces.map(f => f.map(v => -v)),
), [expected[1], expected[0]]);

// A leading link force or a missing hit must fail before any summation.
const node = mesh.addNode([1, 2, 3], true);
const before = mesh.node(node);
const huge = Number.MAX_VALUE;
for (const args of [
    [null, []], [[], null], [contacts, forces.slice(1)], [contacts, [[0, 0, 0], ...forces]],
    [[null], [forces[0]]], [[{}], [forces[0]]], [[contacts[0]], [null]],
    ...[null, [], [1, 2], [1, 2, 3, 4], [Infinity, 0, 0], [0, NaN, 0], [0, 0, "3"]].flatMap(bad => [
        [contacts, forces, bad], [contacts, [forces[0], bad]],
        [[contacts[0], { ...contacts[1], pointA: bad }], forces],
        [[contacts[0], { ...contacts[1], pointB: bad }], forces],
    ]),
    [contacts, [[huge, 0, 0], [huge, 0, 0]]],
    [[{ pointA: [0, huge, 0], pointB: [0, 0, 0] }], [[2, 0, 0]]],
    [Array(33334).fill(contacts[0]), Array(33334).fill(forces[0])],
]) assert.throws(() => mesh.triangleReactions(...args), RangeError);

assert.equal(mesh.time, 0);
assert.deepEqual(mesh.node(node), before);
assert.deepEqual(loads, expected);
assert.deepEqual(mesh.triangleReactions(contacts, forces), expected);
