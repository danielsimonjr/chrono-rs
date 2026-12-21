// A swept XYZ tip shares its smooth contact impulse with a linked point mass.
import assert from "node:assert/strict";
import { compare, dt, materials, replay, scene, settings, surface, tip, upper } from "./common/smc_linked.mjs";

const file = new URL("fea-smc-linked.csv", import.meta.url);
const test = await scene();
const { mesh, contacts, nodes, reset } = test;
function reject(...args) {
    const before = [mesh.time, nodes()];
    assert.throws(() => mesh.stepSmcLinked(...args), RangeError);
    assert.deepEqual([mesh.time, nodes()], before);
}

const initial = contacts(), pair = [[0, 6]];
const face = { node: 6, face: upper, area: [0, 0] };
assert.equal(initial.length, 1);
for (const bad of [0, -dt, NaN, Infinity]) reject(bad, initial, settings, materials, pair, []);
reject(dt, initial, { model: "unknown" }, materials, pair, []);
reject(dt, initial, settings, [surface], pair, []);
reject(dt, initial, settings, [surface, { restitution: -1 }], pair, []);
reject(dt, [...initial, { ...initial[0], normal: [0, 0, 0] }], settings, materials, pair, []);
for (const bad of [null, [[0]], [[0, 0]], [[0, -1]], [[6, 7]], [[0, 6], [6, 0]]]) {
    reject(dt, initial, settings, materials, bad, []);
}
for (const bad of [
    { node: 2 }, { node: 7 }, { face: [0, 1] }, { face: [0, 1, 1] },
    { area: [0] }, { area: [NaN, 0] }, { offset: Infinity }, { extra: 1 },
]) reject(dt, initial, settings, materials, [], [{ ...face, ...bad }]);

// A face attachment at vertex 0 imposes the same coincidence as the
// node pair. Its reaction is on node 6, opposite the reference on node 0.
await replay(test, file, 10, pair, [], -1);
await replay(test, file, 10, [], [face], -1);

reset();
assert.deepEqual(mesh.stepSmcLinked(dt, [], settings, materials, [], []),
    { contacts: [], links: [], faces: [] });
assert.equal(mesh.time, dt);
compare(mesh.node(6).position, [0.5 * dt, 0, tip[2] - 0.125 * dt], 1e-13, "free flight");
