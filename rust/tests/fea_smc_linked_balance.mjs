import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const settings = { model: "hooke", useMaterialProperties: false };
function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}

// Three groups of forces in one solve. The effective inverse mass of
// the hit on the upper triangle is 3/8. With 5 kg attached, a = 3 Z.
mesh.reset();
for (const z of [0, 1 / 8]) {
    for (const [x, y] of [[0, 0], [1, 0], [0, 1]]) mesh.addNode([x, y, z], z === 0, 1);
}
for (const mass of [2, 3]) mesh.addNode([1 / 4, 1 / 4, 1 / 8], false, mass);
for (let i = 3; i < 8; i++) mesh.setVelocity(i, [1, 0, -0.5]);
mesh.setLoad(7, [4, 0, -1]);
const witness = {
    first: [0, 1, 2], second: [3, 4, 5], normal: [0, 0, 1], distance: -1 / 16,
    pointA: [0.25, 0.25, 3 / 32], pointB: [0.25, 0.25, 1 / 32], friction: 0.25,
};
const mixed = { coefficients: { kn: 352, kt: 16, gn: 8, gt: 4 } };
const attachment = { node: 6, face: witness.second, area: [0.25, 0.25] };
const input = [1 / 8, [witness], settings, [mixed, mixed]];
// Duplicate the same coincidence through two different kinds of rows.
const before = [mesh.time, mesh.node(6), mesh.node(7)];
assert.throws(() => mesh.stepSmcLinked(...input, [[6, 3]], [{ ...attachment, area: [0, 0] }]), RangeError);
assert.deepEqual([mesh.time, mesh.node(6), mesh.node(7)], before);
const result = mesh.stepSmcLinked(...input, [[7, 6]], [attachment]);
compare(result.contacts[0], [-4, 0, 24], 1e-11, "mixed contact");
compare(result.links[0], [-4, 0, 10], 1e-11, "mixed node link");
compare(result.faces[0], [-4, 0, 16], 1e-11, "mixed face");
for (const i of [6, 7]) compare(mesh.node(i).velocity, [1, 0, -0.125], 1e-11, "mixed motion");
