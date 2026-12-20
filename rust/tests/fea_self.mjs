// Bullet self-contact excludes triangles sharing a node, even at a fold.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const radius = 1 / 16, friction = 0.5;
const faces = [[0, 1, 2], [3, 4, 5]];
const positions = [
    [-1, -1, 0], [1, -1, 0], [0, 1, 0],
    [0, 1, 0], [1 / 8, -1 / 8, radius], [-1 / 8, -1 / 8, radius],
];
async function foldedMesh() {
    const mesh = await createMesh(module);
    positions.forEach((p, i) => mesh.addNode(p, i < 3));
    for (let i = 3; i < 6; i++) {
        const [x, y, z] = positions[i];
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400 });
    }
    return mesh;
}
const snapshot = mesh => [mesh.time, ...positions.map((_, i) => mesh.node(i))];
const mesh = await foldedMesh(), other = await foldedMesh();
const before = snapshot(mesh);
const self = (ids = faces) => mesh.bulletSelfContacts(ids, radius, friction);

// Nodes 2 and 3 coincide. Separate node IDs permit contact at the two
// lower corners, while sharing the apex (or an edge) excludes the pair.
const contacts = self();
const separate = other.bulletSurfaceContacts([faces[0]], [faces[1]], [radius, radius], friction);
assert.equal(contacts.length, 2);
assert.deepEqual(contacts, separate);
assert.deepEqual(self(faces.map(ids => new Uint32Array(ids))), separate);
assert.deepEqual(self([faces[0], [2, 4, 5]]), []);
assert.deepEqual(self([faces[0], [2, 1, 5]]), []);
assert.deepEqual(self([faces[0]]), []);
assert.deepEqual(self([]), []);
for (const hit of contacts) {
    assert.equal(hit.distance, -radius);
    assert.equal(hit.normal[2], 1);
    assert.equal(hit.pointA[2], radius);
    assert.equal(hit.pointB[2], 0);
}

for (const args of [
    [null, radius, friction], [faces.flat(), radius, friction], [faces, [radius], friction],
    ...[[[0, 1]], [[0, 1, 1]], [[0, 1, 2], [2, 0, 1]], [[0, 2, 3]], [[0, 1, 9]],
        [[0, 1, -1]], [[0, 1, 2.5]]].map(ids => [ids, radius, friction]),
    ...[0, -1, NaN, Infinity, Number.MAX_VALUE].map(r => [faces, r, friction]),
    ...[-1, NaN, Infinity, undefined].map(mu => [faces, radius, mu]),
]) assert.throws(() => mesh.bulletSelfContacts(...args), RangeError);
assert.deepEqual(snapshot(mesh), before);
assert.deepEqual(self(), separate);

const advance = (target, hits) => target.stepProjectedMeshContacts(1 / 128, [], hits, { maxRecoverySpeed: 1 / 4 });
const loads = advance(mesh, contacts);
assert.deepEqual(loads, advance(other, separate));
assert.ok(loads.every(force => force[2] > 0));
assert.deepEqual(snapshot(mesh), snapshot(other));
assert.ok(mesh.node(4).velocity[2] > 0);

// 1,155 faces fit the unordered-pair budget, one more exceeds it.
mesh.reset();
const sparse = Array.from({ length: 1156 }, (_, i) =>
    [[0, 2 * i, 0], [1, 2 * i, 0], [0, 2 * i + 1, 0]].map(p => mesh.addNode(p)));
assert.deepEqual(self(sparse.slice(1)), []);
assert.throws(() => self(sparse), RangeError);
assert.equal(mesh.time, 0);
