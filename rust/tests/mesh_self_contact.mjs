// Swept self-contact in mesh coordinates, with no collision bodies added.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const world = await createSystem(await WebAssembly.compile(bytes));
world.addBody({ position: [4, -1, 8], radius: 0.25 });
const saved = world.checkpoint();
const d = 1 / 32;
const floor = [[-2, -2, 0], [2, -2, 0], [0, 2, 0]];
const tip = [[0, 0, d], [0.5, 0, 0.5 + d], [0, 0.5, 0.5 + d]];
const triangles = [[0, 1, 2], [3, 4, 5]];
const mesh = { vertices: [...floor, ...tip], triangles, sweepRadius: d };
const query = input => world.meshSelfContacts(input);
const hits = query(mesh);
assert.equal(hits.length, 1);
const [hit] = hits;
assert.deepEqual(hit.faces, [0, 1]);
assert.equal(hit.depth, -d);
assert.equal(hit.normal[2], 1);
assert.equal(hit.pointA[2], d);
assert.equal(hit.pointB[2], 0);
for (const point of [hit.pointA, hit.pointB, hit.normal]) {
    assert.ok(point[0] === 0 && point[1] === 0);
}
const reversed = query({ ...mesh, vertices: [...tip, ...floor] });
assert.equal(reversed.length, 1);
assert.equal(reversed[0].normal[2], -1);
assert.equal(reversed[0].pointA[2], 0);
assert.equal(reversed[0].pointB[2], d);
for (const sweepRadius of [undefined, 0, d / 2]) {
    assert.deepEqual(query({ ...mesh, sweepRadius }), []);
}
assert.deepEqual(query({ ...mesh, triangles: [[0, 2, 1], [3, 4, 5]] }), []);

// Even one shared vertex excludes the entire pair. Coincident vertices
// from triangle soup must be welded before this test.
for (const neighbor of [[3, 4, 0], [3, 4, 6], [3, 1, 0]]) {
    assert.deepEqual(query({ ...mesh, vertices: [...mesh.vertices, floor[0]],
        triangles: [triangles[0], neighbor] }), []);
}

// Two distinct faces on the diagonal receive the same contact. Only the
// first incident face of the probe owns the tip.
const seam = query({
    vertices: [[-1, 0, 0], [1, 0, 0], [0, 1, 0], [0, -1, 0], ...tip, [-1, 0, 1], [0, -1, 1]],
    triangles: [[0, 1, 2], [1, 0, 3], [4, 5, 6], [4, 7, 8]],
    sweepRadius: d,
});
assert.deepEqual(seam.map(h => h.faces), [[0, 2], [1, 2]]);
assert.ok(seam.every(h => h.depth === -d));

// Flat typed buffers as returned by mesh parsers. The paired faces run
// in opposite spatial orders across almost 18 million potential pairs.
const tiles = 3000;
const positions = new Float64Array(18 * tiles);
const indices = Uint32Array.from({ length: 6 * tiles }, (_, i) => i);
for (let i = 0; i < 2 * tiles; i++) {
    const tile = i < tiles ? tiles - 1 - i : i - tiles;
    const vertices = i < tiles ? floor : tip;
    vertices.forEach(([x, y, z], j) => positions.set([8 * tile + x, y, z], 9 * i + 3 * j));
}
const large = query({ positions, indices, sweepRadius: d });
assert.equal(large.length, tiles);
large.forEach(({ faces, pointA, depth }, i) => {
    assert.deepEqual(faces, [i, 2 * tiles - 1 - i]);
    assert.equal(pointA[0], 8 * (tiles - 1 - i));
    assert.equal(depth, -d);
});

for (const sweepRadius of [-1, Infinity, NaN, Number.MAX_VALUE, "1"]) {
    assert.throws(() => query({ ...mesh, sweepRadius }), RangeError);
}
for (const face of [[0, 0, 1], [0, 1, 6], [1, 2, 3.5]]) {
    assert.throws(() => query({ ...mesh, triangles: [face] }), RangeError);
}
assert.deepEqual(query(mesh), hits);
assert.deepEqual(world.checkpoint(), saved);
