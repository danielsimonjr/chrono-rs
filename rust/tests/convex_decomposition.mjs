// Replays convex-decomposition.csv (src/tests/rust/convex-decomposition.sh)
// through the Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConvexDecomposition, parseConvexHulls } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = [[], [], []];
for (const line of (await file("convex-decomposition.csv")).trim().split("\n")) {
    const row = line.split(",").map(Number);
    rows[row[0]].push(row);
}
const [triangles, cases, corners] = rows;
const mesh = k => triangles.filter(r => r[1] === k).map(r => [r.slice(2, 5), r.slice(5, 8), r.slice(8, 11)]);
let worst = 0, count = 0;
for (const c of cases) {
    const d = await createConvexDecomposition(module);
    d.addTriangles(mesh(c[2]));
    d.setParameters({ maxHulls: c[3], maxHullVertices: c[4], resolution: c[5], volumeErrorPercent: c[6], maxRecursionDepth: c[7],
        shrinkWrap: c[8] === 1 });
    assert.equal(d.compute(), c[9], `case ${c[1]}`);
    assert.equal(d.hullCount, c[9]);
    const want = corners.filter(r => r[1] === c[1]);
    let at = 0;
    for (let h = 0; h < c[9]; h++) {
        const { vertices, faces } = d.hull(h);
        for (const i of faces.flat()) {
            const r = want[at++];
            assert.equal(r[2], h);
            const error = Math.hypot(...vertices[i].map((x, k) => x - r[3 + k]));
            worst = Math.max(worst, error);
            assert.ok(error <= 1e-14, `case ${c[1]} hull ${h}: ${vertices[i]} ${r}`);
        }
        count += faces.length;
    }
    assert.equal(at, want.length);
    assert.equal(d.hull(c[9]), null);
    if (c[1] === 0) {
        assert.equal(d.toChulls(), await file("convex-decomposition.chulls"));
        assert.equal(d.toObj(), await file("convex-decomposition.obj"));
        assert.equal((await parseConvexHulls(module, d.toChulls())).length, c[9]);
    }
}
assert.equal(cases.length, 9);
assert.equal(count * 3, corners.length);

const d = await createConvexDecomposition(module);
assert.equal(d.compute(), 0);
const flat = mesh(0);
d.addMesh({ vertices: flat.flat(), faces: flat.map((_, i) => [3 * i, 3 * i + 1, 3 * i + 2]) });
d.setParameters();
const hulls = d.compute();
assert.equal(hulls, cases[0][9]);
assert.throws(() => d.setParameters({ maxHulls: 0 }), RangeError);
assert.throws(() => d.setParameters({ maxHullVertices: 3 }), RangeError);
assert.throws(() => d.setParameters({ resolution: 1e6 }), RangeError);
assert.throws(() => d.setParameters({ volumeErrorPercent: -1 }), RangeError);
assert.throws(() => d.addTriangles([[[0, 0, 0], [1, 0, 0], [0, NaN, 0]]]), RangeError);
assert.throws(() => d.addMesh({ vertices: flat[0], faces: [[0, 1, 3]] }), RangeError);
assert.equal(d.compute(), hulls);
d.reset();
assert.deepEqual([d.hullCount, d.compute()], [0, 0]);

// The finest grid on a solid block stays within the memory of one call.
const imports = Object.fromEntries(WebAssembly.Module.imports(module).map(i => [i.module, {}]));
const wasm = (await WebAssembly.instantiate(module, imports)).exports;
const box = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
    .flatMap(t => t.flatMap(i => [i & 1, i >> 1 & 1, i >> 2]));
const offset = wasm.mesh_values(box.length) >>> 0;
new Float64Array(wasm.memory.buffer, offset, box.length).set(box);
assert.equal(wasm.convex_decomposition_add(), 1);
assert.equal(wasm.convex_decomposition_set_parameters(256, 64, 440000, 0, 2, 1), 1);
const parts = wasm.convex_decomposition_compute();
assert.ok(parts > 0);
// Unlimited splitting makes more parts than one call may merge or keep.
for (const hulls of [1, 0xffffffff]) {
    assert.equal(wasm.convex_decomposition_set_parameters(hulls, 64, 440000, 0, 32, 1), 1);
    assert.equal(wasm.convex_decomposition_compute(), -1);
    assert.equal(wasm.convex_decomposition_count(), parts);
}
// A few hundred parts merged into one.
assert.equal(wasm.convex_decomposition_set_parameters(1, 64, 440000, 0, 8, 1), 1);
assert.equal(wasm.convex_decomposition_compute(), 1);
const memory = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
console.log(`convex-decomposition: ${cases.length} cases, ${count} triangles, largest error ${worst}, block ${memory} MiB`);
