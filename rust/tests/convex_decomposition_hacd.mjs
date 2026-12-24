// Replays convex-decomposition-hacd.csv (src/tests/rust/convex-decomposition-hacd.sh)
// through the Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConvexDecompositionHacd, parseConvexHulls } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = [[], [], [], [], []];
for (const line of (await file("convex-decomposition-hacd.csv")).trim().split("\n")) {
    const row = line.split(",").map(Number);
    rows[row[0]].push(row);
}
const [triangles, cases, sizes, points, faces] = rows;
const mesh = k => triangles.filter(r => r[1] === k).map(r => [r.slice(2, 5), r.slice(5, 8), r.slice(8, 11)]);
const prepare = async (c, quirks) => {
    const d = await createConvexDecompositionHacd(module);
    d.setCompiledQuirks(quirks);
    d.addTriangles(mesh(c[2]));
    if (c[3]) {
        d.setParameters({ maxHulls: c[4], maxMergedHulls: c[5], maxHullVertices: c[6], concavity: c[7], smallClusterPercent: c[8],
            fuseTolerance: c[9] });
    }
    return d;
};
let worst = 0, count = 0;
for (const c of cases) {
    const d = await prepare(c, true);
    assert.equal(d.compute(), c[10], `case ${c[1]}`);
    assert.equal(d.hullCount, c[10]);
    for (const [, , h, nv, nf] of sizes.filter(r => r[1] === c[1])) {
        const mine = r => r[1] === c[1] && r[2] === h;
        const hull = d.hull(h), wanted = points.filter(mine), corners = faces.filter(mine);
        assert.deepEqual([hull.vertices.length, hull.faces.length], [nv, nf]);
        assert.deepEqual([wanted.length, corners.length], [nv, nf]);
        const compare = (a, b) => {
            const error = Math.max(...a.map((x, i) => Math.abs(x - b[i])));
            worst = Math.max(worst, error);
            assert.ok(error <= 1e-14, `case ${c[1]} hull ${h}: ${a} ${b}`);
        };
        wanted.forEach((r, i) => compare(hull.vertices[i], r.slice(3)));
        corners.forEach((r, i) => compare(hull.faces[i].flatMap(k => hull.vertices[k]), r.slice(3)));
        count += nf;
    }
    assert.equal(d.hull(c[10]), null);
    assert.equal(d.compute(), c[11]);
    d.reset();
    assert.equal(d.hullCount, 0);
    d.addTriangles(mesh(c[2]));
    assert.equal(d.compute(), c[12]);
}
assert.equal(cases.length, 16);
assert.equal(count, faces.length);

const d = await prepare(cases[1], false);
assert.equal(d.compute(), cases[1][10]);
assert.equal(d.toChulls(), await file("convex-decomposition-hacd.chulls"));
assert.equal(d.toObj(), await file("convex-decomposition-hacd.obj"));
assert.equal((await parseConvexHulls(module, d.toChulls())).length, d.hullCount);
// By default a part without volume gives no hull.
assert.equal((await prepare(cases[14], false)).compute(), cases[14][10] - 1);

const hulls = d.hullCount;
for (const bad of [{ maxHulls: 0 }, { maxHullVertices: 3 }, { concavity: -1 }, { concavity: 1e39 }, { smallClusterPercent: NaN },
    { fuseTolerance: -1 }, { maxMergedHulls: -1 }]) {
    assert.throws(() => d.setParameters(bad), RangeError);
}
assert.throws(() => d.setCompiledQuirks(1), RangeError);
assert.throws(() => d.addTriangles([[[0, 0, 0], [1, 0, 0], [0, 1.1e10, 0]]]), RangeError);
assert.throws(() => d.addMesh({ vertices: mesh(0)[0], faces: [[0, 1, 3]] }), RangeError);
assert.equal(d.compute(), hulls);
d.reset();
assert.deepEqual([d.hullCount, d.compute()], [0, 0]);
const flat = mesh(0);
d.addMesh({ vertices: flat.flat(), faces: flat.map((_, i) => [3 * i, 3 * i + 1, 3 * i + 2]) });
d.setParameters();
assert.equal(d.compute(), cases[0][10]);

// The largest inputs stay within the memory of one call.
const imports = Object.fromEntries(WebAssembly.Module.imports(module).map(i => [i.module, {}]));
const wasm = (await WebAssembly.instantiate(module, imports)).exports;
const load = values => {
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
    return wasm.convex_decomposition_hacd_add();
};
const box = (x, y, z, s) => [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6],
    [1, 3, 5], [3, 7, 5]].flatMap(t => t.flatMap(i => [x + s * (i & 1), y + s * (i >> 1 & 1), z + s * (i >> 2)]));
const boxes = (n, gap, s = 1) => Array.from({ length: n }, (_, i) => box(i % 16 * gap, (i >> 4) % 16 * gap, (i >> 8) * gap, s)).flat();
const run = (values, ...parameters) => {
    wasm.convex_decomposition_hacd_reset();
    assert.equal(load(values), 1);
    assert.equal(wasm.convex_decomposition_hacd_set_parameters(...parameters), 1);
    return wasm.convex_decomposition_hacd_compute();
};
// 2^15 triangles are the most, here in more hulls than may be merged; the hulls of the call before stay.
assert.equal(run(boxes(1024, 1.5), 0xffffffff, 0xffffffff, 64, 0.2, 0, 1e-9), 1024);
const many = boxes(2730, 1.5);
assert.equal(run(many, 0xffffffff, 0xffffffff, 64, 0.2, 0, 1e-9), -1);
assert.equal(load(many.slice(0, 72)), 1);
assert.equal(load(many.slice(0, 9)), 0);
// Hulls that touch merge into fewer.
assert.ok(run(boxes(60, 1.05), 256, 8, 64, 0.2, 0, 1e-9) <= 8);
assert.equal(run(boxes(1024, 1.05), 0xffffffff, 1, 64, 0.2, 0, 1e-9), 1);
// Triangles that share every point and edge need copies of the points.
const copies = Array.from({ length: 1024 }, () => box(0, 0, 0, 1).slice(0, 9)).flat();
assert.equal(run(copies, 256, 256, 64, 0.2, 0, 1e-9), 0);
assert.equal(load(copies.slice(0, 9)), 1);
assert.equal(wasm.convex_decomposition_hacd_compute(), -1);
// A closed surface that ends in one cluster.
const [n, m] = [64, 64];
const torus = (i, j) => {
    const u = 2 * Math.PI * (i % n) / n, v = 2 * Math.PI * (j % m) / m, r = 1 + 0.3 * Math.cos(v);
    return [r * Math.cos(u), r * Math.sin(u), 0.3 * Math.sin(v)];
};
const surface = [];
for (let i = 0; i < n; i++) {
    for (let j = 0; j < m; j++) {
        const [a, b, c, e] = [torus(i, j), torus(i + 1, j), torus(i + 1, j + 1), torus(i, j + 1)];
        surface.push(...a, ...b, ...c, ...a, ...c, ...e);
    }
}
const start = performance.now();
assert.equal(run(surface, 1, 256, 64, 0.2, 0, 1e-9), 1);
const seconds = (performance.now() - start) / 1000;
const memory = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
console.log(`convex-decomposition-hacd: ${cases.length} cases, ${count} triangles, largest error ${worst}, ` +
    `torus of ${surface.length / 9} triangles in ${seconds.toFixed(1)} s, ${memory} MiB`);
