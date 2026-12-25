// Replays field-drawer.csv (ChVisualModelMesh::Update of ChDrawer.h, with
// ChDrawerTetrahedron_4, ChDrawerHexahedron_8 and AutoComputeNormals)
// through WebAssembly with createFieldDrawer, as field_drawer.rs does
// natively, in the element order of row 1 of each case. Tolerance,
// declared before the comparison: indices exact, positions, normals and
// properties 4e-15 absolute (measured 4.4e-16).
const TOLERANCE = 4e-15;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldDrawer } from "../web/chrono.mjs";

let memory, exports;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    exports = result.exports ?? result.instance.exports;
    memory = exports.memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const drawer = await createFieldDrawer(await readFile(path));
const rows = (await readFile(new URL("field-drawer.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const row = (tag, c) => (rows.find(r => r[0] === tag && r[1] === c) ?? []).slice(2);

function nodes(c) {
    const at = [[0, 0, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], [1, 1, 1], [2, 1, 1],
        [2, 2, 1], [1, 2, 1], [1, 1, 2], [2, 1, 2], [2, 2, 2], [1, 2, 2]];
    if (c === 4) at[5] = at[4];
    return at.map((p, k) => ({ reference: p, pos: [p[0] + k / 50, p[1] - k / 100, p[2] + k / 200], vel: [k, 1, -k] }));
}
let worst = 0;
const close = (got, want, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((g, k) => {
        const e = Math.abs(g - want[k]);
        assert.ok(e <= TOLERANCE, `${what} ${k}: ${g} vs ${want[k]}`);
        worst = Math.max(worst, e);
    });
};
for (const c of [1, 2, 3, 4]) {
    const elements = row(1, c).map(n => (n === 4 ? [0, 1, 2, 3] : [4, 5, 6, 7, 8, 9, 10, 11]));
    const extra = c >= 3;
    const m = drawer.build({ nodes: nodes(c), elements, extractPosition: extra, shrink: extra ? 0.75 : 0, scalar: extra, vector: extra });
    assert.deepEqual([m.vertices.length, m.triangles.length, m.normals.length], row(0, c));
    assert.deepEqual(m.triangles.flat(), row(2, c));
    assert.deepEqual(m.normalIndices.flat(), row(3, c));
    close(m.vertices.flat(), row(4, c), `case ${c} vertices`);
    close(m.normals.flat(), row(5, c), `case ${c} normals`);
    if (extra) {
        close(m.scalars, row(6, c), `case ${c} scalars`);
        close(m.vectors.flat(), row(7, c), `case ${c} vectors`);
    }
}
// Rejections: a bad element, a node index out of range, a nonfinite shrink.
const n = nodes(1);
assert.throws(() => drawer.build({ nodes: n, elements: [[0, 1, 2]] }));
assert.throws(() => drawer.build({ nodes: n, elements: [[0, 1, 2, 12]] }));
assert.throws(() => drawer.build({ nodes: n, elements: [[0, 1, 2, 3]], shrink: NaN }));
// Limits: 4,000 nodes and 2,000 hexahedra are drawn; one element or one
// node more is refused, also by the export itself.
const blockNodes = [];
for (let k = 0; k < 1000; ++k)
    for (const [y, z] of [[0, 0], [1, 0], [1, 1], [0, 1]]) blockNodes.push({ reference: [k, y, z], pos: [k, y, z], vel: [0, 0, 0] });
const hexa = Array.from({ length: 999 }, (_, k) => [0, 1, 2, 3].map(i => 4 * k + i).concat([0, 1, 2, 3].map(i => 4 * k + 4 + i)));
const stacked = Array.from({ length: 2000 }, (_, k) => hexa[k % 999]);
const big = drawer.build({ nodes: blockNodes, elements: stacked, extractPosition: true, shrink: 0.9, scalar: true, vector: true });
assert.equal(big.vertices.length, 16000);
assert.throws(() => drawer.build({ nodes: blockNodes, elements: [...stacked, hexa[0]] }));
const four = Array.from({ length: 4001 }, (_, k) => ({ reference: [k, 0, 0], pos: [k, 0, 0], vel: [0, 0, 0] }));
assert.throws(() => drawer.build({ nodes: four, elements: [] }));
const raw = [4001, ...four.flatMap(() => new Array(10).fill(0)), ...new Array(12).fill(0)];
raw[raw.length - 5] = -1;
const bytes = new Uint8Array(Float64Array.from(raw).buffer);
const off = exports.input_buffer(bytes.length) >>> 0;
new Uint8Array(memory.buffer, off, bytes.length).set(bytes);
assert.equal(exports.field_drawer_query(2, 0, 0), 0);
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_drawer: ${rows.length} rows, largest error ${worst.toExponential(1)}`);
