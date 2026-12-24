// Replay fea-ffrf-surface.csv (ChFfrfSurface.h, ChFfrfTolerances.h) through WebAssembly; see fea_ffrf_surface.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { ffrfMeasuredLimit, ffrfScaleOperator, ffrfSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-ffrf-surface.csv", import.meta.url), "utf8");
// One product of two factors: one rounding, as in the native replay.
const TOLERANCE = 1e-15;
const counts = [0, 0, 0];
for (const line of csv.trim().split("\n")) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const take = (count, width) => Array.from({ length: count }, () => Array.from({ length: width }, next));
    const kind = next(), row = next();
    counts[kind]++;
    if (kind === 2) {
        const size = next(), nnz = next();
        const entries = take(nnz, 3), scale = take(size, 1).flat();
        const scaled = await ffrfScaleOperator(module, entries, scale);
        for (const [k, x] of scaled.entries()) {
            const [r, c, e] = take(1, 3)[0];
            assert.deepEqual([r, c], entries[k].slice(0, 2));
            assert.ok(Math.abs(x - e) <= TOLERANCE * Math.abs(e), `row ${row} entry ${k}: ${x} vs ${e}`);
        }
        assert.equal(at, v.length);
        continue;
    }
    const positions = take(next(), 3);
    const count = next();
    const input = kind === 0
        ? { positions, faces: take(count, 8).map(f => ({ nodes: f.slice(0, 4), numNodes: f[4], center: f.slice(5) })) }
        : { positions, tetrahedra: take(count, 4) };
    const triangles = await ffrfSurface(module, input);
    assert.deepEqual(triangles, take(next(), 3), `row ${row}`);
    assert.equal(at, v.length);
}
assert.deepEqual(counts, [4, 6, 3]);
// MeasuredLimit, the same texts as fea_ffrf_rotation.rs.
for (const line of (await readFile(new URL("fea-ffrf-rotation.txt", import.meta.url), "utf8")).trim().split("\n")) {
    const [numbers, text] = line.split("\t");
    const [m, l] = numbers.split(",").map(Number);
    assert.equal(await ffrfMeasuredLimit(module, m, l), text);
}
// Rejections: a node outside the table, a node count of 5, an index outside the scales, the limit plus one.
const p = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
await assert.rejects(ffrfSurface(module, { positions: p, tetrahedra: [[0, 1, 2, 4]] }));
await assert.rejects(ffrfSurface(module, { positions: p, faces: [{ nodes: [0, 1, 2, 3], numNodes: 5, center: [0, 0, 0] }] }));
await assert.rejects(ffrfSurface(module, { positions: p, faces: [], tetrahedra: [] }));
await assert.rejects(ffrfScaleOperator(module, [[0, 3, 1]], [1, 1, 1]));
await assert.rejects(ffrfMeasuredLimit(module, NaN, 1));
const wasm = (await WebAssembly.instantiate(module, { env: {} })).exports;
// The largest accepted node table (2^18 positions, no faces) and one above it.
const max = 1 << 18;
const bigAt = wasm.mesh_values(3 * max) >>> 0;
const big = new Float64Array(wasm.memory.buffer, bigAt, 3 * max);
big.fill(0.5);
assert.equal(wasm.ffrf_surface(max, 1, 0), 1);
const biggerAt = wasm.mesh_values(3 * max + 3) >>> 0;
const bigger = new Float64Array(wasm.memory.buffer, biggerAt, 3 * max + 3);
bigger.fill(0.5);
assert.equal(wasm.ffrf_surface(max + 1, 1, 0), 0);
assert.ok(wasm.memory.buffer.byteLength < 96 << 20);
// A rejected call leaves the input numbers as they were.
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 3)[2], 0.5);
// The largest accepted face count (2^18 quadrilaterals of AddSolidFace on four nodes) and one above it.
const quads = count => {
    const at = wasm.mesh_values(12 + 8 * count) >>> 0;
    const values = new Float64Array(wasm.memory.buffer, at, 12 + 8 * count);
    values.set([0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0]);
    for (let i = 0; i < count; i++) values.set([0, 1, 2, 3, 4, 0.5, 0.5, i % 2 ? 1 : -1], 12 + 8 * i);
};
quads(max);
assert.ok(wasm.ffrf_surface(4, 0, max) >= 1);
quads(max + 1);
assert.equal(wasm.ffrf_surface(4, 0, max + 1), 0);
// The largest accepted operator (2^18 rows and entries) and one above each limit.
const operator = (size, nnz) => {
    const at = wasm.mesh_values(3 * nnz + size) >>> 0;
    const values = new Float64Array(wasm.memory.buffer, at, 3 * nnz + size);
    for (let i = 0; i < nnz; i++) values.set([i % size, i % size, 1], 3 * i);
    values.fill(2, 3 * nnz);
};
operator(max, max);
assert.equal(wasm.ffrf_scale_operator(max, max), max);
operator(max + 1, 1);
assert.equal(wasm.ffrf_scale_operator(max + 1, 1), 0);
operator(1, max + 1);
assert.equal(wasm.ffrf_scale_operator(1, max + 1), 0);
assert.ok(wasm.memory.buffer.byteLength < 96 << 20, `memory ${wasm.memory.buffer.byteLength}`);
console.log(`fea_ffrf_surface: memory ${wasm.memory.buffer.byteLength >> 20} MiB at the limits`);
console.log(`fea_ffrf_surface: ${counts.join(" + ")} rows passed`);
