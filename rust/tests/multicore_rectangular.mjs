// Pass an optional third argument resolving to the Node webgpu package
// to also check Vulkan execution against original Chrono f32 products.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMatrixBatch, createRectangularBatch } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function read(name) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    return text.trim().split("\n").map(s => s.split(",").map(Number));
}
// A raw call with another number than 0 (SVD) or 1 (polar) is refused.
{
    const { exports } = await WebAssembly.instantiate(wasm);
    assert.deepEqual([0, 1, 2, 16, -1].map(k => exports.multicore_mixed(k)), [0, 0, -1, -1, -1]);
}
const rectangles = await read("multicore-rectangular.csv");
assert.equal(rectangles.length, 28);
async function replay(batch, repetitions) {
    const { backend, precision } = batch;
    const gpu = backend === "webgpu";
    const Typed = precision === "f32" ? Float32Array : Float64Array;
    const selected = rectangles.filter(row => row[0] === (precision === "f32" ? 32 : 64));
    assert.equal(selected.length, 14);
    const rows = Array.from({length: repetitions}, () => selected).flat();
    const pack = (at, width) => new Typed(rows.flatMap(row => row.slice(at, at + width)));
    const a = pack(1, 6), b = pack(7, 6), s = pack(13, 6), v = pack(19, 2);
    let peak = 0;
    for (const [op, l, r, expected] of [
        [batch.multiplyVector, a, v, pack(21, 3)],
        [batch.symmetricMultiply, s, a, pack(24, 6)],
        [batch.transposeProduct, a, b, pack(30, 3)],
        [batch.conjugate, a, s, pack(33, 3)],
    ]) {
        const actual = await op(l, r);
        assert.ok(actual instanceof Typed);
        assert.equal(actual.length, expected.length);
        actual.forEach((x, k) => {
            const relative = Math.abs(x - expected[k]) / Math.max(1, Math.abs(expected[k]));
            // WebGPU may contract multiply-adds and reassociate dot products.
            assert.ok(relative <= (gpu ? 4e-6 : 0), `${backend} field ${k}, ${x} vs ${expected[k]}`);
            peak = Math.max(peak, relative);
        });
        assert.equal((await op([], [])).length, 0);
        await assert.rejects(op(l.subarray(1), r), RangeError);
        await assert.rejects(op(l, r.subarray(1)), RangeError);
        await assert.rejects(op([NaN, 0, 0, 0, 0, 0], r.subarray(0, r === v ? 2 : 6)), RangeError);
    }
    batch.dispose();
    await assert.rejects(batch.multiplyVector([], []), RangeError);
    console.log(`Mat32 ${backend} ${precision}, ${rows.length} records, max scaled error ${peak}`);
}
for (const precision of ["f64", "f32"]) {
    await replay(await createRectangularBatch(wasm, { precision }), 5);
}
await assert.rejects(createRectangularBatch(wasm, { backend: "webgpu", precision: "f64" }), RangeError);
await assert.rejects(createRectangularBatch(wasm, { precision: "f16" }), RangeError);
const single = await createRectangularBatch(wasm, { precision: "f32" });
await assert.rejects(single.multiplyVector(Array(6).fill(3e38), [2, 2]), RangeError);
await assert.rejects(single.multiplyVector(new Float32Array(6 * 65537), new Float32Array(2 * 65537)), RangeError);

const matrix = await createMatrixBatch(wasm);
const rows = await read("multicore-mixed.csv");
assert.equal(rows.length, 10);
const input = new Float32Array(rows.flatMap(row => row.slice(0, 9)));
const svd = matrix.mixedSvd(input), polar = matrix.mixedPolar(input);
assert.ok(svd instanceof Float32Array && polar instanceof Float32Array);
let peak = 0;
function close(actual, expected, scale) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => {
        const error = Math.abs(v - expected[i]);
        assert.ok(error <= scale * 5e-7, `${v} vs ${expected[i]}, scale ${scale}`);
        if (scale > 0) peak = Math.max(peak, error / scale);
    });
}
for (const [i, row] of rows.entries()) {
    const original = row.slice(0, 9);
    const scale = Math.max(...original.map(Math.abs));
    const f = svd.subarray(21*i, 21*i+21);
    const u = f.subarray(0, 9), d = f.subarray(9, 12), v = f.subarray(12);
    const r = polar.subarray(i*18, i*18+9), s = polar.subarray(i*18+9, i*18+18);
    close(d, row.slice(18, 21), scale);
    if (i < 6) {
        close(u, row.slice(9, 18), 1);
        close(v, row.slice(21, 30), 1);
        close(r, row.slice(30, 39), 1);
        close(s, row.slice(39, 48), scale);
    }
    const ud = Array.from(u, (x, j) => x*d[Math.floor(j / 3)]);
    close(matrix.multiplyTranspose(ud, v), original, scale);
    close(matrix.multiply(r, s), original, scale);
    for (const q of [r, u, v]) close(matrix.determinant(q), [1], 1);
}
console.log(`Mixed SVD and polar, max scaled error ${peak}`);
for (const compute of [matrix.mixedSvd, matrix.mixedPolar]) {
    assert.equal(compute([]).length, 0);
    assert.throws(() => compute([1, 2]), RangeError);
    assert.throws(() => compute(Array(9).fill(Number.MAX_VALUE)), RangeError);
}

if (process.argv[3]) {
    const { create, globals } = await import(process.argv[3]);
    Object.assign(globalThis, globals);
    const gpu = create(["backend=vulkan"]);
    const adapter = await gpu.requestAdapter();
    assert.ok(adapter, "WebGPU Vulkan adapter required");
    console.log(adapter.info?.description, { fallback: adapter.info?.isFallbackAdapter });
    const device = await adapter.requestDevice();
    try {
        await replay(await createRectangularBatch(null, { backend: "webgpu", device }), 5);
        await replay(await createRectangularBatch(null, { backend: "webgpu", device }), 1);
    } finally {
        device.destroy();
    }
}
