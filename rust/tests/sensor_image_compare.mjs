// Replay of ChSensorImageCompare.h through Wasm, from the table of
// src/tests/rust/sensor-image-compare.sh. Tolerance 1e-12 absolute on the
// statistics, as in sensor_image_compare.rs; bytes and report text exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("sensor-image-compare.csv", import.meta.url), "utf8")).trim().split("\n");
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const filters = await createImageFilters(source);
const TOLERANCE = 1e-12;
const GAINS = [1, 2.5, -1, 0.3];

// Image() of the generator.
function image(kind, w, h) {
    const out = new Uint8Array(4 * w * h);
    for (let i = 0; i < w * h; i++) {
        for (let c = 0; c < 4; c++) {
            out[4 * i + c] = kind === 0 ? (i * 37 + c * 11) % 256
                : kind === 1 ? (i * 37 + c * 11 + (i % 3) * (c + 1)) % 256
                : kind === 2 ? ((i + c) % 2 === 0 ? 255 : 0)
                : c === 3 ? 7 : (i * 101 + c * 53) % 256;
        }
    }
    return out;
}
const CASES = [[1, [3, 2], 0, [3, 2], 2], [0, [4, 3], 0, [4, 3], 2], [2, [5, 1], 3, [5, 1], 0],
    [3, [7, 9], 1, [7, 9], 200], [0, [3, 2], 0, [2, 3], 2], [0, [0, 5], 0, [0, 5], 2]];

let checked = 0;
for (const [k, [ka, sa, kb, sb, threshold]] of CASES.entries()) {
    const [a, b] = [image(ka, ...sa), image(kb, ...sb)];
    const header = lines.find(l => l.startsWith(`0,${k},`)).split(",").map(Number);
    const report = lines.filter(l => l.startsWith(`2,${k},`))
        .map(l => String.fromCharCode(...l.split(",").slice(3).map(Number)));
    const label = k % 2 ? "case" : "";
    if (!header[2]) {
        // Sizes that disagree or a zero width: the C++ result is not valid. One
        // size serves both images here, so case 4 shows as a byte count that
        // disagrees with it.
        const other = sa[0] === sb[0] ? b : b.subarray(4);
        assert.throws(() => filters.compare(a, other, ...sa, { threshold }), RangeError);
        assert.throws(() => filters.absDiff(a, other, ...sa), RangeError);
        continue;
    }
    const r = filters.compare(a, b, ...sa, { threshold, label });
    // The valid flag, width, height and threshold of the C++ object.
    assert.deepEqual([1, r.width, r.height, r.threshold], header.slice(2, 6), `case ${k}`);
    const values = [...r.rmse, ...r.mae, ...r.maxAbs, ...r.bias, r.rmseRgb, r.maeRgb, r.maxAbsRgb, r.biasRgb,
        r.psnrRgb, r.fracOverThreshold];
    values.forEach((v, i) => {
        const e = header[6 + i] === -1 && i === 20 ? Infinity : header[6 + i];
        assert.ok(v === e || Math.abs(v - e) <= TOLERANCE, `case ${k} value ${i}: ${v} vs ${e}`);
    });
    assert.deepEqual(r.report.trimEnd().split("\n"), report);
    for (const [g, gain] of GAINS.entries()) {
        const row = lines.find(l => l.startsWith(`1,${k},${g},`)).split(",").map(Number);
        assert.deepEqual([...filters.absDiff(a, b, ...sa, { gain })], row.slice(4), `case ${k} gain ${g}`);
        checked++;
    }
}
assert.equal(checked, 16);
const a = image(0, 3, 2);
for (const call of [() => filters.compare(a, a, 2, 2), () => filters.compare(a, a.subarray(4), 3, 2),
    () => filters.compare(a, a, 3, 2, { threshold: -1 }), () => filters.compare(a, a, 3, 2, { label: "x".repeat(4097) }),
    () => filters.absDiff(a, a, 3, 2, { gain: NaN }), () => filters.absDiff(a, [...a], 3, 2)]) {
    assert.throws(call, RangeError);
}
// The largest accepted pair: two images of 2^20 pixels, 8 MiB of input.
const big = new Uint8Array(4 << 20);
assert.equal(filters.compare(big, big, 1024, 1024).psnrRgb, Infinity);
const over = new Uint8Array(4 * 1025 * 1024);
assert.throws(() => filters.compare(over, over, 1025, 1024), RangeError);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`${checked} difference images, ${CASES.length} cases`);
