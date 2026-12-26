// Replay sensor-cuda.csv through Wasm: the CUDA filters of the lidar, the radar and the camera, with the bounds of
// sensor_cuda.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const filters = await createImageFilters(module);
const csv = await readFile(new URL("sensor-cuda.csv", import.meta.url), "utf8");
const counts = new Array(25).fill(0);
let worst = 0;
// The kernel rounds the cosine of the azimuth of a noisy point, see azimuth_error of sensor_cuda.rs.
function azimuthError([x, y, z]) {
    const range = Math.hypot(x, y, z) + 1e-6;
    const cosine = x / (range * Math.cos(Math.asin(z / range))), d = 4 / 2 ** 24;
    const acos = v => Math.acos(Math.min(1, Math.max(-1, v)));
    return range * Math.max(acos(cosine - d) - acos(cosine), acos(cosine) - acos(cosine + d));
}
for (const line of csv.trim().split("\n")) {
    const v = line.split(",").map(Number);
    const [op, w, h, a, b, c, d, , seed, n] = v;
    const input = v.slice(10, 10 + n), expected = v.slice(10 + n);
    const floats = Float32Array.from(input), bytes = Uint8Array.from(input);
    const reduced = mode => filters.reduceReturns(floats, w, h, { radius: a, mode });
    const cloud = dual => filters.cloudFromReturns(floats, w, h,
        { hFov: a, maxElevation: b, minElevation: c, dual, compact: false });
    const result = [
        () => filters.grayscale(bytes),
        () => filters.clipReturns(floats, { threshold: a, defaultRange: b }),
        () => reduced("mean"),
        () => reduced("strongest"),
        () => reduced("first"),
        () => reduced("dual"),
        () => cloud(false),
        () => cloud(true),
        () => filters.radarPoints(floats, { compact: false }),
        () => filters.cloudNoise(floats, { range: a, vertical: b, horizontal: c, intensity: d, seed }).points,
        () => filters.gaussianNoise(bytes, a, b, seed),
        () => filters.pixelNoise(bytes, a, b, seed),
        () => filters.rgbFloat(bytes),
        () => filters.rgbaTensor(bytes),
        () => filters.tensorRgba(floats),
        () => filters.rgbaTensor(bytes, "chw"),
        () => filters.tensorRgba(floats, "chw"),
        () => filters.normalize(floats, a, b),
        () => filters.gaussianRgba(bytes, w, h, a, { compiledQuirks: true }),
        () => filters.downsampleRgba(bytes, w, h, a),
        () => filters.downsampleFloat(floats, w, h, b, a),
        () => filters.downsample16(Uint16Array.from(input), w, h, b, a),
        () => filters.rgba8(floats),
        () => filters.exposureCorrect(bytes, { a0: 0, a1: b, a2: a, b0: 0, b1: d, b2: c, time: 1, compiledQuirks: true }),
        () => filters.downsampleGray(bytes, w, h, a),
    ][op]();
    assert.equal(result.length, expected.length);
    if (op >= 2 && op <= 9) {
        const scale = expected.reduce((m, e) => Math.abs(e) < 1e9 ? Math.max(m, Math.abs(e)) : m, 1);
        expected.forEach((e, i) => {
            const size = e >= 1e9 ? e : scale, error = Math.abs(result[i] - e);
            const sum = v => v.slice(i - i % 4, i - i % 4 + 3).reduce((s, x) => s + Math.abs(x), 0);
            const bound = op === 9 && i % 4 < 3
                ? 1e-6 * (sum(input) + sum(expected)) + azimuthError(floats.subarray(i - i % 4)) : 1e-6 * size;
            assert.ok(error <= bound, `op ${op} ${i}: ${error}`);
            worst = Math.max(worst, error / size);
        });
    } else {
        assert.deepEqual(Array.from(result), Array.from(Float32Array.from(expected)), `op ${op}`);
    }
    counts[op]++;
}
assert.deepEqual(counts, [4, 9, 13, 13, 13, 13, 9, 3, 9, 27, 12, 12, 3, 3, 3, 3, 3, 3, 12, 6, 18, 18, 3, 4, 6]);

// The other back-ends, the points that the filters keep, and the seed that continues the noise.
const f32 = (...v) => Float32Array.from(v);
assert.deepEqual(filters.reduceReturns(f32(0, 0), 1, 1, { mode: "first" }), f32(1e10, 0));
assert.deepEqual(filters.reduceReturns(f32(0, 0), 1, 1, { mode: "first", formulas: "cpu" }), f32(0, 0));
assert.deepEqual(filters.reduceReturns(f32(0, 0.5), 1, 1, { mode: "dual" }), f32(0, 0.5, 0, 0.5));
const line = { hFov: 0, maxElevation: 0, minElevation: 0 };
assert.deepEqual(filters.cloudFromReturns(f32(1, 0.5, 2, 0, 3, 1), 3, 1, line), f32(1, 0, 0, 0.5, 3, 0, 0, 1));
assert.equal(filters.cloudFromReturns(f32(1, 0), 1, 1, line).length, 0);
assert.deepEqual(filters.radarPoints(f32(2, 0, 0, 1, 2, 3, 0, 4, 2, 0, 0, 1, 2, 3, 0.5, 5)), f32(2, 0, 0, 1, 2, 3, 0.5, 5));
const deviations = { range: 0.1, horizontal: 0.01, vertical: 0.02, intensity: 0.1 };
const points = f32(1, 2, 0.5, 0.7, -3, 1, 0.2, 0.9);
const whole = filters.cloudNoise(points, { ...deviations, seed: 5 });
const first = filters.cloudNoise(points.subarray(0, 4), { ...deviations, seed: 5 });
const second = filters.cloudNoise(points.subarray(4), { ...deviations, seed: first.nextSeed });
assert.deepEqual([...first.points, ...second.points], [...whole.points]);
assert.equal(second.nextSeed, whole.nextSeed);

// The 32-bit sum of the kernel wraps around from the factor 257 on.
const white = (n, options) => [...filters.downsample16(new Uint16Array(n * n).fill(65535), n, n, 1, n, options)];
assert.deepEqual([white(256, { compiledQuirks: true }), white(257, { compiledQuirks: true }), white(257)], [[65535], [508], [65535]]);

for (const call of [
    () => filters.reduceReturns(f32(1, 1), 1, 1, { radius: 0 }),
    () => filters.reduceReturns(f32(1, 1), 1, 1, { mode: "median" }),
    () => filters.reduceReturns(f32(1, 1), 2, 1),
    () => filters.reduceReturns(f32(-1, 1), 1, 1),
    () => filters.reduceReturns([1, 1], 1, 1),
    () => filters.clipReturns(f32(1, 1), { threshold: NaN }),
    () => filters.clipReturns(f32(1, 1, 1)),
    () => filters.cloudFromReturns(f32(1, 1), 1, 1, {}),
    () => filters.cloudFromReturns(f32(1, 1), 1, 1, { ...line, minElevation: 1 }),
    () => filters.cloudNoise(points, { range: -1 }),
    () => filters.cloudNoise(points, { seed: -1 }),
    () => filters.cloudNoise(points, { mean: 1 }),
    () => filters.radarPoints(f32(1, 2)),
    () => filters.radarPoints(new Float32Array(8), { compact: 1 }),
    () => filters.downsample16(new Uint16Array(4), 2, 2, 1, 3),
    () => filters.downsample16(new Uint8Array(4), 2, 2, 1, 1),
    () => filters.downsample16(new Uint16Array(4), 2, 2, 1, 1, { compiledQuirks: 1 }),
    () => filters.gaussianRgba(new Uint8Array(16), 2, 2, 3, { compiledQuirks: true }),
]) assert.throws(call, RangeError);

// The raw export: a rejected call leaves its input, the largest scan fits below 96 MiB and one ray more is rejected.
const { exports: wasm } = await WebAssembly.instantiate(module);
const put = (length, value) => {
    const at = wasm.image_input(true, length) >>> 0;
    assert.ok(at);
    new Float32Array(wasm.memory.buffer, at, length).fill(value);
};
const scan = (op, w, h, radius, a, b, c) => wasm.image_scan(op, w, h, radius, a, b, c, 0, 1, false, false);
put(4, 0.5);
for (const args of [[0, 3, 1, 1, 0, 0, 0], [10, 2, 1, 1, 0, 0, 0], [6, 2, 1, 1, 7, 0, 0], [5, 0, 0, 0, NaN, 0, 0],
    [8, 0, 0, 0, -1, 0, 0], [9, 0, 0, 0, 0, 0, 0], [4, 2, 1, 0xffffffff, 0, 0, 0], [0, 0xffffffff, 2, 1, 0, 0, 0]]) {
    assert.equal(scan(...args), -1, String(args));
    assert.deepEqual([...new Float32Array(wasm.memory.buffer, wasm.image_output(true) >>> 0, 4)], [0.5, 0.5, 0.5, 0.5]);
}
const most = 1 << 21;
for (const [op, length, a] of [[4, 2 * most, 0], [6, 2 * most, 1], [8, 4 * most, 0], [9, 4 * most, 0]]) {
    put(length, 0.5);
    assert.ok(scan(op, most, 1, 1, a, 0, 0) > 0, `op ${op}`);
    if (op < 8) {
        put(length + 2, 0.5);
        assert.equal(scan(op, most + 1, 1, 1, a, 0, 0), -1);
    }
}
assert.equal(wasm.image_input(true, 4 * most + 1), 0);
const peak = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(peak < 96, `${peak} MiB`);
console.log(`sensor_cuda.mjs: ${counts.reduce((s, n) => s + n)} filters, error ${worst.toExponential(2)}, ${peak} MiB`);
