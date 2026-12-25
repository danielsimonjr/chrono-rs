// Replay sensor-image-ops.csv through Wasm: the conversions of ChFilterImageOps and the images of ChFilterVisualize,
// with the exact comparisons of sensor_image_ops.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, drawSensorImage } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-image-ops.csv", import.meta.url), "utf8");
const filters = await createImageFilters(module);
const number = text => text === "nan" || text === "-nan" ? NaN : text === "inf" ? Infinity : text === "-inf" ? -Infinity : Number(text);
const kinds = { 0: "R8", 1: "RGBA8", 2: "RGBA16", 3: "RGBDHalf4", 5: "Semantic", 6: "Depth", 8: "Normal", 9: "DI", 11: "Radar" };
let width, height, floats, bytes, depth, normal, rows = 0;
const pick = (...channels) => Float32Array.from({ length: channels.length * width * height },
    (_, i) => floats[4 * Math.floor(i / channels.length) + channels[i % channels.length]]);
for (const line of csv.trim().split("\n")) {
    const r = line.split(",").map(number);
    if (r[0] === 0) {
        [width, height] = r.slice(2, 4);
        floats = Float32Array.from(r.slice(4));
        depth = pick(3);
        normal = pick(0, 1, 2);
    } else if (r[0] === 1) {
        bytes = Uint8Array.from(r.slice(4));
    } else if (r[0] === 2) {
        const [cpu, op, a, b] = r.slice(2, 6);
        const options = { formulas: cpu ? "cpu" : "cuda" };
        const gray = bytes.subarray(0, width * height);
        const result = [
            () => filters.rgba8(floats, options),
            () => filters.rgba16(floats, options),
            () => filters.rgbdImage(floats),
            () => filters.depthGray(floats, { ...options, compiledQuirks: a === 1 }),
            () => filters.depthRgba(depth, undefined, options),
            () => filters.normalRgba(normal, options),
            () => filters.resize(bytes, width, height, 4, [a, b]),
            () => filters.resize(gray, width, height, 1, [a, b]),
            () => cpu ? filters.decimate(bytes, width, height, 4, a) : filters.downsampleRgba(bytes, width, height, a),
            () => filters.decimate(gray, width, height, 1, a),
        ][op]();
        assert.deepEqual(Array.from(result), Array.from(op === 2 ? Float32Array.from(r.slice(6)) : r.slice(6)), line);
        rows++;
    } else {
        const buffer = kinds[r[2]];
        const raw = v => new Uint8Array(v.buffer);
        const data = { R8: () => bytes.subarray(0, width * height), RGBA8: () => bytes,
            RGBA16: () => raw(Uint16Array.from(bytes, (v, i) => 256 * v + bytes[bytes.length - 1 - i])), RGBDHalf4: () => floats, Semantic: () => bytes,
            Depth: () => depth, Normal: () => normal, DI: () => raw(pick(0, 1)), Radar: () => {
                const v = new Float32Array(8 * width * height);
                for (let i = 0; i < width * height; i++) [v[8 * i], v[8 * i + 6]] = [floats[4 * i], floats[4 * i + 2]];
                return raw(v);
            } }[buffer]();
        const expected = r.slice(3);
        assert.deepEqual(Array.from(filters.view(buffer, { width, height, data })), expected, line);
        // The bytes of a sensor buffer give the same image as its floats.
        if (buffer === "Depth" || buffer === "Normal") {
            assert.deepEqual(Array.from(filters.view(buffer, { width, height, data: raw(data) })), expected, line);
        }
        rows++;
    }
}
assert.equal(rows, 279);

// Half floats, 16-bit color and the strongest echoes of a dual scan.
const raw = v => new Uint8Array(v.buffer);
assert.deepEqual(Array.from(filters.view("RGBDHalf4", { width: 1, height: 1, data: raw(Uint16Array.of(0x3c00, 0x3800, 0xbc00, 0x4900)) })),
    [255, 128, 0, 255]);
assert.deepEqual(Array.from(filters.view("RGBA16", { width: 1, height: 1, data: raw(Uint16Array.of(0, 128, 32768, 65535)) })),
    [0, 0, 128, 255]);
assert.deepEqual(Array.from(filters.view("DI", { width: 2, height: 1, dual: true, data: raw(Float32Array.of(2, 1, 1, 0.5, 4, 0, 8, 1)) })),
    [128, 255, 0, 255, 0, 0, 0, 255]);
const one = { width: 1, height: 1, data: new Uint8Array(4) };
for (const bad of [() => filters.view("XYZI", { ...one, data: new Uint8Array(16) }), () => filters.view("Gyro", one),
    () => filters.view("RGBA8", { ...one, width: 2 }), () => filters.view("RGBA8", { ...one, width: 0 }),
    () => filters.view("Semantic", { ...one, data: new Float32Array(1) }), () => filters.view("Depth", { ...one, width: 2, data: new Float32Array(1) }),
    () => filters.view("RGBA8", { ...one, dual: true }), () => filters.resize(bytes, width, height, 4, [0, 1]),
    () => filters.resize(bytes, width, height, 4, [2 ** 21, 2]), () => filters.decimate(bytes, width, height, 4, 0),
    () => filters.decimate(bytes, width, height, 5, 1), () => filters.rgba8(Float32Array.of(NaN, 0, 0, 0)),
    () => filters.rgba8(floats, { formulas: "metal" }), () => filters.depthRgba(depth, [0, 1], { formulas: "cpu" }),
    () => filters.rgbdImage(new Float32Array(3))]) assert.throws(bad, RangeError, `${bad}`);

// The canvas of drawSensorImage: the first row at the bottom, the size of the image, no interpolation.
let put;
globalThis.ImageData ??= class { constructor(data, w, h) { Object.assign(this, { data, width: w, height: h }); } };
const canvas = { style: {}, getContext: type => type === "2d" && { putImageData: (...args) => { put = args; } } };
drawSensorImage(canvas, Uint8Array.from({ length: 16 }, (_, i) => i), 1, 4);
assert.deepEqual([canvas.width, canvas.height, canvas.style.imageRendering, put[1], put[2]], [1, 4, "pixelated", 0, 0]);
assert.deepEqual(Array.from(put[0].data), [12, 13, 14, 15, 8, 9, 10, 11, 4, 5, 6, 7, 0, 1, 2, 3]);
assert.throws(() => drawSensorImage(canvas, new Uint8Array(4), 2, 1), RangeError);
console.log(`sensor_image_ops.mjs: ${rows} images`);
