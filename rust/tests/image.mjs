// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, createSystem } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(source);
const image = await createImageFilters(module);
const scene = await createSystem(module);
const bytes = (...values) => new Uint8Array(values);
const floats = (...values) => new Float32Array(values);

// The central ray hits the front face at x=4. Both neighboring rays miss.
scene.addBody({ fixed: true, position: [4.5, 0, 0], box: [1, 1, 1] });
const optics = { width: 3, height: 1, maxDepth: 8 };
const color = scene.colorCamera({ ...optics, colors: [[15, 75, 240]], ambient: 1, background: [4, 5, 7] });
const depth = scene.depthCamera(optics).data;
const normals = scene.normalCamera(optics).data;
assert(color instanceof Uint8Array && depth instanceof Float64Array && normals instanceof Float64Array);
const gray = image.grayscale(color);
const rgb = image.rgbFloat(color);
assert.deepEqual(gray, bytes(5, 110, 5));
assert.deepEqual(rgb, floats(4, 5, 7, 15, 75, 240, 4, 5, 7));
assert.deepEqual(image.normalRgba(normals), bytes(127, 127, 127, 255, 0, 127, 127, 255, 127, 127, 127, 255));
assert.deepEqual(image.depthRgba(depth), bytes(255, 255, 255, 255, 0, 0, 0, 255, 255, 255, 255, 255));
assert.deepEqual(image.depthRgba(depth.subarray(1, 2)), bytes(0, 0, 0, 255));
assert.deepEqual(image.depthRgba(floats(-1, 4, 9), [2, 6]), bytes(0, 0, 0, 255, 127, 127, 127, 255, 255, 255, 255, 255));
assert.deepEqual(image.normalRgba(floats(2, -2, 0.5)), bytes(255, 0, 191, 255));
assert.deepEqual(image.rgba8(floats(-1, 0.5, 2, 0.8)), bytes(0, 127, 255, 204));
assert.deepEqual(image.normalize(depth, -2, 0.5), floats(3, 1, 3));
assert.deepEqual(depth, new Float64Array([8, 4, 8]));

// Exercise a clamped view with a byte offset, all channel levels and both layouts.
const levels = Uint8ClampedArray.from({ length: 258 }, (_, i) => i - 1).subarray(1, 257);
const hwc = Float32Array.from(levels, x => x / 127.5 - 1);
const chw = Float32Array.from(hwc, (_, i) => hwc[(i % 64) * 4 + Math.floor(i / 64)]);
assert.deepEqual(image.rgbaTensor(levels), hwc);
for (const [layout, expected] of [["hwc", hwc], ["chw", chw]]) {
    const tensor = image.rgbaTensor(levels, layout);
    assert.deepEqual(tensor, expected);
    assert.deepEqual(image.tensorRgba(tensor, layout), new Uint8Array(levels));
}
assert.deepEqual(image.tensorRgba(floats(-2, 0, 0.5, 2)), bytes(0, 127, 191, 255));

// Byte downsampling includes a one-pixel halo. Float blocks are disjoint.
const row = [0, 0, 0, 1, 40, 20, 12, 2, 80, 20, 12, 3, 240, 0, 0, 4];
assert.deepEqual(image.downsampleRgba(bytes(...row, ...row), 4, 2, 2), bytes(30, 10, 6, 255, 150, 10, 6, 255));
assert.deepEqual(image.downsampleFloat(floats(...row, ...row), 4, 2, 4, 2), floats(20, 10, 6, 1.5, 160, 10, 6, 3.5));
assert.deepEqual(image.downsampleFloat(depth, 3, 1, 1, 1), floats(8, 4, 8));
const impulse = new Uint8Array(36);
impulse[16] = impulse[19] = 255;
const blurred = [12, 43, 6, 43, 158, 21, 6, 21, 3].flatMap(x => [x, 0, 0, x]);
assert.deepEqual(image.gaussianRgba(impulse, 3, 3, 2), new Uint8Array(blurred));
assert.deepEqual(image.gaussianRgba(color, 3, 1, 1), color);
assert.deepEqual(image.gaussianRgba(color.subarray(4, 8), 1, 1, 16), color.subarray(4, 8));

const original = bytes(0, 96, 128, 0, 88, 224, 255, 73);
for (const [noise, a, b, expected] of [
    [image.gaussianNoise, 0.0625, 0.125, bytes(0, 62, 173, 0, 97, 252, 248, 73)],
    [image.pixelNoise, 0.04, 0, bytes(0, 47, 161, 0, 82, 241, 219, 73)],
]) {
    const input = original.slice();
    const sample = noise(input, a, b, 42);
    assert.notDeepEqual(noise(input, a, b, 43), sample);
    assert.deepEqual(noise(input, a, b, 42), sample);
    assert.deepEqual(sample, expected);
    assert.deepEqual(noise(input, 0, 0, 0xffffffff), original);
    assert.deepEqual(input, original);
}

// Reject malformed views, bad dimensions and values that overflow f32 in Wasm.
for (const invalid of [
    () => image.grayscale([0, 0, 0, 255]),
    () => image.grayscale(new Uint8Array()),
    () => image.rgbFloat(new Uint8Array(4 * (2 ** 21 + 1))),
    () => image.rgbaTensor(original.subarray(1)),
    () => image.rgbaTensor(original, "xy"),
    () => image.tensorRgba(floats(1, 2, 3)),
    () => image.tensorRgba(floats(0, 0, 0, NaN)),
    () => image.rgba8(original),
    () => image.rgba8(new Float64Array([0, 1, 2, Number.MAX_VALUE])),
    () => image.normalRgba(floats(1, 0)),
    () => image.depthRgba(floats(Infinity)),
    () => image.depthRgba(depth, [4, 4]),
    () => image.depthRgba(depth, [1, 0]),
    () => image.normalize(floats(1, 3e38), 0, 2),
    () => image.normalize(depth, NaN, 1),
    () => image.downsampleFloat(floats(3e38, 3e38, 0, 0), 2, 2, 1, 2),
    () => image.downsampleFloat(new Float32Array(5), 1, 1, 5, 1),
    () => image.downsampleRgba(color, 3, 1, 2),
    () => image.downsampleRgba(color, 3, 2, 1),
    () => image.downsampleRgba(color, 2 ** 32 + 3, 1, 1),
    () => image.gaussianRgba(color, 3, 1, 17),
    () => image.gaussianRgba(color, 3, 1, 1.5),
    () => image.gaussianNoise(color, 0, -1, 42),
    () => image.gaussianNoise(color, 0, 0.1, 2 ** 32),
    () => image.pixelNoise(color, -1, 1, 0),
    () => image.pixelNoise(color, 3e38, 3e38, 0),
]) assert.throws(invalid, RangeError, invalid.toString());

// Output arrays remain independent of later buffer reuse, memory growth and scene resets.
scene.reset();
image.normalize(new Float32Array(1 << 20), 1, 2);
assert.deepEqual(gray, bytes(5, 110, 5));
assert.deepEqual(rgb, floats(4, 5, 7, 15, 75, 240, 4, 5, 7));
assert.deepEqual(image.grayscale(color), gray);
assert.deepEqual((await createImageFilters(source)).grayscale(color), gray);
