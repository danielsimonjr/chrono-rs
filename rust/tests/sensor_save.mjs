// Write the files of the save filters through Wasm and compare them byte for
// byte with the compiled filters, as sensor_save.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { crc32, inflateSync } from "node:zlib";
import { createFrameFiles, encodeSensorFile } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("sensor-save.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(","));
const pattern = (w, h, n) => {
    const bytes = new Uint8Array(w * h * n);
    for (let y = 0, k = 0; y < h; y++)
        for (let x = 0; x < w; x++)
            for (let c = 0; c < n; c++)
                bytes[k++] = (Math.floor(x / 16) + Math.floor(y / 10)) % 3 === 0 ? 200 + c
                    : (x * 37 + y * 11 + c * 101 + Math.floor(x / 8) * Math.floor(y / 5) * 3) % 256;
    return bytes;
};
// Case 8: hashed bytes; rows from 80 on repeat the rows 78 above.
const hashed = new Uint8Array(104 * 88 * 4);
for (let y = 0, i = 0; y < 88; y++)
    for (let x = 0; x < 104; x++)
        for (let c = 0; c < 4; c++)
            hashed[i++] = Number((BigInt(((y >= 80 ? y - 78 : y) * 104 + x) * 4 + c) * 2654435761n) >> 24n & 255n);
const f = Math.fround;
// The generator negates the integer index, so zero stays positive.
const points = [0, 1, 2, 3, 4, 5].map(i => [f(f(i * f(0.37)) - 1), f(f(i * i) * f(1.5e-3)), f(f(-i) * f(123.456)) + 0, f(i / 7)]);
const radar = [0, 1, 2].map(i => [f(i * 2.5), f(-i * f(1e-4)) + 0, f(1e7 * i), 0.5, -i * 3 + 0, f(i / 3), f(12.75 * i), i + 1]);
const hex = bytes => Array.from(bytes, b => b.toString(16).padStart(2, "0")).join("");
const r8 = await encodeSensorFile(module, "png", pattern(37, 23, 1), { width: 37, height: 23, channels: 1, flip: true });
const files = [
    r8,
    await encodeSensorFile(module, "png", pattern(150, 60, 4), { width: 150, height: 60, flip: true }),
    await encodeSensorFile(module, "png", pattern(9, 7, 4), { width: 9, height: 7, flip: true }),
    await encodeSensorFile(module, "rgba16", new Uint16Array(pattern(5, 3, 8).buffer), { width: 5, height: 3 }),
    await encodeSensorFile(module, "depth", new Float32Array(pattern(7, 4, 4).buffer), { width: 7, height: 4 }),
    await encodeSensorFile(module, "csv", points),
    await encodeSensorFile(module, "csv", radar, { channels: 8 }),
    r8,
    await encodeSensorFile(module, "png", hashed, { width: 104, height: 88, flip: true }),
];
assert.equal(rows.length, 9);
for (const [id, , size, bytes] of rows) {
    assert.equal(files[id].length, Number(size), `case ${id}`);
    assert.equal(hex(files[id]), bytes, `case ${id}`);
}
// A second decoder: the zlib of Node, the CRC of each chunk and the PNG
// row filters undone here give back the pixels, last row first.
const decode = png => {
    const view = new DataView(png.buffer, png.byteOffset, png.byteLength);
    assert.deepEqual([...png.subarray(0, 8)], [137, 80, 78, 71, 13, 10, 26, 10]);
    const chunks = {};
    for (let at = 8; at < png.length;) {
        const size = view.getUint32(at), tag = String.fromCharCode(...png.subarray(at + 4, at + 8));
        assert.equal(crc32(png.subarray(at + 4, at + 8 + size)), view.getUint32(at + 8 + size), tag);
        chunks[tag] = png.subarray(at + 8, at + 8 + size);
        at += 12 + size;
    }
    const header = new DataView(chunks.IHDR.buffer, chunks.IHDR.byteOffset);
    const [w, h, n] = [header.getUint32(0), header.getUint32(4), [1, 0, 3, 1, 2, 0, 4][chunks.IHDR[9]]];
    const raw = inflateSync(chunks.IDAT), stride = w * n, out = new Uint8Array(stride * h);
    for (let y = 0; y < h; y++) {
        const kind = raw[y * (stride + 1)], line = raw.subarray(y * (stride + 1) + 1, (y + 1) * (stride + 1));
        for (let i = 0; i < stride; i++) {
            const a = i >= n ? out[y * stride + i - n] : 0, b = y > 0 ? out[(y - 1) * stride + i] : 0;
            const c = i >= n && y > 0 ? out[(y - 1) * stride + i - n] : 0;
            const p = a + b - c, [pa, pb, pc] = [Math.abs(p - a), Math.abs(p - b), Math.abs(p - c)];
            const predictor = [0, a, b, (a + b) >> 1, pa <= pb && pa <= pc ? a : pb <= pc ? b : c][kind];
            out[y * stride + i] = line[i] + predictor;
        }
    }
    const flipped = new Uint8Array(out.length);
    for (let y = 0; y < h; y++) flipped.set(out.subarray(y * stride, (y + 1) * stride), (h - 1 - y) * stride);
    return flipped;
};
assert.deepEqual(decode(files[0]), pattern(37, 23, 1));
assert.deepEqual(decode(files[1]), pattern(150, 60, 4));
assert.deepEqual(decode(files[2]), pattern(9, 7, 4));
assert.deepEqual(decode(files[8]), hashed);
for (const [w, h, n] of [[1, 1, 1], [1, 1, 3], [300, 2, 2], [693, 8, 1], [97, 101, 4]]) {
    // Random bytes, long runs and a size whose filtered stream is a multiple of 5552.
    const bytes = new Uint8Array(w * h * n);
    let seed = w * 7919 + h;
    bytes.forEach((_, i) => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; bytes[i] = i % 700 < 400 ? 9 : seed >>> 24; });
    const png = await encodeSensorFile(module, "png", bytes, { width: w, height: h, channels: n, flip: true });
    assert.deepEqual(decode(png), bytes, `${w}x${h}x${n}`);
}
await assert.rejects(encodeSensorFile(module, "png", new Uint8Array(5), { width: 2, height: 2, channels: 1 }), RangeError);
await assert.rejects(encodeSensorFile(module, "gif", new Uint8Array(4)), RangeError);
await assert.rejects(encodeSensorFile(module, "csv", [[1, 2]], { channels: 3 }), RangeError);
// The limits of one call: 4 MiB of image in at most 2^20 rows of a PNG file, and 2^20 CSV values.
// Repeated calls with the largest accepted images of each shape stay below 96 MiB of Wasm memory.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const save = (bytes, ...args) => {
        const at = wasm.input_buffer(bytes.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
        return wasm.sensor_save(...args);
    };
    let seed = 1;
    const image = new Uint8Array(2 ** 22).map(() => (seed = (Math.imul(seed, 1103515245) + 12345) >>> 0) >>> 24);
    const memory = () => assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
    // A filter byte starts each row, so a tall image has twice its size of filtered data.
    for (let k = 0; k < 6; k++) {
        for (const [w, h, c] of [[1024, 1024, 4], [4, 2 ** 20, 1], [1, 2 ** 20, 4], [2 ** 22, 1, 1]]) {
            assert.ok(save(image, 0, w, h, c, k % 2 === 1) > 2 ** 22);
            memory();
        }
        assert.equal(save(image, 1, 1024, 512, 4, false), 2 ** 22 + 8);
        assert.equal(save(image, 2, 1024, 1024, 1, false), 2 ** 22 + 8);
        memory();
    }
    const larger = new Uint8Array(2 ** 22 + 4);
    assert.equal(save(larger, 0, 2 ** 20 + 1, 1, 4, false), -1);
    assert.equal(save(larger, 1, 2 ** 19 + 1, 1, 4, false), -1);
    assert.equal(save(larger, 2, 2 ** 20 + 1, 1, 1, false), -1);
    assert.equal(save(image.subarray(0, 2 ** 20 + 1), 0, 1, 2 ** 20 + 1, 1, false), -1);
    // The widest values of the CSV text.
    const at = wasm.mesh_values(2 ** 20) >>> 0;
    const values = new Float64Array(wasm.memory.buffer, at, 2 ** 20).fill(-1.23457e-30);
    assert.equal(values.length, 2 ** 20);
    assert.ok(wasm.sensor_save(3, 0, 0, 4, false) >= 13 * 2 ** 20);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
    wasm.mesh_values(2 ** 20 + 4);
    assert.equal(wasm.sensor_save(3, 0, 0, 4, false), -1);
}
const csvRows = Array.from({ length: 2 ** 18 }, (_, i) => [i, -i, 0.5, 1]);
assert.ok((await encodeSensorFile(module, "csv", csvRows)).length > 2 ** 20);
await assert.rejects(encodeSensorFile(module, "csv", [...csvRows, [0, 0, 0, 0]]), RangeError);
await assert.rejects(encodeSensorFile(module, "png", new Uint8Array(2 ** 22 + 4), { width: 2 ** 20 + 1, height: 1, channels: 4 }), RangeError);
await assert.rejects(encodeSensorFile(module, "png", new Uint8Array(2 ** 20 + 1), { width: 1, height: 2 ** 20 + 1, channels: 1 }), RangeError);
// sensor-save-paths.csv, as frame_files_match_cpp.
const paths = (await readFile(new URL("sensor-save-paths.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(paths.length, 11);
for (const line of paths) {
    const [kind, path, later, ...names] = line.split(",");
    const files = await createFrameFiles(module, path, { prefix: kind === "1" });
    names.forEach((name, frame) => {
        if (frame === 1 && later !== "-") files.changeDataPath(later, { compiledQuirks: true });
        assert.equal(files.next(kind === "1" ? "csv" : "png"), name, line);
    });
}
{
    const files = await createFrameFiles(module, "a");
    assert.equal(files.next("png"), "a/frame_0.png");
    files.changeDataPath("new");
    for (const refused of [() => files.changeDataPath("a\0"), () => files.changeDataPath("a".repeat(4097)), () => files.next("jpg"),
        () => files.changeDataPath(1)]) assert.throws(refused, RangeError);
    assert.equal(files.next("bin"), "new/frame_1.bin");
    files.changeDataPath("a".repeat(4096));
    assert.equal(files.next("csv").length, 4097 + "frame_2.csv".length);
    await assert.rejects(createFrameFiles(module, "a\0"), RangeError);
}
console.log("9 files matched; 9 images decoded by node:zlib");
