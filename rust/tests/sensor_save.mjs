// Write the files of the save filters through Wasm and compare them byte for
// byte with the compiled filters, as sensor_save.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { encodeSensorFile } from "../web/chrono.mjs";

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
];
assert.equal(rows.length, 8);
for (const [id, , size, bytes] of rows) {
    assert.equal(files[id].length, Number(size), `case ${id}`);
    assert.equal(hex(files[id]), bytes, `case ${id}`);
}
await assert.rejects(encodeSensorFile(module, "png", new Uint8Array(5), { width: 2, height: 2, channels: 1 }), RangeError);
await assert.rejects(encodeSensorFile(module, "gif", new Uint8Array(4)), RangeError);
await assert.rejects(encodeSensorFile(module, "csv", [[1, 2]], { channels: 3 }), RangeError);
console.log("8 files matched");
