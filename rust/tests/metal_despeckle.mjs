// Usage: node rust/tests/metal_despeckle.mjs [path/to/chrono_rs.wasm]
// denoiseMain of the Metal back-end through Wasm, against metal-despeckle.csv (see metal_despeckle.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { despeckleImage } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// f32 +, -, *, /, min and max in the order of the kernel: the same values bit for bit.
const tolerance = 0;
const rows = (await readFile(new URL("./metal-despeckle.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
let compared = 0;
for (let k = 0; k < rows.length; k += 2) {
    const [, id, width, height, ...input] = rows[k];
    const expected = rows[k + 1].slice(2);
    const out = await despeckleImage(source, { width, height, rgba: new Float32Array(input), compiledQuirks: true });
    out.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) <= tolerance, `case ${id} value ${i}: ${a} ${expected[i]}`));
    compared++;
}
assert.equal(compared, 6);
// The documented clamp removes a speckle of a flat field; the compiled kernel keeps it.
const flat = new Float32Array(4 * 25).fill(0.3);
for (let i = 3; i < flat.length; i += 4) flat[i] = 1;
flat[4 * 12] = 8;
const documented = await despeckleImage(source, { width: 5, height: 5, rgba: flat });
const compiled = await despeckleImage(source, { width: 5, height: 5, rgba: flat, compiledQuirks: true });
assert.equal(documented[48], Math.fround(0.3));
assert.equal(compiled[48], 8);
assert.ok(documented.every((v, i) => v === compiled[i] || i === 48));
for (const bad of [{ width: 0, height: 1, rgba: [] }, { width: 2, height: 1, rgba: [0, 0, 0, 0] },
    { width: 1, height: 1, rgba: [0, NaN, 0, 0] }, { width: 1, height: 1, rgba: [0, 0, 0, 0], extra: 1 },
    { width: 2048, height: 1025, rgba: new Float32Array(4) }])
    await assert.rejects(despeckleImage(source, bad), RangeError, JSON.stringify(Object.keys(bad)));
console.log(`metal despeckle: ${compared} images`);
// The largest image, 2^21 pixels, stays below 96 MiB of Wasm memory, and repeated calls on one instance do not grow it.
{
    const { exports: wasm } = await WebAssembly.instantiate(source);
    const big = new Float32Array(4 * 2 ** 21).map((_, i) => (i * 7919 % 1000) / 1000);
    const sizes = [];
    for (let k = 0; k < 3; k++) {
        const at = wasm.image_input(true, big.length) >>> 0;
        assert.ok(at);
        new Float32Array(wasm.memory.buffer, at, big.length).set(big);
        assert.equal(wasm.camera_despeckle(2048, 1024, k === 1), big.length);
        sizes.push(wasm.memory.buffer.byteLength);
    }
    assert.ok(sizes[0] < 96 * 2 ** 20 && sizes[2] === sizes[0], `${sizes}`);
    assert.equal(wasm.camera_despeckle(2048, 1025, false), 0);
    console.log(`metal despeckle: ${(sizes[0] / 2 ** 20).toFixed(1)} MiB at 2^21 pixels`);
}
