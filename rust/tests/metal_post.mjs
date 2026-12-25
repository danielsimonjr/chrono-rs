// Usage: node rust/tests/metal_post.mjs [path/to/chrono_rs.wasm]
// cameraPost of the Metal back-end through Wasm, against metal-post.csv, with the bounds of metal_post.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { scenePost } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const GAMMA = 5.97e-8;
const NOISE = GAMMA + 6.3e-8 + 2 * 2.99e-8;
const rows = (await readFile(new URL("./metal-post.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const image = values => new Float32Array(Array.from({ length: values.length / 3 }, (_, i) =>
    [...values.slice(3 * i, 3 * i + 3), i - 0.5]).flat());
let compared = 0, worst = 0;
for (let k = 0; k < rows.length; k += 2) {
    const [, id, width, height, exposure, vignette, gamma, noise, low, high, ...input] = rows[k];
    const expected = image(rows[k + 1].slice(2));
    // The first case holds the defaults.
    const settings = id === 0 ? {} : { exposure, vignette, gamma, noise, seed: (BigInt(high) << 32n) | BigInt(low) };
    const out = await scenePost(source, { width, height, rgba: image(input), ...settings });
    assert.equal(out.length, expected.length);
    out.forEach((a, i) => {
        const error = Math.abs(a - expected[i]);
        assert.ok(error <= (noise > 0 ? NOISE : GAMMA), `case ${id} value ${i}: ${a} ${expected[i]}`);
        worst = Math.max(worst, error);
    });
    compared++;
}
assert.equal(compared, 9);
const one = { width: 1, height: 1, rgba: [0.5, 0.5, 0.5, 1] };
assert.deepEqual(await scenePost(source, { ...one, noise: 0.1, seed: 7 }), await scenePost(source, { ...one, noise: 0.1, seed: 7n }));
for (const bad of [{ width: 0 }, { width: 2 }, { rgba: [0, NaN, 0, 0] }, { exposure: 0 }, { exposure: NaN }, { exposure: 1e39 },
    { vignette: -0.1 }, { gamma: 0 }, { noise: -1 }, { seed: -1 }, { seed: 0.5 }, { seed: 1n << 64n }, { extra: 1 },
    { width: 2048, height: 1025 }])
    await assert.rejects(scenePost(source, { ...one, ...bad }), RangeError, JSON.stringify(Object.keys(bad)));
// The largest image, 2^21 pixels, stays below 96 MiB of Wasm memory, repeated calls do not grow it, and a refused call
// leaves the input as it is.
{
    const { exports: wasm } = await WebAssembly.instantiate(source);
    const count = 4 * 2 ** 21, sizes = [];
    const put = n => {
        const at = wasm.image_input(true, n) >>> 0;
        assert.ok(at);
        new Float32Array(wasm.memory.buffer, at, n).fill(0.5);
        return at;
    };
    for (let k = 0; k < 3; k++) {
        put(count);
        assert.equal(wasm.camera_scene_post(2048, 1024, 1, 0.5, 2.2, 0.1, k, 0), count);
        sizes.push(wasm.memory.buffer.byteLength);
    }
    assert.ok(sizes[0] < 96 * 2 ** 20 && sizes[2] === sizes[0], `${sizes}`);
    assert.equal(wasm.camera_scene_post(2048, 1025, 1, 0, 2.2, 0, 0, 0), 0);
    const at = put(4);
    assert.equal(wasm.camera_scene_post(1, 1, -1, 0, 2.2, 0, 0, 0), 0);
    assert.deepEqual([...new Float32Array(wasm.memory.buffer, at, 4)], [0.5, 0.5, 0.5, 0.5]);
    console.log(`metal post: ${compared} images, largest error ${worst.toExponential(2)}, ${(sizes[0] / 2 ** 20).toFixed(1)} MiB at 2^21 pixels`);
}
