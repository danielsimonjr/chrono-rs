// The Wasm host half of the SCM contact kernel (rust/src/soil/device.rs): packing, the CPU batch
// form, the readback check, the hit limit, rejections and the memory of the largest batch.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSoilNode } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const host = await createSoilNode(module);
const hit = { sinkage: 0.01, normalSpeed: -0.1, slipSpeed: 0.2, patchArea: 0.04, patchPerimeter: 0.8 };
const setup = host.gpuPack(1e-3, [hit, { ...hit, plasticSinkage: 0.02 }]);
assert.equal(setup.count, 2);
assert.deepEqual(Array.from(setup.parameters.slice(6, 10)), [5e7, 0, Math.fround(1e-3), 2]);
assert.equal(setup.hits.length, 16);
const [loaded, separated] = host.stepMany(1e-3, [hit, { ...hit, plasticSinkage: 0.02 }]);
// The batch leaves the node of step() alone: its first step equals the first batch result.
assert.deepEqual(host.step(1e-3, hit), loaded);
assert.equal(separated.pressure, 0);
assert.equal(separated.plasticSinkage, 0.02);
// A readback marks the second hit separated: it keeps its history.
const readback = new Float32Array(16);
readback.set([1, 2, 3, 4, 5, 6, 7, 1]);
const out = host.gpuUnpack(readback, [hit, { ...hit, plasticSinkage: 0.02 }]);
assert.equal(out[0].shearDisplacement, 7);
assert.equal(out[1].plasticSinkage, 0.02);
// Rejections: what step() rejects, f32 range, counts, short or non-finite readbacks.
for (const bad of [[0, [hit]], [1e-3, []], [1e-3, [{ ...hit, sinkage: 1e300 }]], [1e-3, [{ ...hit, patchArea: -1 }]],
    [1e-3, [{ ...hit, yieldPressure: -1 }]], [1e-3, "hits"]])
    assert.throws(() => host.gpuPack(...bad), RangeError);
assert.throws(() => host.gpuUnpack(readback.subarray(0, 8), [hit, hit]), RangeError);
assert.throws(() => host.gpuUnpack(Float32Array.from(readback, (v, i) => i === 2 ? NaN : v), [hit, hit]), RangeError);
// The largest batch, 262,144 hits, and one above it.
const many = Array(2 ** 18).fill(hit);
assert.equal(host.gpuPack(1e-3, many).count, 2 ** 18);
assert.equal(host.stepMany(1e-3, many).length, 2 ** 18);
assert.throws(() => host.gpuPack(1e-3, [...many, hit]), RangeError);
assert.throws(() => host.stepMany(1e-3, [...many, hit]), RangeError);
// The same batch through the raw exports keeps the Wasm memory below 96 MiB.
const w = new WebAssembly.Instance(module, {}).exports;
const block = n => {
    const offset = w.mesh_values(9 + 8 * n) >>> 0;
    const values = new Float64Array(w.memory.buffer, offset, 9 + 8 * n);
    values.set([2e6, 0, 1.1, 50, 20, 0.01, 5e7, 0, 1e-3]);
    for (let i = 0; i < n; i++) values.set([0.01, -0.1, 0.2, 0.04, 0.8, 0, 0, 0], 9 + 8 * i);
};
block(2 ** 18);
assert.equal(w.scm_gpu_pack(2 ** 18), 12 + 8 * 2 ** 18);
block(2 ** 18);
assert.equal(w.scm_cpu_contact(2 ** 18), 7 * 2 ** 18);
block(2 ** 18 + 1);
assert.equal(w.scm_gpu_pack(2 ** 18 + 1), 0);
assert.equal(w.scm_cpu_contact(2 ** 18 + 1), 0);
for (const count of [2 ** 24, 0xffffffff]) {
    assert.equal(w.scm_cpu_contact(count), 0);
    assert.equal(w.scm_gpu_pack(count), 0);
    assert.equal(w.scm_gpu_unpack(count), 0);
}
// The largest readback check: 8 floats per hit, then the hits.
{
    const n = 2 ** 18, offset = w.mesh_values(16 * n) >>> 0;
    const values = new Float64Array(w.memory.buffer, offset, 16 * n);
    for (let i = 0; i < n; i++) {
        values.set([1, 2, 3, 4, 5, 6, 7, 1], 8 * i);
        values.set([0.01, -0.1, 0.2, 0.04, 0.8, 0, 0, 0], 8 * n + 8 * i);
    }
    assert.equal(w.scm_gpu_unpack(n), 7 * n);
}
assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength} bytes`);
console.log(`SCM contact host: 262,144 hits packed and stepped, Wasm memory ${w.memory.buffer.byteLength} bytes`);
