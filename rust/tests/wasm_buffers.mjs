// The shared input buffers of the Wasm boundary: input_buffer (bytes), mesh_values (numbers) and render_bytes (texture
// bytes) accept at most 64 MiB, so one buffer keeps the memory below 96 MiB; a larger request returns null and leaves
// the buffer that the previous call filled as it was.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const LIMIT = 64 * 2 ** 20;
const MEMORY = 96 * 2 ** 20;

for (const [name, unit] of [["input_buffer", 1], ["mesh_values", 8], ["render_bytes", 1]]) {
    const wasm = (await WebAssembly.instantiate(module, {})).exports;
    const allocate = wasm[name];
    // A small buffer with a marker, then a rejected request: the marker stays.
    const small = allocate(16) >>> 0;
    assert.ok(small !== 0, name);
    new Uint8Array(wasm.memory.buffer, small, 16).fill(7);
    for (const length of [LIMIT / unit + 1, 2 ** 31 / unit, 2 ** 32 - 1]) {
        assert.equal(allocate(length) >>> 0, 0, `${name}(${length})`);
    }
    assert.ok(new Uint8Array(wasm.memory.buffer, small, 16).every(b => b === 7), `${name}: buffer changed`);
    // The largest accepted buffer.
    const largest = allocate(LIMIT / unit) >>> 0;
    assert.ok(largest !== 0, name);
    const bytes = wasm.memory.buffer.byteLength;
    assert.ok(bytes < MEMORY, `${name}: ${bytes} bytes`);
    console.log(`${name}: ${LIMIT / unit} accepted, ${(bytes / 2 ** 20).toFixed(1)} MiB`);
}
console.log("wasm_buffers.mjs: all checks passed");
