// The chunk grid of hdf5-one-element-chunks.h5 (hdf5_limits.rs): 2^21 doubles in one-element chunks with an index of
// four entries. The reader refuses it; the chunk origins are computed one at a time and the chunks seen are one bit
// each, so the Wasm memory stays near the 16 MiB of the data set (the grid of origins took 40 MiB more).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { readHdf5 } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const bytes = new Uint8Array(await readFile(new URL("hdf5-one-element-chunks.h5", import.meta.url)));
await assert.rejects(readHdf5(module, bytes, "d"), RangeError);
WebAssembly.instantiate = instantiate;
const memory = instances[0].memory.buffer.byteLength;
console.log(`one-element chunks: ${(memory / 2 ** 20).toFixed(1)} MiB`);
assert.ok(memory < 24 * 2 ** 20, `${memory} bytes`);
console.log("hdf5_limits.mjs: all checks passed");
