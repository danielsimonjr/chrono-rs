// Untrusted HDF5 bytes through Wasm, where usize has 32 bits: truncated and mutated
// copies of the hdf5_read.rs corpus must read or be refused with a RangeError, never
// trap (WebAssembly.RuntimeError).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { readBemio, readHdf5 } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const h5py = ["num/scalar", "num/f64be", "num/i16be", "mat/m23be", "mat/m32i", "chunk/gz_only", "mat/pair"];
const corpus = [
    ["hdf5-h5py-earliest.h5", h5py],
    ["hdf5-h5py-v108.h5", h5py],
    ["hdf5-h5py-v110.h5", h5py],
    ["output-hdf5-cpp.FRAMES.h5", ["Frames/Frame_000000/Bodies", "Frames/Frame_000004/Shafts"]],
    ["output-hdf5-cpp.SERIES.h5", ["Bodies/pendulum/rot", "Channels/energy", "Time/time"]],
];

let state = 0x9e3779b9;
const next = () => {
    state ^= state << 13; state >>>= 0;
    state ^= state >>> 17;
    state ^= state << 5; state >>>= 0;
    return state;
};
const mutate = bytes => {
    const copy = bytes.slice();
    for (let k = 1 + next() % 4; k > 0; k--) copy[next() % Math.min(copy.length, 8192)] = next() & 255;
    return copy;
};
// Success or a RangeError; anything else (a trap) fails the test.
const survive = async (read, what) => {
    try {
        await read();
        return 1;
    } catch (e) {
        assert.ok(e instanceof RangeError, `${what}: ${e}`);
        return 0;
    }
};

for (const [name, paths] of corpus) {
    const bytes = new Uint8Array(await readFile(here(name)));
    let ok = 0;
    for (const path of paths) ok += await survive(() => readHdf5(module, bytes, path), name);
    assert.ok(ok >= paths.length - 2, name);
    for (let n = 1; n < bytes.length; n += 997) {
        await survive(() => readHdf5(module, bytes.subarray(0, n), paths[n % paths.length]), `${name}[..${n}]`);
    }
    for (let i = 0; i < 150; i++) {
        await survive(() => readHdf5(module, mutate(bytes), paths[i % paths.length]), `${name} mutation ${i}`);
    }
}

const sphere = new Uint8Array(await readFile(here("../../data/fsi-tdpf/sphere_5.0/sphere.h5")));
assert.equal(await survive(() => readBemio(module, sphere), "sphere"), 1);
for (let n = 1; n < sphere.length; n += Math.floor(sphere.length / 100)) {
    await survive(() => readBemio(module, sphere.subarray(0, n)), `sphere[..${n}]`);
}
for (let i = 0; i < 40; i++) await survive(() => readBemio(module, mutate(sphere)), `sphere mutation ${i}`);
