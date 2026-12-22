// Run from the repository root after building the Wasm module. Replays sph-grid.csv (the neighbor search of
// SphCollisionSystem.cu) through the Wasm export with compiledQuirks: every value is an integer and must be
// equal, as in the native replay. Then the rejections and the largest accepted search.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { rows as parse } from "./common/sph_replay.mjs";

let memory, raw;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    raw = result.exports ?? result.instance.exports;
    memory = raw.memory;
    return result;
};
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const cases = [];
for (const r of parse(await readFile(new URL("sph-grid.csv", import.meta.url), "utf8"))) {
    const c = cases[r[1]] ??= { markers: [], active: [], order: [], hashes: [], cells: [], start: [], list: [] };
    switch (r[0]) {
        case 70: c.grid = { origin: r.slice(2, 5), cellSize: r.slice(5, 8), size: r.slice(8, 11), periodic: r.slice(11, 14).map(Boolean),
            h: r[14], hMultiplier: r[15], minDistance: r[16], boxDims: r.slice(17, 20) }; break;
        case 71: c.markers.push({ position: r.slice(3, 6), fluid: r[6] < -0.5 }); if (r[7] === 1) c.active.push(r[2]); break;
        case 72: c.hashes.push(r[3]); c.order.push(r[4]); break;
        case 73: c.cells.push(r.slice(2, 5)); break;
        case 74: c.start.push(r[3]); c.list.push(...r.slice(4)); break;
    }
}
assert.equal(cases.length, 2);
let pairs = 0;
for (const c of cases) {
    const got = sph.neighborSearch(c.markers, c.active, c.grid, { compiledQuirks: true });
    for (const key of ["order", "hashes", "cells", "start", "list"]) assert.deepEqual(got[key], c[key], key);
    pairs += got.list.length;
}
// Rejections: a fluid marker outside the domain, a non-finite position, an active index out of range.
const c = cases[0];
const fluid = c.active.find(i => c.markers[i].fluid);
const moved = (x) => c.markers.map((m, i) => (i === fluid ? { ...m, position: [x, 0.1, 0.1] } : m));
assert.throws(() => sph.neighborSearch(moved(-1), c.active, c.grid), new RegExp(`fluid marker ${fluid} is outside`));
assert.throws(() => sph.neighborSearch(moved(NaN), c.active, c.grid));
assert.throws(() => sph.neighborSearch(c.markers, [c.markers.length], c.grid));
// The largest accepted search: 2^17 markers in a 64 x 64 x 32 grid; one more marker is rejected.
const big = Array.from({ length: 2 ** 17 }, (_, i) => ({ position: [(i % 64) + 0.5, ((i >> 6) % 64) + 0.5, (i >> 12) + 0.5], fluid: false }));
const grid = { origin: [0, 0, 0], cellSize: [1, 1, 1], size: [64, 64, 32], h: 0.4, hMultiplier: 2, minDistance: 0.01, boxDims: [64, 64, 32] };
const all = big.map((_, i) => i);
assert.equal(sph.neighborSearch(big, all, grid).list.length, 2 ** 17);
assert.throws(() => sph.neighborSearch([...big, big[0]], [...all, 2 ** 17], grid));
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
// A count of 2^32 - 1 from the caller wraps any unchecked product in 32-bit Wasm: the neighbor search and the
// boundary exports of sph.wgsl refuse it.
const huge = 4294967295;
assert.equal(raw.sph_neighbor_search(huge, 0, false), 0);
assert.equal(raw.sph_neighbor_search(1, huge, false), 0);
assert.equal(raw.sph_gpu_boundary_pack(huge, false, false), 0);
assert.equal(raw.sph_gpu_boundary(huge), 0);
assert.equal(raw.sph_gpu_support(huge), 0);
console.log(`sph-grid: ${cases.length} cases, ${pairs} list entries, ${memory.buffer.byteLength >> 20} MiB`);
