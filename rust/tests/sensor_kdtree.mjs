// Replay sensor-kdtree.csv through Wasm: the k-d tree of Kdtree.cpp with the same exact comparison as
// sensor_kdtree.rs, then the limits of trees and points with the Wasm memory.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createKdTree } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-kdtree.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// The table prints floats with 9 digits: the values of single precision.
const f32 = a => a.map(Math.fround);
const kd = await createKdTree(module);
const trees = [kd.tree(), kd.tree()];
for (const [, t, i, x, y, z] of rows.filter(r => r[0] === 1)) assert.equal(trees[t].insert([x, y, z], i), true);
let ranges = 0, nearest = 0;
for (const r of rows) {
    const t = trees[Math.min(r[1], 1)];
    if (r[0] === 2) assert.deepEqual(t.bounds(), { min: f32(r.slice(2, 5)), max: f32(r.slice(5, 8)) });
    if (r[0] === 3) {
        const found = t.nearestRange(r.slice(2, 5), r[5], { compiledQuirks: true });
        assert.deepEqual(found.map(f => f.data), r.slice(7), String(r));
        assert.equal(found.length, r[6]);
        // The inclusive default keeps every point of the compiled list.
        const all = t.nearestRange(r.slice(2, 5), r[5]).map(f => f.data);
        assert.ok(found.every(f => all.includes(f.data)));
        ranges++;
    }
    if (r[0] === 4) {
        assert.equal(t.nearest(r.slice(2, 5)).data, r[5], String(r));
        nearest++;
    }
}
assert.deepEqual([ranges, nearest], [158, 284]);
const item = rows.find(r => r[0] === 6);
assert.deepEqual(trees[0].nearestRange([0.25, 0.25, 0], 0.3, { compiledQuirks: true })[0],
    { position: f32(item.slice(2, 5)), data: item[1] });
// kd_clear, then one point again.
const after = rows.filter(r => r[0] === 5);
trees[0].clear();
assert.equal(trees[0].bounds(), null);
assert.equal(trees[0].nearestRange([0.25, 0.25, 0], 1).length, after[0][2]);
assert.equal(trees[0].nearest([0.25, 0.25, 0]), null);
assert.equal(trees[0].insert([1, 2, 3], 7), true);
assert.equal(trees[0].nearestRange([1, 2, 3], 0).length, after[1][2]);
assert.equal(trees[0].nearest([0.25, 0.25, 0]).data, after[1][3]);
assert.throws(() => trees[0].insert([NaN, 0, 0], 1), RangeError);
assert.equal(trees[0].size(), 1);
trees.forEach(t => t.dispose());
// At most 16 trees and 2^19 points in all; a range over every point stays below 96 MiB.
const many = Array.from({ length: 16 }, () => kd.tree());
assert.throws(() => kd.tree(), RangeError);
many.forEach(t => t.dispose());
const big = kd.tree();
let state = 1;
const next = () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) >>> 8;
for (let i = 0; i < 2 ** 19; i++) assert.equal(big.insert([next(), next(), next()], i), true);
assert.equal(big.insert([0.5, 0, 0], 0), false);
assert.equal(big.nearestRange([0, 0, 0], 1e9).length, 2 ** 19);
assert.ok(kd.memoryBytes() < 96 * 2 ** 20, `${kd.memoryBytes()} bytes`);
big.dispose();
console.log(`sensor_kdtree.mjs: ${ranges} ranges, ${nearest} nearest points`);
