import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAabbTools, solidProperties } from "../web/chrono.mjs";

// Replays core-solids.csv. Closed-form values: 1e-12 relative to max(1, |value|).
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-solids.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const kind = k => rows.filter(r => r[0] === k);
const near = (a, b) => {
    assert.equal(a.length, b.length);
    a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) <= 1e-12 * Math.max(1, Math.abs(b[i])), `${a} vs ${b}`));
};
const types = ["box", "sphere", "cylinder", "capsule"];
for (let k = 0; k < 4; k++) {
    for (const r of kind(k)) {
        const shape = k === 0 ? { type: "box", lengths: r.slice(2, 5) } : { type: types[k], radius: r[2], height: r[3] };
        const p = await solidProperties(module, shape);
        near([p.volume, ...p.gyration, ...p.bounds.min, ...p.bounds.max, p.boundingRadius],
            [r[5], ...r.slice(6, 9), ...r.slice(10, 17)]);
    }
}
for (const [height, transverse, axial] of [[0, 0.4, 0.4], [1e-14, 0.4, 0.4], [2, 1.21, 0.46]]) {
    const p = await solidProperties(module, {type: "capsule", radius: 1, height});
    near(p.gyration, [transverse, transverse, axial]);
}
const lengths = [[1, 2, 3], [0.25, 4, 0.5], [2, 2, 2]];
for (const r of kind(4)) {
    const uvw = r.slice(2, 5);
    const compiled = await solidProperties(module, { type: "box", lengths: lengths[r[1]], uvw, compiledQuirks: true });
    near(compiled.point, r.slice(5, 8));
    const documented = await solidProperties(module, { type: "box", lengths: lengths[r[1]], uvw });
    near(documented.point.map(x => x / 2), r.slice(5, 8));
}

const tools = await createAabbTools(module);
const r5 = kind(5);
const flat = b => [...b.min, ...b.max, Number(b.isInverted)];
const a = { min: [0, 1, 2], max: [3, 4, 5] }, b = { min: [-1, 2, 0], max: [1, 6, 1] };
const frame = { position: [1, -2, 0.5], rotation: [0.8, 0.2, -0.4, 0.4] };
const partial = { min: [0, 0, 0], max: [1, -1, 1] };
const empty = { min: Array(3).fill(Number.MAX_VALUE), max: Array(3).fill(-Number.MAX_VALUE) };
const ia = { min: [1, -2, 3], max: [4, 5, 6] };
const cs = tools.centerSize(a);
near([...cs.center, ...cs.size, Number(cs.isInverted)], r5[1].slice(2));
near(flat(tools.centerSize(empty) && tools.union(empty, empty)), r5[0].slice(2));
near(flat(tools.union(a, b)), r5[2].slice(2));
near(flat(tools.include(a, [7, -1, 3])), r5[3].slice(2));
near(flat(tools.inflate(a, [0.5, 1, 0.25])), r5[4].slice(2));
near(flat(tools.transform(a, frame)), r5[5].slice(2));
assert.equal(tools.centerSize(partial).isInverted, Boolean(r5[6][8]));
near(flat(tools.transform(partial, frame)), r5[7].slice(2));
near(flat(tools.transform(empty, frame)), r5[8].slice(2));
near(flat(tools.fromGrid(ia, 0.25)), r5[9].slice(2));
near(flat(tools.intInclude(ia, [7, -3, 4])), r5[11].slice(2));
near(flat(tools.intUnion(ia, { min: [-1, 0, 5], max: [2, 9, 7] })), r5[12].slice(2));
near(flat(tools.inflateBy(a, { min: [-0.5, -1, -1.5], max: [0.5, 1, 1.5] }, { compiledQuirks: true })), r5[14].slice(2));
assert.deepEqual(tools.inflateBy(a, b), tools.union(a, b));
for (const r of kind(6)) {
    const other = { min: r.slice(2, 5), max: r.slice(5, 8) };
    const result = r[1] === 0 ? tools.contains(a, r.slice(2, 5)) : tools.overlaps(a, other, { compiledQuirks: true });
    assert.equal(Number(result), r[8]);
    // An empty box overlaps nothing by default.
    if (r[1] !== 0) assert.equal(tools.overlaps(a, other), r[8] === 1 && other.min.every((x, i) => x <= other.max[i]));
}

await assert.rejects(solidProperties(module, { type: "box", lengths: [0, 1, 1] }), RangeError);
await assert.rejects(solidProperties(module, { type: "torus", radius: 1 }), RangeError);
await assert.rejects(solidProperties(module, { type: "capsule", radius: 1, height: -1 }), RangeError);
assert.throws(() => tools.fromGrid({ min: [0.5, 0, 0], max: [1, 1, 1] }, 1), RangeError);
assert.throws(() => tools.transform(a, { rotation: [0, 0, 0, 0] }), RangeError);
const inverted = { min: [1, 1, 1], max: [0, 0, 0] }, large = { min: [-5, -5, -5], max: [5, 5, 5] };
assert.equal(tools.overlaps(large, inverted), false);
assert.equal(tools.overlaps(large, inverted, { compiledQuirks: true }), true);
assert.throws(() => tools.overlaps(a, b, { compiledQuirks: 1 }), RangeError);
// Sizes whose results overflow are rejected instead of returning Infinity or NaN.
await assert.rejects(solidProperties(module, { type: "box", lengths: [1e200, 1e200, 1e200] }), RangeError);
await assert.rejects(solidProperties(module, { type: "sphere", radius: 1e200 }), RangeError);
await assert.rejects(solidProperties(module, { type: "cylinder", radius: 1e300, height: 1e300 }), RangeError);
await assert.rejects(solidProperties(module, { type: "capsule", radius: 1e300, height: 1e308 }), RangeError);
assert.throws(() => tools.inflate({ min: [-1e308, 0, 0], max: [1, 1, 1] }, [1e308, 0, 0]), RangeError);
{
    // A long operand list is rejected without a copy: the memory does not grow.
    const { exports: wasm } = await WebAssembly.instantiate(module);
    assert.notEqual(wasm.mesh_values(6_000_000), 0);
    const bytes = wasm.memory.buffer.byteLength;
    for (let op = 0; op < 12; op++) assert.equal(wasm.aabb_query(op), 0);
    assert.ok(wasm.memory.buffer.byteLength - bytes < 1 << 20, `${wasm.memory.buffer.byteLength - bytes}`);
}
console.log("core-solids Wasm replay passed");
