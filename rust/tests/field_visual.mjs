// Replays field-visual.csv (the extractors of ChVisualDataExtractor.h of
// src/chrono/fea/multiphysics) through WebAssembly with createFieldVisual,
// as field_visual.rs does natively. Tolerance, declared before the
// comparison: 9e-17 relative to the largest entry of the row (1 at least;
// measured 9.3e-18);
// NaN where the class gives NaN.
const TOLERANCE = 9e-17;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldVisual } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const visual = await createFieldVisual(await readFile(path));
const lines = (await readFile(new URL("field-visual.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));
const rows = tag => lines.filter(l => l[0] === tag).map(l => l.slice(2).map(Number));

let worst = 0, count = 0;
function close(got, want, what) {
    assert.equal(got.length, want.length, what);
    const scale = want.filter(Number.isFinite).reduce((a, x) => Math.max(a, Math.abs(x)), 1);
    got.forEach((g, k) => {
        count++;
        if (Number.isNaN(want[k])) return assert.ok(Number.isNaN(g), `${what} ${k}`);
        const e = Math.abs(g - want[k]) / scale;
        assert.ok(e <= TOLERANCE, `${what} ${k}: ${g} vs ${want[k]}`);
        worst = Math.max(worst, e);
    });
}

const tensors = rows("1").map(r => [r.slice(0, 3), r.slice(3, 6), r.slice(6, 9)]);
const data = [{ pos: [1, 2, 3], posDt: [-0.5, 0.25, 4], posDt2: [0.125, -2, 0.75] },
    { temperature: 300.5 }, { potential: -12.25 }, { scalar: 7 }];
rows("0").forEach((want, d) => {
    const r = visual.evaluate({ data: data[d], tensor: tensors[0] });
    const got = [];
    for (const n of ["pos", "posDt", "posDt2", "temperature", "electricPotential"]) {
        const v = r.node[n];
        got.push(...(v === null ? [0, 0, 0, 0] : Array.isArray(v) ? [1, ...v] : [1, v, 0, 0]));
    }
    for (const n of ["pos", "posDt", "posDt2"]) {
        const c = r.components[n];
        got.push(...[c.x, c.y, c.z, c.length].map(x => x ?? 0));
    }
    close(got, want, `node ${d}`);
});
rows("1").forEach((want, k) => {
    const t = visual.evaluate({ data: data[1], tensor: tensors[k] }).tensor;
    close([...tensors[k].flat(), t.vonMises, t.principal1, t.principal2, t.principal3, t.i1, t.i2, t.i3], want, `tensor ${k}`);
});
const flags = q => {
    const l = visual.evaluate({ data: data[0], tensor: tensors[0] }, { compiledQuirks: q }).location;
    return ["pos", "posX", "tensor", "tensorVonMises"].flatMap(n => [+l[n].isDataAtNode, +l[n].isDataAtMaterialpoint]);
};
assert.deepEqual(flags(true), rows("2")[0]);
assert.deepEqual(flags(false), [1, 0, 1, 0, 0, 1, 0, 1]);
// The quaternion extractor: found, value and flags, at a node and as a clone at a material point.
rows("3").forEach((row, k) => {
    const states = [];
    let at = 1;
    for (let i = 0; i < row[0]; ++i) {
        states.push(row.slice(at + 1, at + 1 + row[at]));
        at += 1 + row[at];
    }
    const got = [false, true].flatMap(atMaterialpoint => {
        const { value: q } = visual.quaternion(states, { atMaterialpoint, compiledQuirks: true });
        return q ? [1, q.w, q.x, q.y, q.z] : [0, 0, 0, 0, 0];
    });
    close(got, row.slice(at), `quaternion ${k}`);
});
assert.deepEqual([false, true].flatMap(atMaterialpoint => {
    const q = visual.quaternion([], { atMaterialpoint });
    return [+q.isDataAtNode, +q.isDataAtMaterialpoint];
}), rows("4")[0]);
// By default the walk stops at the first datum of its type, as documented.
assert.deepEqual(visual.quaternion([[1, 2, 3], [0.5, -0.25, 1.5, 2], [9, 8, 7, 6]]).value, { w: 0.5, x: -0.25, y: 1.5, z: 2 });
assert.throws(() => visual.quaternion([[1, 2, 3, NaN]]));
assert.throws(() => visual.quaternion([[]]));
assert.throws(() => visual.quaternion([Array(17).fill(1)]));
assert.equal(visual.quaternion(Array(64).fill(Array(16).fill(1))).value, null);
assert.throws(() => visual.quaternion(Array(65).fill([1])));
// Rejections: a non-finite tensor and bad data are refused.
assert.throws(() => visual.evaluate({ data: data[1], tensor: [[NaN, 0, 0], [0, 1, 0], [0, 0, 1]] }));
assert.throws(() => visual.evaluate({ data: { pos: [1, 2] }, tensor: tensors[0] }));
assert.throws(() => visual.evaluate({ data: { temperature: 1, scalar: 2 }, tensor: tensors[0] }));
assert.throws(() => visual.evaluate({ data: data[1], tensor: [[1, 0, 0], [0, 1, 0]] }));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_visual: ${lines.length} rows, ${count} values, largest relative error ${worst}`);
