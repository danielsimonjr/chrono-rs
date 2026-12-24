// Replay tests/collision-info.csv (ChCollisionInfo, src/tests/rust/collision-info.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCollisionInfo } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
// Every value is copied or negated: exact, signed zeros included (Object.is).
const CACHE = [1.5, -2.25, 3.125, 0.1, -0.2, 0.3];
const rows = (await readFile(new URL("collision-info.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 10);
const info = await createCollisionInfo(module);
const id = x => x < 0 ? null : x;
const fill = x => info.set({modelA: id(x[2]), modelB: id(x[3]), shapeA: id(x[4]), shapeB: id(x[5]),
    vpA: x.slice(6, 9), vpB: x.slice(9, 12), vN: x.slice(12, 15), distance: x[15], effRadius: x[16],
    reactionCache: x[17] === 1 ? CACHE : null});
const row = k => {
    const s = info.state();
    const n = g => g ?? -1;
    return [k, info.defaultEffectiveCurvatureRadius(), n(s.modelA), n(s.modelB), n(s.shapeA), n(s.shapeB),
        ...s.vpA, ...s.vpB, ...s.vN, s.distance, s.effRadius, Number(s.reactionCache !== null),
        ...(s.reactionCache ?? [0, 0, 0, 0, 0, 0])];
};
const actual = [];
info.reset(); actual.push(row(0));
info.setDefaultEffectiveCurvatureRadius(0.2);
info.reset(); actual.push(row(1));
fill(rows[2]); actual.push(row(2));
info.copy(false); actual.push(row(3));
info.copy(true); actual.push(row(4));
fill(rows[2]); info.swapModels(); actual.push(row(5));
info.setDefaultEffectiveCurvatureRadius(0.0125);
fill(rows[6]); actual.push(row(6));
info.copy(true); actual.push(row(7));
fill(rows[6]); info.swapModels(); info.swapModels(); actual.push(row(8));
info.reset(); info.swapModels(); actual.push(row(9));
actual.forEach((got, i) => {
    assert.equal(got.length, rows[i].length);
    got.forEach((a, k) => assert.ok(Object.is(a, rows[i][k]), `case ${i} column ${k}: ${a} != ${rows[i][k]}`));
});

// Rejections leave the record and the default unchanged.
const saved = info.state();
assert.throws(() => info.setDefaultEffectiveCurvatureRadius(0));
assert.throws(() => info.setDefaultEffectiveCurvatureRadius(NaN));
assert.equal(info.defaultEffectiveCurvatureRadius(), 0.0125);
const ok = {vpA: [0, 0, 0], vpB: [0, 0, 0], vN: [1, 0, 0], distance: 0, effRadius: 0.1};
assert.throws(() => info.set({...ok, vpA: [NaN, 0, 0]}));
assert.throws(() => info.set({...ok, distance: Infinity}));
assert.throws(() => info.set({...ok, effRadius: -1}));
assert.throws(() => info.set({...ok, reactionCache: [1e39, 0, 0, 0, 0, 0]}));
assert.throws(() => info.set({...ok, modelA: -2}));
assert.throws(() => info.set({...ok, shapeB: 0.5}));
assert.deepEqual(info.state(), saved);
console.log(`collision-info: ${rows.length} cases, largest error 0`);
