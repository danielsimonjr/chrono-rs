import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbsSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-surface.csv", import.meta.url), "utf8");
const grid = (rows, cols, fn) => Array.from({ length: rows }, (_, i) =>
    Array.from({ length: cols }, (_, j) => fn(i, j)));
const plane = {
    degreeU: 1, degreeV: 1,
    points: grid(2, 2, (i, j) => [2*i-1, 2*j-1, 0]),
};
const patches = await Promise.all([plane, {
    degreeU: 2, degreeV: 1,
    points: grid(3, 2, (i, j) => [i === 2 ? 0 : 1, i === 0 ? 0 : 1, 2*j]),
    weights: grid(3, 2, i => i === 1 ? Math.SQRT1_2 : 1),
}, {
    degreeU: 1, degreeV: 3,
    points: grid(3, 5, (i, j) => [i, j/2, i*j/4 + j*j/8]),
    knotsU: [-1, -1, 2, 7, 7],
    knotsV: [2, 2, 2, 2, 7, 10, 10, 10, 10],
    weights: grid(3, 5, (i, j) => 1 + ((i+2*j) % 4)/8),
}, {
    degreeU: 2, degreeV: 1,
    points: grid(4, 3, (i, j) => [[0, 0.4, 8/7, 2][i], [0, 12/11, 2][j], [0, 0.8, 12/7, 0][i]]),
    knotsU: [-2, -2, -2, 0, 6, 6, 6],
    knotsV: [2, 2, 5, 10, 10],
    weights: grid(4, 3, (i, j) => [1, 1.25, 1.75, 1][i] * [1, 1.375, 2][j]),
}].map(options => createNurbsSurface(module, options)));

const variants = await Promise.all(patches.map(async p => {
    const [u, v] = await Promise.all([p.elevateDegree("u"), p.elevateDegree("v")]);
    const uv = await u.elevateDegree("v");
    assert.equal(uv.degreeU, p.degreeU + 1);
    assert.equal(uv.degreeV, p.degreeV + 1);
    return [p, u, v, uv, await v.elevateDegree("u")];
}));
for (const [a, b] of [["u", "v"], ["v", "u"]]) {
    const knot = { u: 0, v: 5 };
    const first = await patches[3].removeKnot(a, knot[a]);
    const both = await first.removeKnot(b, knot[b]);
    assert.deepEqual(both.size, [3, 2]);
    variants[3].push(first, both);
}
await assert.rejects(patches[2].removeKnot("u", 2), RangeError);
await assert.rejects(patches[2].removeKnot("v", 7), RangeError);
await assert.rejects(patches[3].removeKnot("u", NaN), RangeError);
await assert.rejects(patches[3].elevateDegree("x"), RangeError);

const rows = csv.trim().split("\n");
assert.equal(rows.length, 100);
for (const line of rows) {
    const [id, u, v, ...ref] = line.split(",").map(Number);
    for (const patch of variants[id]) {
        const { du, dv, duu, duv, dvv } = patch.derivatives(u, v);
        const actual = [patch.evaluate(u, v), patch.normal(u, v), du, dv, duu, duv, dvv];
        const tolerance = [1e-13, 1e-7, 3e-9, 3e-9, 6e-6, 6e-6, 6e-6];
        assert.equal(ref.length, 21);
        actual.forEach((xyz, k) => {
            assert.equal(xyz.length, 3);
            xyz.forEach((x, i) => assert.ok(Math.abs(x - ref[3*k+i]) < tolerance[k],
                `case ${id} at ${u},${v}, field ${k}, axis ${i}`));
        });
    }
}
const collapsed = await createNurbsSurface(module, {
    ...plane, points: grid(2, 2, () => [0, 0, 0]),
});
assert.throws(() => collapsed.normal(0, 0), RangeError);
assert.deepEqual(collapsed.evaluate(0, 0), [0, 0, 0]);
assert.throws(() => patches[0].evaluate(0, 1.1), RangeError);
assert.throws(() => patches[1].derivatives(NaN, 1), RangeError);
for (const invalid of [
    { degreeU: 0 }, { degreeV: 2 }, { knotsU: [0, 1, 0, 1] }, { knotsV: [1] },
    { weights: [[1, 1], [1, 0]] }, { weights: [[1], [1]] }, { weights: [[1, 1], [NaN, 1]] },
    { points: [plane.points[0], []] }, { points: grid(2, 2, () => [1, 2, Infinity]) },
]) {
    await assert.rejects(createNurbsSurface(module, { ...plane, ...invalid }), RangeError);
}
const kink = await createNurbsSurface(module, {
    ...plane, points: grid(2, 3, (i, j) => [i, j, i === 1 && j === 1 ? 1e-12 : 0]),
});
await assert.rejects(kink.removeKnot("v", 0.5), RangeError);
assert.deepEqual(kink.evaluate(1, 0.5), [1, 1, 1e-12]);
console.log("NURBS surfaces matched 100 C++ samples");
