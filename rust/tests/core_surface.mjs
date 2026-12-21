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
}].map(options => createNurbsSurface(module, options)));

const rows = csv.trim().split("\n");
assert.equal(rows.length, 75);
for (const line of rows) {
    const [id, u, v, ...ref] = line.split(",").map(Number);
    const patch = patches[id];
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
console.log("NURBS surfaces matched 75 C++ samples");
