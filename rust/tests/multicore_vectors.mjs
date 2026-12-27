// Original real2/3/4 compiled for scalar float/double, SSE and AVX.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreVectors } from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-vectors.csv", import.meta.url), "utf8");
const records = csv.trimEnd().split("\n").map(r => r.split(",").map(Number));
assert.equal(records.length, 20);
for (const precision of ["f32", "f64"]) for (const compiledQuirks of [false, true]) {
    const api = await createMulticoreVectors(module, { precision, compiledQuirks });
    const Typed = precision === "f32" ? Float32Array : Float64Array;
    const rows = records.filter(r => "f" + r[0] === precision && Boolean(r[1]) === compiledQuirks);
    assert.equal(rows.length, 5);
    const pack = (i, n) => new Typed(rows.flatMap(r => r.slice(i, i + n)));
    const a = pack(2, 4), b = pack(6, 4), s = pack(10, 1), v = pack(11, 3);
    const x = pack(2, 3), y = pack(6, 3), p = pack(2, 2), q = pack(6, 2);
    let col = 26;
    for (const [name, width, left, right] of [
        ["add", 4, a, b], ["subtract", 4, a, b], ["multiply", 4, a, b], ["divide", 4, a, b],
        ["addScalar", 4, a, s], ["subtractScalar", 4, a, s], ["scale", 4, a, s], ["divideScalar", 4, a, s],
        ["negate", 4, a], ["broadcast", 4, s], ["xyz", 3, a], ["dot4", 4, v, pack(14, 12)],
        ["round", 3, v], ["subtractXyz", 4, a, y], ["add2", 2, p, s], ["subtract2", 2, p, s],
        ["add3", 3, x, s], ["subtract3", 3, x, s], ["reciprocalScale3", 3, x, s],
        ["min2", 2, p, q], ["max2", 2, p, q], ["less3", 1, x, y], ["greater3", 1, x, y],
        ["max3", 3, x, y], ["min3", 3, x, y], ["maxScalar3", 3, x, s], ["minScalar3", 3, x, s],
        ["broadcast", 4, s], ["addScalar", 4, a, s], ["subtractScalar", 4, a, s], ["subtract", 4, a, b],
    ]) {
        assert.deepEqual(api[name](left, right), pack(col, width), precision + " " + name + " " + col);
        col += width;
    }
    assert.equal(col, 127);
    assert.deepEqual(api.round([]), new Typed());
    assert.throws(() => api.round([0, 1]), RangeError);
    assert.throws(() => api.subtract(a, y), RangeError);
    assert.throws(() => api.divideScalar(a, [0, 1, 1, 1, 1]), RangeError);
    assert.throws(() => api.scale([1, 1, 1, Infinity], [1]), RangeError);
}
const api = await createMulticoreVectors(module);
assert.deepEqual([...api.round([0.5, -0.5, 2.5])], [0, -0, 2]);
assert.deepEqual([...api.subtractScalar([10, 20, 30, 40], [2])], [8, 18, 28, 38]);
const { exports: raw } = await WebAssembly.instantiate(module);
for (const args of [[54, 0, 0], [0, 0, 4], [0, -1, 0], [0, 4 * 65537, 0]])
    assert.equal(raw.multicore_vectors(...args), -1);

const helpers = await readFile(new URL("multicore-helpers.csv", import.meta.url), "utf8");
const helperRows = helpers.trimEnd().split("\n").map(r => r.split(",").map(Number));
assert.equal(helperRows.length, 28);
for (const precision of ["f32", "f64"]) {
    const Typed = precision === "f32" ? Float32Array : Float64Array;
    const normal = await createMulticoreVectors(module, { precision });
    const scalar = await createMulticoreVectors(module, { precision, compiledQuirks: true });
    for (const row of helperRows.filter(r => "f" + r[0] === precision)) {
        const values = row[1] ? scalar : normal;
        const pack = (at, n) => row.slice(at, at + n);
        const a = pack(2, 1), b = pack(3, 1), ab = pack(2, 2), bc = pack(3, 2), abc = pack(2, 3);
        const x = pack(5, 3), v = pack(8, 3), safe = pack(11, 3), limit = pack(14, 1);
        let col = 15;
        for (const [name, width, left, right, target = values] of [
            ["sign", 1, a], ["square", 1, a], ["cube", 1, a], ["minimum", 1, abc], ["maximum", 1, abc],
            ["isZero", 1, a], ["isEqual", 1, a, b], ["lerp", 1, a, bc], ["swap", 2, ab], ["sort3", 3, abc],
            ["swapIfGreater", 2, ab], ["clamp", 1, a, bc], ["clampMin", 1, a, b], ["clampMax", 1, a, b],
            ["normalize2", 2, pack(5, 2)], ["normalize3", 3, x], ["sqrt3", 3, x.map(Math.abs)],
            ["safeLength3", 1, v], ["safeNormalize3", 3, v, safe], ["maxComponent3", 1, x], ["minComponent3", 1, x],
            ["isZero3", 1, v], ["sign3", 3, x], ["clamp3", 3, x, [...v, ...safe]], ["orthogonal3", 3, x],
            ["unitOrthogonal3", 3, x], ["clampLength3", 3, x, limit, scalar], ["clampLength3", 3, x, limit, normal],
            ["clamp", 1, a, bc],
        ]) {
            assert.deepEqual(target[name](left, right), new Typed(pack(col, width)), name + " " + col);
            col += width;
        }
        assert.equal(col, row.length);
    }
}
assert.throws(() => api.clampLength3([1, 2, 3], [-1]), RangeError);
assert.throws(() => api.normalize3([0, 0, 0]), RangeError);
