import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { createQuadrature } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const q = await createQuadrature(module);
async function rows(name, file) {
    const path = process.argv[3] ? join(process.argv[3], name + ".csv")
        : new URL(file, import.meta.url);
    return (await readFile(path, "utf8")).trim().split("\n").map(row => row.split(",").map(Number));
}
function close(actual, expected, tolerance = 1e-13) {
    assert.ok(Math.abs(actual - expected) < tolerance, `${actual} vs ${expected}`);
}

// The original Wasm export still returns integration weights.
const { exports: raw } = await WebAssembly.instantiate(module);
for (const dim of [1, 2, 3]) {
    const len = raw.quadrature_rule(dim, 5);
    const data = new Float64Array(raw.memory.buffer, raw.output_buffer(), len);
    let sum = 0;
    for (let i = dim; i < len; i += dim + 1) sum += data[i];
    close(sum, [2, 1/2, 1/6][dim - 1]);
}
assert.equal(raw.quadrature_rule(4, 1), 0);
assert.equal(raw.quadrature_table(1, 65), 0);

const points = await rows("points", "core-quadrature-points.csv");
assert.equal(points.length, 267);
const lines = q.lineRules().concat(q.lineRules(11, 20));
for (const [domain, n, index, x, y, z, weight] of points) {
    const rule = domain === 1 ? lines[n - 1] : domain === 4 ? q.triangleRule(n) : q.tetrahedronRule(n);
    const expected = domain === 1 ? [x, weight] : domain === 4 ? [x, y, weight] : [x, y, z, weight];
    assert.equal(rule[index].length, expected.length);
    expected.forEach((v, i) => close(rule[index][i], v, n <= 10 ? 1e-13 : n <= 16 ? 1e-11 : 1e-9));
}
lines[0][0][0] = 42;
assert.deepEqual(q.lineRule(1), [[0, 2]]);
q.triangleRule(3)[0][2] = 0;
assert.equal(q.triangleRule(3)[0][2], -0.5625);

const values = await rows("values", "core-quadrature-values.csv");
assert.equal(values.length, 70);
const x = [-0.75, 1.25], y = [0.5, -1], z = [-0.25, 1];
for (const [domain, n, count, ...expected] of values) {
    let calls = 0;
    // Mutate and return the same typed rows, as with an output parameter.
    const result = [new Float64Array(3), new Float64Array(3)];
    function f(a, b = 0, c = 0) {
        result[0].set([1, a, b]);
        result[1].set([c, Math.exp(-a*a-b*b-c*c) + a*b*c, (calls++ % 17 - 8) * (a + 2*b - c)]);
        return result;
    }
    const actual = [
        () => q.integrate1D(n, ...x, f),
        () => q.integrate2D(n, x, y, f),
        () => q.integrate3D(n, x, y, z, f),
        () => q.triangle(n, f),
        () => q.tetrahedron(n, f)
    ][domain - 1]();
    assert.equal(calls, count);
    assert.deepEqual(actual.map(row => row.length), [3, 3]);
    // C++ expands P_n into monomials, progressively losing precision.
    actual.flat().forEach((v, i) => close(v, expected[i], n <= 10 ? 1e-12 : n <= 16 ? 1e-10 : 1e-8));
}

// At higher orders compare with exact integrals instead of the ill-conditioned C++ tables.
for (const n of [24, 32, 48, 64]) {
    const k = 2*n - 1;
    const moments = q.integrate2D(n, [0,1], [1,0], (u, v) =>
        [[1, u**k], [v**k, (u*v)**k]]);
    const a = -1/(k+1);
    const expected = [-1, a, a, -a*a];
    moments.flat().forEach((v, i) => close(v, expected[i]));
}
const nested = q.integrate1D(3, 0, 1, t => q.triangle(2, (u, v) => [t, u, v]));
[1/4, 1/6, 1/6].forEach((v, i) => close(nested[i], v));
assert.deepEqual(q.integrate1D(3, 1, 1, () => [1, 2]), [0, 0]);
for (const args of [[0, 1], [8, 7], [1.2, 8], [1, 65], [1, Infinity]])
    assert.throws(() => q.lineRules(...args), RangeError);
for (const bad of [[], [[]], [Infinity], [1, NaN], new Array(2), null, [[1], [1, 2]], [[[1]]], [[1], 1]])
    assert.throws(() => q.triangle(1, () => bad), RangeError);
for (const bad of [1, [1], [[1, 2]], [[1], [2]], [[1, 2, 3], [1, 2, 3]]])
    assert.throws(() => q.integrate1D(2, -1, 1, t => t > 0 ? [[1, 2], [3, 4]] : bad), RangeError);
assert.throws(() => q.tetrahedronRule(6), RangeError);
assert.throws(() => q.integrate3D(2, x, y, z, () => [Number.MAX_VALUE]), RangeError);
