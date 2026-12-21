// Raw and wrapped multibody matrix operations from ChMatrixMBD.h.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbdMatrices } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-mbd.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
const m = await createMbdMatrices(module);

assert.equal(rows.length, 9);
for (const [i, r] of rows.entries()) {
    assert.equal(r.length, 194);
    const q = Float64Array.from(r.slice(0, 4)), p = r.slice(4, 8);
    const v = r.slice(8, 11), w = r.slice(11, 14);
    const maps = [m.fp(q), m.fm(q), m.gl(q), m.gw(q)];
    const a = m.star33(v), ab = m.star33(v, w);
    assert.deepEqual(ab.flat(), r.slice(71, 80)); // Includes signed zeros.
    const left = m.star44(q);
    const stars = [left, m.semiTranspose(left), m.semiNegate(left)];
    const actual = [
        ...maps, a, ab, ...stars, m.multiply(maps[0], m.transpose(maps[1])),
        ...maps.map(op => m.multiply(op, p)),
        ...maps.map(op => m.multiply(m.transpose(op), v)),
        m.multiply(m.transpose(maps[2]).map(row => Float64Array.from(row)), v),
        m.glTimesQ(q, p), m.glTTimesV(q, v),
        m.multiply(a, w), m.multiply(ab, p.slice(1)),
        ...stars.map(op => m.multiply(op, p)),
    ].flat(2);
    assert.equal(actual.length, r.length - 14);
    actual.forEach((x, j) => assert.ok(Math.abs(x - r[j + 14]) < 1e-13,
        "case " + i + " output " + j + " = " + x + " vs " + r[j + 14]));
}

// General products, storage layout and cancellation from core-mbd-products.sh.
const products = await readFile(new URL("core-mbd-products.csv", import.meta.url), "utf8");
const cases = products.trim().split("\n");
assert.equal(cases.length, 7);
for (const [i, line] of cases.entries()) {
    const r = line.split(",").map(Number);
    assert.equal(r.length, 286);
    const q = r.slice(0, 4), p = r.slice(4, 8), v = r.slice(8, 11);
    const a = [11, 15, 19].map(j => r.slice(j, j + 4));
    const storage = r.slice(23, 35);
    const b = m.fromColumnMajor43(Float64Array.from(storage));
    const c = [35, 39, 43, 47].map(j => r.slice(j, j + 4));
    assert.deepEqual(m.toColumnMajor43(b), storage);

    const g = m.gl(q);
    const x = [.5, 1.125, -.375], s = m.star33(x), t = m.star33(x, [-.25, .75, 1.5]);
    const actual = [
        m.glTimesQ(q, p), m.glTTimesV(q, v), m.multiply(g, p), m.multiply(m.transpose(g), v),
        b, m.multiply(a, p), m.multiply(b, v), m.multiply(m.transpose(a), v), m.multiply(c, p),
        m.semiTranspose(c), m.semiNegate(c), m.semiNegate(m.semiTranspose(c)),
        m.multiply(s, t), m.multiply(t, a), m.multiply(a, b), m.multiply(a, c),
        m.multiply(b, s), m.multiply(b, a), m.multiply(c, b), m.multiply(c, m.transpose(c)),
        ...[m.fp(q), m.fm(q), g, m.gw(q)].map(op => m.multiply(op, c)),
    ].flat(2);
    assert.equal(actual.length, r.length - 51);
    // Exact for these dyadic inputs. Treat opposite signs of zero as equal.
    actual.forEach((x, j) => assert.ok(x === r[j + 51],
        "case " + i + " output " + j + " = " + x + " vs " + r[j + 51]));
}
for (const bad of [[], Array(11).fill(0), Array(13).fill(1), Array(12).fill(NaN)]) {
    assert.throws(() => m.fromColumnMajor43(bad), RangeError);
}
assert.throws(() => m.toColumnMajor43(m.gl([1, 0, 0, 0])), RangeError);

// Identity factors test all matrix dimensions and independent output copies.
const identity = n => Array.from({ length: n }, (_, i) =>
    Array.from({ length: n }, (_, j) => Number(i === j)));
for (const height of [3, 4]) {
    for (const width of [3, 4]) {
        const a = Array.from({ length: height }, (_, i) =>
            Array.from({ length: width }, (_, j) => i * width + j));
        assert.deepEqual(m.transpose(m.transpose(a)), a);
        assert.deepEqual(m.multiply(identity(height), a), a);
        assert.deepEqual(m.multiply(a, identity(width)), a);
    }
}

const q = [1, 0, 0, 0];
const gl = m.gl(q);
for (const invalid of [null, [], q.slice(1), [...q, 1], [0, null, 1, 0], [Infinity, 1, 2, 3]]) {
    assert.throws(() => m.gl(invalid), RangeError);
    assert.throws(() => m.multiply(gl, invalid), RangeError);
}
for (const invalid of [[], [[0]], gl.slice(1), [...gl, [1, 2, 3]], null, identity(5)]) {
    assert.throws(() => m.transpose(invalid), RangeError);
}
assert.throws(() => m.semiNegate(gl), RangeError);
assert.throws(() => m.semiTranspose(identity(3)), RangeError);
assert.throws(() => m.multiply(gl, gl), RangeError);
assert.throws(() => m.gl([Number.MAX_VALUE, 0, 0, 0]), RangeError);
assert.throws(() => m.star33([1, 2, 3], [0, NaN, 0]), RangeError);
assert.throws(() => m.multiply(gl, [0, Number.MAX_VALUE, 0, 0]), RangeError);
assert.deepEqual(m.multiply(gl, [0, 0.5, 1, 1.5]), [1, 2, 3]);

const { exports: wasm } = await WebAssembly.instantiate(module);
function input(values) {
    const start = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer, start, values.length).set(values);
}
input(q);
assert.equal(wasm.mbd_operator(99), 0);
assert.equal(wasm.mbd_operator(17), 0);
assert.equal(wasm.mbd_operator(18), 0);
assert.equal(wasm.mbd_operator(9), 0);
assert.equal(wasm.mbd_operator(2), 12); // Rejected operations preserved q.
assert.equal(wasm.mbd_product(3, 4, 1), 0);
assert.equal(wasm.mbd_product(3, 4, 2), 0);
assert.equal(wasm.mbd_product(0xffffffff, 4, 0), 0);
assert.equal(wasm.mbd_product(3, 4, 0), 12);
input([NaN, 0, 0, 0]);
assert.equal(wasm.mbd_operator(6), 0);
input(Array(33).fill(1));
assert.equal(wasm.mbd_product(4, 4, 4), 0);
