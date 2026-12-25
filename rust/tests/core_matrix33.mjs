// Replay Chrono ChMatrix33 constructors and transformations through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbdMatrices, symmetricEigen } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-matrix33.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const m = await createMbdMatrices(module);
assert.equal(rows.length, 8);
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 174);
    const a = Float64Array.from(row.slice(0, 3)), b = row.slice(3, 6);
    const axis = row.slice(6, 9), angle = row[9], q = row.slice(10, 14);
    const columns = m.fromColumns(a, b, axis);
    const inertia = m.symmetric(a, b);
    const r = m.fromQuaternion(q);
    const world = m.multiply(m.multiply(r, inertia), m.transpose(r));
    const results = [
        m.scale(angle), m.diagonal(a), inertia, m.tensorProduct(a, b), columns, m.star33(a),
        m.fromAngleAxis(angle, axis), r, world, m.quaternion(r), m.transpose(columns),
        m.multiply(m.transpose(columns), a),
    ];
    for (const seq of ["ZXZ", "ZXY", "ZYX", "XYZ"]) {
        const matrix = m.fromAngles(seq, a);
        results.push(matrix, m.angles(seq, matrix));
    }
    const rod = m.fromRodrigues(b);
    results.push(rod, m.rodrigues(rod), (await symmetricEigen(module, world)).values);
    const actual = results.flat(2);
    assert.equal(actual.length, row.length - 14);
    actual.forEach((x, j) => assert.ok(Math.abs(x - row[j + 14]) < 1e-13,
        "case " + i + " output " + j + " = " + x + " vs " + row[j + 14]));
}

const x = [1, 0, 0], y = [0, 1, 0], z = [0, 0, 1];
assert.deepEqual(m.fromColumns(x, y, z), m.scale(1));
// ChMatrix33() leaves its numbers unset; the zero matrix takes its place.
assert.deepEqual(m.scale(0).flat(), Array(9).fill(0));
const halfTurn = m.diagonal([-1, -1, 1]);
assert.deepEqual(m.quaternion(halfTurn), [0, 0, 0, 1]);
assert.throws(() => m.rodrigues(halfTurn), RangeError);
for (const bad of [[], null, [x, y], m.scale(0), m.scale(Number.MAX_VALUE),
    m.fromColumns(z, y, x), m.fromColumns(x, x, z), m.symmetric([1, 1, 1], [0, 1e-6, 0])]) {
    assert.throws(() => m.quaternion(bad), RangeError);
    assert.throws(() => m.angles("XYZ", bad), RangeError);
    assert.throws(() => m.rodrigues(bad), RangeError);
}
for (const invalid of [
    () => m.scale("1"), () => m.scale(NaN), () => m.diagonal([1, 2]),
    () => m.symmetric(x, [0, Infinity, 0]), () => m.tensorProduct([Number.MAX_VALUE, 0, 0], [2, 0, 0]),
    () => m.fromColumns(x, y), () => m.fromQuaternion([2, 0, 0, 0]),
    () => m.fromAngleAxis(0, [0, 0, 0]), () => m.fromAngleAxis(Infinity, x),
    () => m.fromRodrigues([Number.MAX_VALUE, 0, 0]), () => m.fromAngles("ZYZ", x),
    () => m.angles(null, m.scale(1)),
]) assert.throws(invalid, RangeError);

// Invalid lengths, improper rotations and unknown modes preserve the input.
const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(9);
const reflection = [...z, ...y, ...x];
new Float64Array(wasm.memory.buffer, start, 9).set(reflection);
for (const mode of [11, 12, 13, 14, 16, 20, 21, 25, 26, 30, 31, 32, 35, 36]) {
    assert.equal(wasm.mbd_operator(mode), 0);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, start, 9)), reflection);
}
assert.equal(wasm.mbd_operator(15), 9);
