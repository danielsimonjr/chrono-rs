// ChLineNurbs uses a normalized input and returns derivatives in knot coordinates.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbs } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-nurbs.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const definitions = [
    { degree: 1, points: [[-1, 0, 0], [1, 0, 0]] },
    { degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0]],
        weights: new Float64Array([1, Math.SQRT1_2, 1]) },
    { degree: 3, points: [[0, 0, 0], [1, 1, 0], [1, 2, 1], [2, 1, 3], [4, 2, -1], [5, 0, 1]],
        knots: [-2, -2, -2, -2, 1, 1, 4, 4, 4, 4], weights: [1, 2, 0.75, 1.5, 0.5, 1] },
    { degree: 1, points: [[1, 2, 3], [4, 2, 3], [4, 6, 3]], knots: [2, 2, 3, 6, 6] },
    { degree: 3, points: [[1, 0, 0], [1, 2, 0], [0, 3, 4], [-1, 2, 1], [-2, 1, 2]] },
];
const curves = await Promise.all(definitions.map(d => createNurbs(module, d)));
assert.equal(rows.length, 17 * curves.length);
for (const [id, curve] of curves.entries()) {
    const length = curve.arcLength();
    for (let i = 0; i <= 16; ++i) {
        const row = rows[17 * id + i];
        assert.deepEqual(row.slice(0, 2), [id, i / 16]);
        const values = [...curve.evaluate(row[1]), ...curve.tangent(row[1])];
        assert.equal(values.length, 6);
        values.forEach((x, j) => assert.ok(Math.abs(x - row[2 + j]) < 1e-12));
        assert.ok(length >= row[8] - 1e-12 && length - row[8] < 3e-9);
    }
}
assert.ok(Math.abs(curves[1].arcLength() - Math.PI / 2) < 1e-13);
assert.equal(curves[3].arcLength(), 7);
for (const t of [-1, 1.1, NaN, Infinity, "0"]) {
    assert.throws(() => curves[1].evaluate(t), RangeError);
    assert.throws(() => curves[1].tangent(t), RangeError);
}
for (const changes of [
    { degree: 0 }, { degree: 2 }, { degree: 1.5 }, { degree: 2 ** 32 + 1 },
    { points: [[0, 0, 0], [0, NaN, 1]] }, { points: Array(2) },
    { weights: [1] }, { weights: [1, 0] }, { weights: [1, -1] }, { weights: [1, Infinity] },
    { knots: [0, 1] }, { knots: [0, 0, 1, 0] }, { knots: [0, 0, 0, 0] },
]) {
    await assert.rejects(createNurbs(module, { ...definitions[0], ...changes }), RangeError);
}
