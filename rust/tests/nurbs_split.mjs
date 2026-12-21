// Compare rational split and trim against samples of each original ChLineNurbs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbs } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("nurbs-split.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const definitions = [
    { degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0], [-1, 1, 0], [-1, 0, 0]],
        knots: [-2, -2, -2, 0, 0, 6, 6, 6], weights: [1, Math.SQRT1_2, 1, Math.SQRT1_2, 1] },
    { degree: 3, points: [[0, 0, 0], [1, 1, 0], [1, 2, 1], [2, 1, 3], [4, 2, -1], [5, 0, 1]],
        knots: [-2, -2, -2, -2, 0, 0, 6, 6, 6, 6], weights: [1, 2, 0.75, 1.5, 0.5, 1] },
    { degree: 1, points: [[0, 0, 0], [2, 0, 0], [3, 1, 1], [3, 4, 1]], knots: [-2, -2, 0, 0, 6, 6] },
];
let cursor = 0;
for (const [id, definition] of definitions.entries()) {
    const curve = await createNurbs(module, definition);
    const pieces = [
        ...await curve.split(0.25), ...await curve.split(0.625),
        await curve.trim(0.125, 0.875), await curve.trim(0.25, 0.625), await curve.trim(0.125, 0.25),
    ];
    for (const [i, piece] of pieces.entries()) {
        const { degree, points, knots } = piece.definition();
        assert.equal(degree, definition.degree);
        for (let j = 0; j <= 8; ++j) {
            const row = rows[cursor++];
            assert.equal(row.length, 12);
            assert.deepEqual(row.slice(0, 2), [id, i]);
            assert.equal(knots[degree], -2 + 8 * row[2]);
            assert.equal(knots[points.length], -2 + 8 * row[3]);
            const t = j / 8;
            assert.equal(t, row[4]);
            const actual = [...piece.evaluate(t), ...piece.tangent(t)];
            actual.forEach((v, k) => assert.ok(Math.abs(v - row[k + 6]) < 1e-13));
        }
    }
    for (const i of [0, 2]) {
        const length = pieces[i].arcLength() + pieces[i + 1].arcLength();
        assert.ok(Math.abs(length - curve.arcLength()) < 1e-12);
    }
}
assert.equal(cursor, rows.length);

const arc = await createNurbs(module, definitions[0]);
const [, quarter] = await arc.split(0.25);
const [left, right] = await quarter.split(0.5);
const w = (1 + Math.SQRT1_2) / 2;
assert.deepEqual(left.definition().weights, [1, w, w]);
assert.deepEqual(right.definition().weights, [w, w, 1]);
const saved = left.definition();
const copy = await createNurbs(module, saved);
saved.points[0][0] = NaN;
saved.weights[0] = 0;
assert.deepEqual(copy.definition(), left.definition());
assert.ok(Math.abs(copy.arcLength() - Math.PI / 4) < 1e-13);
for (const t of [-1, 0, 1, 2, NaN, Infinity, "0.5", Number.MIN_VALUE]) {
    await assert.rejects(arc.split(t), RangeError);
}
for (const bounds of [[0, 0], [0.6, 0.5], [-1, 1], [0, 2], [null, 1], [0, NaN], [Number.MIN_VALUE, 1]]) {
    await assert.rejects(arc.trim(...bounds), RangeError);
}
assert.deepEqual((await arc.trim(0, 1)).definition(), definitions[0]);
assert.deepEqual(arc.definition(), definitions[0]);
