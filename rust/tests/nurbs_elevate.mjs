// Compare degree elevation and knot removal against samples of each original ChLineNurbs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbs } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("nurbs-elevate.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const definitions = [
    { degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0], [-1, 1, 0], [-1, 0, 0]],
        knots: [-2, -2, -2, 0, 0, 6, 6, 6], weights: [1, Math.SQRT1_2, 1, Math.SQRT1_2, 1] },
    { degree: 3, points: [[0, 0, 0], [1, 1, 0], [1, 2, 1], [2, 1, 3], [4, 2, -1], [5, 0, 1]],
        knots: [-2, -2, -2, -2, 0, 2, 6, 6, 6, 6], weights: [1, 2, 0.75, 1.5, 0.5, 1] },
    { degree: 2, points: [[0, 0, 0], [0.4, 0.8, 0], [8 / 7, 12 / 7, 2 / 7], [2, 0, 2]],
        knots: [-2, -2, -2, 0, 6, 6, 6], weights: [1, 1.25, 1.75, 1] },
];
let cursor = 0;
let peak = 0;
for (const [id, definition] of definitions.entries()) {
    const source = await createNurbs(module, definition);
    const elevated = await source.elevateDegree();
    const { degree, knots } = elevated.definition();
    assert.equal(degree, definition.degree + 1);
    assert.deepEqual(knots, definition.knots.flatMap((u, i, all) => u === all[i - 1] ? [u] : [u, u]));
    const variants = [source, elevated, await elevated.elevateDegree()];
    if (id === 2) {
        const reduced = await source.removeKnot(0);
        assert.deepEqual(reduced.definition().knots, [-2, -2, -2, 6, 6, 6]);
        assert.deepEqual(reduced.definition().weights, [1, 2, 1]);
        variants.push(reduced);
    } else {
        await assert.rejects(source.removeKnot(0));
    }
    for (const u of [-2, 6, 0.25, Infinity, NaN]) await assert.rejects(source.removeKnot(u));
    assert.deepEqual(source.definition(), definition);
    for (let i = 0; i < 15; ++i) {
        const [caseId, t, ...expected] = rows[cursor++];
        assert.equal(caseId, id);
        assert.equal(expected.length, 9);
        for (const c of variants) {
            const actual = [...c.evaluate(t), ...c.tangent(t), ...c.secondDerivative(t)];
            assert.equal(actual.length, 9);
            for (let j = 0; j < 9; ++j) {
                peak = Math.max(peak, Math.abs(actual[j] - expected[j]));
                assert.ok(peak < 2e-12, `curve ${id}, t=${t}, error=${peak}`);
            }
        }
    }
}
assert.equal(cursor, rows.length);
const unclamped = await createNurbs(module, { degree: 1, points: [[0, 0, 0], [1, 0, 0]], knots: [-1, 0, 1, 2] });
await assert.rejects(unclamped.elevateDegree());
console.log(`NURBS elevation and knot removal: ${cursor} Chrono samples, peak error ${peak}`);
