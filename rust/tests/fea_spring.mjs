// ChElementSpring replayed through WebAssembly from fea-spring.csv.
// Closed-form values: |a - b| <= 1e-11 (1 + |b|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSpring } from "../web/chrono.mjs";

const { spring } = await createSpring(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-spring.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
let compared = 0, worst = 0;
const close = (label, actual, expected) => {
    const error = Math.abs(actual - expected) / (1 + Math.abs(expected));
    compared += 1;
    worst = Math.max(worst, error);
    assert.ok(error <= 1e-11, `${label}: ${actual} vs ${expected}`);
};
const pair = r => [r.slice(0, 3), r.slice(3, 6)];
for (const row of rows.slice(0, 5)) {
    assert.equal(row.length, 144);
    const s = spring(row[0], row[1], pair(row.slice(2, 8)));
    for (let block = 0; block < 3; block++) {
        const at = 27 + 39 * block;
        const r = s.evaluate(pair(row.slice(8, 14)), pair(row.slice(14, 20)), row[at], row[at + 1], row[at + 2]);
        close("force", r.force, row[20]);
        r.forces.forEach((f, i) => close("Fi", f, row[21 + i]));
        r.matrix.forEach((v, i) => close("H", v, row[at + 3 + i]));
    }
}
assert.equal(rows[5][2], 0);
assert.throws(() => spring(rows[5][0], rows[5][1], [[1, 1, 1], [1, 1, 1]]));
assert.throws(() => spring(-1, 0, [[0, 0, 0], [1, 0, 0]]));
const ok = spring(2, 0.1, [[0, 0, 0], [1, 0, 0]]);
assert.throws(() => ok.evaluate([[0, 0, 0], [NaN, 0, 0]], [[0, 0, 0], [0, 0, 0]]));
assert.equal(ok.evaluate([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [0, 0, 0]]).force, 0);
console.log(`spring: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);
