// Replay fea-rotutils.csv (ChRotUtils.h) through WebAssembly; see fea_rotutils.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRotationUtils } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-rotutils.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 125);
// Closed forms and nine-term series, as in the native replay.
const TOLERANCE = 1e-11;
const utils = await createRotationUtils(module);
let worst = 0;
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 106);
    assert.equal(row[0], i);
    const r = utils.evaluate(row.slice(1, 4), [0.3, -0.7, 1.1]);
    const actual = [...r.coefficients.flat(), r.cStar, ...r.eStar, ...r.rot, ...r.drot, ...r.rotAndDrot.flat(),
        ...r.drotInverseTranspose, ...r.drotInverse, ...r.vecRot, ...r.elle, ...row.slice(94, 103),
        ...utils.vecRot(row.slice(94, 103))];
    assert.equal(actual.length, 102);
    actual.forEach((x, k) => {
        const error = Math.abs(x - row[k + 4]);
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `row ${i} column ${k + 4}: ${x} vs ${row[k + 4]}`);
    });
}
assert.throws(() => utils.evaluate([NaN, 0, 0]));
assert.throws(() => utils.vecRot([1, 0, 0, 0, 1, 0, 0, 0]));
assert.throws(() => utils.vecRot([1, 0, 0, 0, 1, 0, 0, 0, Infinity]));
console.log(`fea_rotutils: ${rows.length} rows, largest error ${worst.toExponential(2)}`);
