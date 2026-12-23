// Replay fea-ffrf-rotation.csv (ChFfrfRotation.h) through WebAssembly; see fea_ffrf_rotation.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { ffrfRotationMaps } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-ffrf-rotation.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 42);
// Relative to values above 1, as in the native replay: near 2 pi the coefficients grow to about 1e3.
const TOLERANCE = 1e-11;
let worst = 0;
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 24);
    const r = await ffrfRotationMaps(module, row.slice(1, 4));
    const actual = [r.a, r.b, ...r.skew, ...r.inverseLeft];
    actual.forEach((x, k) => {
        const e = row[k + 4], error = Math.abs(x - e) / Math.max(Math.abs(e), 1);
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `row ${i} column ${k + 4}: ${x} vs ${e}`);
    });
}
await assert.rejects(ffrfRotationMaps(module, [NaN, 0, 0]));
await assert.rejects(ffrfRotationMaps(module, [0, 0]));
console.log(`fea_ffrf_rotation: ${rows.length} rows, largest error ${worst.toExponential(2)}`);
