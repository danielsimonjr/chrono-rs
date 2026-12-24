// Replays dem-restitution.csv through Wasm: beta of the material-based DEM
// law from the float lines of ChDemSMC.cuh and ChDemBoundaryConditions.cuh,
// tolerance one float ulp (the port repeats the float operations).
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { demRestitutionBeta } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const text = await readFile(new URL("dem-restitution.csv", import.meta.url), "utf8");
const bits = x => new Uint32Array(new Float32Array([x]).buffer)[0];
const ulps = (a, b) => {
    assert.equal(Math.fround(a), a);
    return Math.abs(bits(a) - bits(b));
};
let rows = 0, largest = 0;
for (const line of text.trim().split("\n")) {
    const [e, pair, wall] = line.split(",").map(Number);
    const [p, w] = [await demRestitutionBeta(module, e), await demRestitutionBeta(module, e, { boundary: true })];
    const error = Math.max(ulps(p, pair), ulps(w, wall));
    assert.ok(error <= 1, `${line}: ${p} ${w}`);
    largest = Math.max(largest, error);
    rows++;
}
assert.equal(rows, 207);
for (const bad of [-0.1, 1.5, NaN]) await assert.rejects(demRestitutionBeta(module, bad), RangeError);
await assert.rejects(demRestitutionBeta(module, 0.5, { boundary: 1 }), RangeError);
console.log(`dem_restitution.mjs: ${rows} rows, largest error ${largest} float ulp`);
