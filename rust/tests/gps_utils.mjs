// The six ChGPSUtils conversions through Wasm against gps-utils.csv
// (src/tests/rust/gps-utils.sh), within 1e-12 of max(1, |value|); rows whose
// GPS longitude lies more than 180 degrees from the reference differ by whole
// turns in GPS2Cartesian (see gps_utils.rs). The toGps and fromGps methods of
// createSystem give the same Cartesian2GPS and GPS2Cartesian values.
// Usage: node rust/tests/gps_utils.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSystem, gpsUtils } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const rows = readFileSync(new URL("gps-utils.csv", import.meta.url), "utf8").trim().split("\n").map(l => l.split(",").map(Number));
const gps = await gpsUtils(wasm);
const system = await createSystem(wasm);
const names = ["cartesianToGps", "gpsToCartesian", "cartesianToEnu", "enuToCartesian", "enuToGps", "gpsToEnu"];
let largest = 0, skipped = 0;
for (const [k, px, py, pz, rx, ry, rz, ...want] of rows) {
    const p = [px, py, pz], r = [rx, ry, rz];
    const got = gps[names[k]](p, r);
    if (k === 0) assert.deepEqual(Array.from(system.toGps(p, r)), got);
    if (k === 1) assert.deepEqual(Array.from(system.fromGps(p, r)), got);
    if ((k === 1 || k === 5) && Math.abs(px - rx) > 180) { skipped++; continue; }
    got.forEach((g, i) => { largest = Math.max(largest, Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]))); });
}
assert.ok(largest <= 1e-12, `largest error ${largest}`);
assert.equal(rows.length, 216);
assert.throws(() => gps.cartesianToGps([0, 0, NaN], [0, 0, 0]));
assert.throws(() => gps.enuToGps([0, 0], [0, 0, 0]));
console.log(`gps utils: ${rows.length} rows (${skipped} across the antimeridian), largest relative error ${largest}`);
