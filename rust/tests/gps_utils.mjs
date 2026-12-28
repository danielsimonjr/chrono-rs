// The six ChGPSUtils conversions through Wasm against gps-utils.csv
// (src/tests/rust/gps-utils.sh), within 1e-14 of max(1, |value|); rows whose
// GPS longitude lies more than 180 degrees from the reference are compared
// after shifting the Rust x by whole turns of longitude (see gps_utils.rs). The toGps and fromGps methods of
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
let largest = 0, crossed = 0;
for (const [k, px, py, pz, rx, ry, rz, ...want] of rows) {
    const p = [px, py, pz], r = [rx, ry, rz];
    const got = gps[names[k]](p, r);
    if (k === 0) assert.deepEqual(Array.from(system.toGps(p, r)), got);
    if (k === 1) assert.deepEqual(Array.from(system.fromGps(p, r)), got);
    let compare = got;
    if (k === 1 && Math.abs(px - rx) > 180) {
        // Shift the Rust x by the whole turns between the raw and the short
        // longitude differences, as gps_utils.rs does.
        const cartesian = gps.gpsToCartesian(p, r);
        const turn = 2 * Math.PI * 6371000 * Math.cos(py * Math.PI / 180);
        const turns = Math.round((px - rx - cartesian[0] / turn * 360) / 360);
        assert.notEqual(turns, 0);
        const shifted = [cartesian[0] + turns * turn, cartesian[1], cartesian[2]];
        compare = shifted;
        crossed++;
    }
    compare.forEach((g, i) => { largest = Math.max(largest, Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]))); });
}
assert.ok(largest <= 1e-14, `largest error ${largest}`);
// The previous C++ GPS/ENU behavior remains available under compiledQuirks.
const archived = readFileSync(new URL("gps-utils-legacy.txt", import.meta.url), "utf8").trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(archived.length, 216);
const compiled = await gpsUtils(wasm, { compiledQuirks: true });
let largestCompiled = 0;
for (const [k, px, py, pz, rx, ry, rz, ...want] of archived)
    compiled[names[k]]([px, py, pz], [rx, ry, rz]).forEach((g, i) => {
        largestCompiled = Math.max(largestCompiled, Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i])));
    });
assert.ok(largestCompiled <= 1e-14, `largest compiled error ${largestCompiled}`);
// One wrap only under compiledQuirks (ChGPSUtils.cpp:25-29).
assert.ok(compiled.cartesianToGps([5.7e5, 0, 0], [12.5, 89.5, 0])[0] > 180);
assert.ok(Math.abs(gps.cartesianToGps([5.7e5, 0, 0], [12.5, 89.5, 0])[0]) <= 180);
assert.equal(rows.length, 216);
assert.equal(crossed, 5);
assert.throws(() => gps.cartesianToGps([0, 0, NaN], [0, 0, 0]));
assert.throws(() => gps.enuToGps([0, 0], [0, 0, 0]));
console.log(`gps utils: ${rows.length} rows (${crossed} across the antimeridian), largest relative error ${largest}`);

for (const r of [[-89.4,43.07,260], [179.95,-33.5,12.5]]) {
    const [x,y,z] = r;
    assert.deepEqual(gps.gpsToEnu([...r],r), [0,0,0]);
    assert.deepEqual(gps.enuToGps([0,0,0],r), r);
    assert.deepEqual(gps.gpsToEnu([x,y,z+5],r), [0,0,5]);
    const north = 6371000 * Math.PI / 180000;
    const east = north * Math.cos(y * Math.PI / 180);
    for (const [point, local] of [[[x+.001,y,z],[east,0,0]], [[x,y+.001,z],[0,north,0]]]) {
        gps.gpsToEnu(point,r).forEach((v,i) => assert.ok(Math.abs(v-local[i]) < 1e-7));
        gps.enuToGps(local,r).forEach((v,i) => assert.ok(Math.abs(v-point[i]) < 1e-10));
    }
    assert.deepEqual(r, [x,y,z]);
}
