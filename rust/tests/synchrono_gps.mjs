// SynGPSTools through Wasm against the C++ class (synchrono-gps.csv,
// src/tests/rust/synchrono-gps.sh): points on a sloped terrain and the knots
// and control points of the Bezier paths of both CurveFromGPS overloads.
// Usage: node rust/tests/synchrono_gps.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynGps } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const csv = readFileSync(new URL("synchrono-gps.csv", import.meta.url), "utf8").trim().split("\n");
// As in synchrono_gps.rs: points 1e-11 relative to the value, curves 1e-11 m.
const POINT_TOL = 1e-11;
const CURVE_TOL = 1e-11;

const slope = ([x, y, z]) => 0.5 + 0.01 * x - 0.02 * y + 1e-9 * z;
const gps = await createSynGps(wasm, { lat: 43.0731, lon: -89.4012, alt: 260 });
const path = [[43.0731, -89.4012], [43.0736, -89.4005], [43.0742, -89.4011], [43.0738, -89.402]].map(([lat, lon]) => ({ lat, lon, alt: 0 }));
const two = "4 2\n" + path.map(g => `${g.lat} ${g.lon}\n`).join("");
const three = "3 3\n0 0 0\n10 5 1\n20 0 2\n";
const nine = "3 9\n0 0 0 -1 0 0 1 0 0\n10 5 1 9 5 1 11 5 1\n20 0 2 19 0 2 21 0 2";
const close = `5 2${two.slice(3)}${43.0731 + 4e-7} -89.4012`;
const curves = [
    gps.curveFromGps(path, 0.25, false, slope),
    gps.curveFromGps(path, 0.25, true, slope),
    gps.curveFromGps([...path, { lat: 43.0731 + 4e-7, lon: -89.4012, alt: 0 }], 0, true, slope),
    gps.curveFromGps([...path, { lat: 43.0731, lon: -89.4012, alt: 5 }], 0, true, slope),
    gps.curveFromText(two, 1, true, { terrain: slope }),
    gps.curveFromText(three, 1, true, { terrain: slope }),
    gps.curveFromText(nine, 1, true, { terrain: slope }),
    gps.curveFromText(close, 0, true, { terrain: slope }),
];

let pointErr = 0, curveErr = 0;
for (const row of csv) {
    const [kind, ...rest] = row.split(",");
    const f = rest.map(Number);
    if (kind === "point") {
        const p = gps.toCartesian({ lat: f[0], lon: f[1], alt: f[2] }, f[3], slope);
        p.forEach((a, k) => {
            const e = Math.abs(a - f[4 + k]) / Math.max(Math.abs(f[4 + k]), 1);
            assert.ok(e <= POINT_TOL, `${row}: ${a}`);
            pointErr = Math.max(pointErr, e);
        });
    } else if (kind === "radians") {
        // GPScoord::lat_rad and lon_rad, exactly.
        assert.deepEqual(gps.radians({ lat: f[0], lon: f[1] }), [f[2], f[3]], row);
    } else if (kind === "count") {
        assert.equal(curves[f[0]].length, f[1], row);
        assert.equal(f[2], Number(f[0] !== 0), row);
    } else if (kind === "crossing") {
        const local = await createSynGps(wasm, { lat: f[0], lon: f[1] });
        const [x, y, z] = local.toCartesian({ lat: f[0], lon: f[2] }, 0, p => p[0]);
        assert.ok(Math.abs(x - f[3]) < 1e-5 && y === 0 && z === x, row);
    } else if (kind === "curve") {
        curves[f[0]][f[1]].flat().forEach((a, k) => {
            const e = Math.abs(a - f[2 + k]);
            assert.ok(e <= CURVE_TOL, `${row}: ${a}`);
            curveErr = Math.max(curveErr, e);
        });
    } else assert.fail(row);
}
assert.equal(csv.length, 67);
assert.deepEqual(curves[2], curves[7]);
assert.equal(curves[3].length, 5);
for (const curve of curves.slice(1, 6)) {
    const [a, , out] = curve[0], [b, incoming] = curve.at(-1);
    for (let k = 0; k < 3; k++) assert.ok(Math.abs((out[k] - a[k]) - (b[k] - incoming[k])) < 1e-10);
}
const legacy = await createSynGps(wasm, { lat: 43.0731, lon: -89.4012 }, { compiledQuirks: true });
assert.ok(Math.abs(legacy.toCartesian({ lat: -12.5, lon: 130.25 })[0] - 17841388.887895782) < 1e-6);
assert.equal(legacy.curveFromGps([...path, { ...path[0], alt: 5 }], 0, true, slope).length, 6);
assert.equal(gps.curveFromText(three, 1, true, { compiledQuirks: true }).length, 3);
assert.throws(() => gps.radians({ lat: NaN, lon: 0 }));

// The documented behaviour closes a Bezier file when asked.
assert.equal(gps.curveFromText(three, 0, true).length, 4);
for (const input of [two, three, nine]) {
    assert.deepEqual(gps.curveFromText(input.trimEnd(), 0, true), gps.curveFromText(input.trimEnd() + "\n", 0, true));
}
for (const input of ["0 2", "1 2\n43 -89", "3", "3 2\n43 -89\n43.01\n43 -89",
    "3 2\n43 -89\n43.01 x\n43 -89", "2 2\n43 -89\n43 1abc", "2 2\n43 -89\n43 0x12", nine.slice(0, -2)]) {
    assert.throws(() => gps.curveFromText(input));
}
// Rejections.
assert.throws(() => gps.toCartesian({ lat: 43, lon: NaN }));
assert.throws(() => gps.toCartesian({ lat: 43, lon: -89, alt: NaN }));
assert.throws(() => gps.toCartesian({ lat: 43, lon: -89 }, 0.5, () => NaN));
assert.throws(() => gps.curveFromGps([]));
assert.throws(() => gps.curveFromText("2 4\n0 0 0 0\n1 1 1 1\n"));
assert.throws(() => gps.curveFromText("2 3\n0 0\n"));
console.log(`synchrono-gps (Wasm): ${csv.length} rows, largest point error ${pointErr.toExponential(2)} (relative), curve error ${curveErr.toExponential(2)} m`);

for (const [origin, lon] of [[-172, 8], [8, -172]]) {
    const half = await createSynGps(wasm, { lat: 0, lon: origin });
    assert.ok(half.toCartesian({ lat: 0, lon })[0] * origin < 0);
}
const closedKnots = gps.curveFromText(three + "\n", 0, true);
const archived = closedKnots.length + " 9\n" + closedKnots.map(k => k.flat().join(" ")).join("\n");
assert.deepEqual(gps.curveFromText(archived, 0, true), closedKnots);
for (const input of ["2 2\n43 -89\n43 inf", "3 3\n0 0 0\n\n1 0 0\n2 0 0"]) {
    let queries = 0;
    assert.throws(() => gps.curveFromText(input, 0, false, { terrain: () => ++queries }));
    assert.equal(queries, 0);
}
