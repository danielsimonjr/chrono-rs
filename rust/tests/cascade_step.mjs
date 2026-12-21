// STEPCAF placements and BRepGProp properties from cascade-step.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("../../data/cascade/assembly.stp", import.meta.url), "utf8");
const rows = (await readFile(new URL("cascade-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const shapes = await parseStep(wasm, text);
assert.deepEqual(shapes.map(s => [s.path, s.parent]), [
    ["Assem1", null], ["Assem1/body1", 0], ["Assem1/body2", 0]
]);
const mm = await parseStep(wasm, text.replace("SI_UNIT( $, .METRE. )", "SI_UNIT( .MILLI., .METRE. )"));
const near = (a, b, tolerance = 1e-14) => assert.ok(Math.abs(a - b) < tolerance, a + " vs " + b);
for (const [i, s] of shapes.entries()) {
    const [w, x, y, z] = s.rotation;
    const [a, b, c] = s.position;
    const matrix = [
        1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y), a,
        2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x), b,
        2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y), c
    ];
    matrix.forEach((v, k) => near(v, rows[i][k]));
    for (const offset of [12, 16]) {
        near(s.volume, rows[i][offset], 2e-16);
        s.center.forEach((v, k) => near(v, rows[i][offset + 1 + k], 2e-12));
    }
    near(s.volume, mm[i].volume * 1e9, 1e-16);
    s.center.forEach((v, k) => near(v, mm[i].center[k] * 1e3));
}
for (const bad of [null, "", "x".repeat(2097153), text + "junk", text.replace("#1 =", "#2 ="),
                   text.replace("#108, #48", "#108, #43"), text.replace("TOROIDAL_SURFACE(", "B_SPLINE_SURFACE(")]) {
    await assert.rejects(parseStep(wasm, bad));
}
