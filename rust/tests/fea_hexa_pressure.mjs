// ChLoaderPressure on ChHexahedronFace in a stepped mesh of hexahedra,
// replayed through WebAssembly from fea-hexa-pressure.csv (see
// fea_hexa_pressure.rs). Tolerances match the native test: 1e-9 scaled by
// (1 + |expected|) for positions and velocities, 1e-12 for the exact load
// against a quarter of the compiled one on rectangular faces.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHexahedra } from "../web/chrono.mjs";

const TOLERANCE = 1e-9;
const EXACT_TOLERANCE = 1e-12;
const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("fea-hexa-pressure.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 41);
const S = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1],
    [0, -1, -1], [1, 0, -1], [0, 1, -1], [-1, 0, -1], [0, -1, 1], [1, 0, 1], [0, 1, 1], [-1, 0, 1],
    [-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]];
const LOADS = [[1, 1, 3, 2], [1, 5, -2, 2], [2, 2, 4, 3], [2, 4, 1.5, 3]];
const skew = ([x, y, z]) => [1.2 * x + 0.15 * y - 0.05 * z + 0.04 * y * z + 0.5,
    0.9 * y + 0.1 * x + 0.03 * z * x - 0.2, 1.1 * z - 0.12 * x + 0.06 * x * y + 0.1];
const material = { young: 2e4, poisson: 0.3, density: 1, alpha: 0.1, beta: 0.002 };

async function build(shape, scale, options) {
    const hexa = await createHexahedra(wasm);
    const m = hexa.mesh([0, 0, -9.81]);
    m.setCompiledQuirks(true);
    for (let i = 0; i <= 2; i++) for (let j = 0; j <= 1; j++) for (let k = 0; k <= 1; k++) m.addNode(shape([i, j, k]), i === 0);
    const half = s => (1 + s) / 2;
    for (let e = 0; e < 2; e++)
        m.addElement("hexa8", S.slice(0, 8).map(s => ((e + half(s[0])) * 2 + half(s[1])) * 2 + half(s[2])), material);
    m.addElement("hexa20", S.map(s => m.addNode(shape([half(s[0]), half(s[1]) + 3, half(s[2])]), s[0] === -1)), material);
    if (options) LOADS.forEach(([e, f, p, n]) => m.addFacePressure(e, f, scale * p, n, options));
    return m;
}
const flat = m => m.state().nodes.flatMap(n => [...n.position, ...n.velocity]);
let worst = 0;
function compare(label, actual, expected, tolerance) {
    assert.equal(actual.length, expected.length, label);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / (1 + Math.abs(expected[i]));
        assert.ok(error <= tolerance, `${label}[${i}]: ${a} vs ${expected[i]} (${error})`);
        worst = Math.max(worst, error);
    });
}
const statics = await build(skew, 1, { chrono: true });
statics.solveStatic();
compare("static", flat(statics), rows[0].slice(3), TOLERANCE);
for (const [run, stiff] of [[1, false], [2, true]]) {
    const m = await build(skew, 1, { stiff, chrono: true });
    for (const row of rows.filter(r => r[0] === run)) {
        m.step(0.01);
        assert.ok(Math.abs(m.state().time - row[2]) < 1e-15);
        compare(`run ${run} step ${row[1]}`, flat(m), row.slice(3), TOLERANCE);
    }
}
const replayed = worst;
const box = p => p;
for (const solve of [m => m.solveStatic(), m => m.step(0.01)]) {
    const exact = await build(box, 4, {}), compiled = await build(box, 1, { chrono: true });
    solve(exact);
    solve(compiled);
    compare("exact", flat(exact), flat(compiled), EXACT_TOLERANCE);
}
const m = await build(skew, 1, null);
for (const [e, f, p, n, o] of [[3, 0, 1, 2, {}], [0, 6, 1, 2, {}], [0, 0, NaN, 2, {}], [0, 0, 1, 0, {}], [0, 0, 1, 65, {}],
    [0, 0, 1, 2, { stiff: 1 }], [-1, 0, 1, 2, {}], [0, 0.5, 1, 2, {}]])
    assert.throws(() => m.addFacePressure(e, f, p, n, o), RangeError);
assert.equal(m.addFacePressure(2, 5, 1, 10, { stiff: true }), 0);
console.log(`fea_hexa_pressure.mjs: ok, largest scaled error ${replayed.toExponential(2)}`);
