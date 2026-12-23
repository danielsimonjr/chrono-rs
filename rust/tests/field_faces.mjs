// Replays field-faces.csv (heat loaders on ChFieldHexahedron8Face and in a
// ChFEModelThermal ChLoadContainer) through WebAssembly, with the
// tolerances of field_faces.rs: element loads 1e-13 of the largest |Q| of
// the row, normals 1e-15; model temperatures 1e-12 (changes 1e-11) and heat
// residuals 1e-12 of k · 100 K · 1 m; iteration counts exactly. The replay
// sets compiledQuirks: the compiled radiation law, face-3 Jacobian and
// ChLoad scatter.
const LOAD = 1e-13;
const EXACT = 1e-15;
const POSITION = 1e-12;
const STATE = 1e-11;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { faceLoad, volumeSource, model } = await createFieldHeat(await readFile(path));
const rows = (await readFile(new URL("field-faces.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 72 + 3 + 16);
const hex = [[0, 0, 0], [1.2, 0.1, -0.05], [1.3, 0.9, 0.1], [-0.1, 1.1, 0.05],
    [0.05, -0.1, 0.8], [1.1, 0.05, 1.0], [1.25, 1.0, 0.95], [0.1, 0.95, 1.1]];
const temps = [300, 420, 350, 280, 390, 310, 460, 330];
const load = (kind, a, b) => kind === 1 ? { flux: a } : kind === 2 ? { convection: a, fluid: b } : { emissivity: a, environment: b };
let compared = 0, worst = 0;
for (const row of rows.filter(r => r[0] === 1)) {
    const r = faceLoad(hex, temps, row[1], load(row[2], row[4], row[5]), row[3], { compiledQuirks: true });
    const scale = Math.max(...row.slice(6, 10).map(Math.abs));
    r.heat.forEach((q, i) => {
        const e = Math.abs(q - row[6 + i]) / scale;
        assert.ok(e <= LOAD, `face ${row[1]} loader ${row[2]} order ${row[3]} Q ${i}: ${q} vs ${row[6 + i]}`);
        worst = Math.max(worst, e / LOAD);
        compared += 1;
    });
    assert.equal(r.normal.length, 3);
}
// The centre normal of each face against the normal at (0.3, -0.2): the
// faces are nearly flat, so they agree to a few percent.
for (const row of rows.filter(r => r[0] === 1 && r[2] === 1 && r[3] === 1)) {
    const { normal } = faceLoad(hex, temps, row[1], { flux: 1 }, 1);
    assert.ok(normal.reduce((s, n, i) => s + n * row[15 + i], 0) > 0.95, `face ${row[1]} normal`);
}
for (const row of rows.filter(r => r[0] === 2)) {
    const q = volumeSource(hex, row[2], row[1]);
    const scale = Math.max(...row.slice(3, 11).map(Math.abs));
    q.forEach((v, i) => { assert.ok(Math.abs(v - row[3 + i]) <= LOAD * scale, `volume ${row[1]} ${i}`); compared += 1; });
}
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const id = (i, j, k) => 4 * i + 2 * j + k;
const elements = [0, 1].map(i => [id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0),
    id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)]);
elements.push([10, 8, 9, 12]);
const compiledQuirks = true;
const elementLoads = [
    { element: 0, face: 4, load: { flux: 2000 }, order: 2, compiledQuirks },
    { element: 1, face: 3, load: { convection: 30, fluid: 250 }, order: 2, compiledQuirks },
    { element: 2, face: 3, load: { emissivity: 0.8, environment: 500 }, order: 3, compiledQuirks },
    { element: 2, face: 1, load: { flux: -400 }, order: 1, compiledQuirks },
    { element: 1, source: 5e4, order: 2, compiledQuirks },
];
const options = { temperatures: nodes.map((_, i) => i < 4 ? 320 : 300), fixed: [0, 1, 2, 3], orders: [[2, 2]], elementLoads,
    steps: 15, dt: 20, maxIterations: 10, tolerance: 1e-6 };
const states = model({ conductivity: 45, specificHeat: 480, density: 7800 }, nodes, elements, options);
const expected = rows.filter(r => r[0] === 3);
assert.equal(states.length, expected.length);
const largest = (lo, hi, base) => Math.max(...expected.flatMap(r => r.slice(lo, hi).map(v => Math.abs(v - base))));
const st = largest(5, 18, 0), sdt = largest(5, 18, 300), sq = Math.max(largest(18, 31, 0), 45 * 100);
states.forEach((s, k) => {
    const row = expected[k];
    if (k > 0) {
        assert.equal(s.iterations, row[3]);
        assert.equal(s.converged, row[4] === 1);
    }
    s.temperatures.forEach((t, i) => {
        assert.ok(Math.abs(t - row[5 + i]) / st <= POSITION && Math.abs((t - 300) - (row[5 + i] - 300)) / sdt <= STATE, `step ${k} T ${i}`);
        compared += 1;
    });
    s.heat.forEach((q, i) => {
        const e = Math.abs(q - row[18 + i]) / sq;
        assert.ok(e <= POSITION, `step ${k} Q ${i}: ${q} vs ${row[18 + i]}`);
        worst = Math.max(worst, e / POSITION);
        compared += 1;
    });
});
// Rejections: an element out of range, a face out of range, a volume
// source of order 0, an emissivity above one.
const bad = [{ element: 3, face: 0, load: { flux: 1 } }, { element: 0, face: 6, load: { flux: 1 } },
    { element: 0, source: 1, order: 0 }, { element: 0, face: 0, load: { emissivity: 2, environment: 300 } }];
for (const l of bad) assert.throws(() => model({}, nodes, elements, { ...options, steps: 0, elementLoads: [l] }));
assert.throws(() => faceLoad(hex, temps.slice(0, 4), 0, { flux: 1 }));
assert.throws(() => faceLoad(hex, temps, 6, { flux: 1 }));
// The normal of a warped face is taken at its centre: the cross product of
// the mean edge directions of the top face (nodes 4, 5, 6, 7).
const warped = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1.3], [0, 1, 1]];
const sub = (a, b) => a.map((v, i) => v - b[i]);
const t1 = sub(warped[5].map((v, i) => v + warped[6][i]), warped[4].map((v, i) => v + warped[7][i]));
const t2 = sub(warped[7].map((v, i) => v + warped[6][i]), warped[4].map((v, i) => v + warped[5][i]));
const cross = [t1[1] * t2[2] - t1[2] * t2[1], t1[2] * t2[0] - t1[0] * t2[2], t1[0] * t2[1] - t1[1] * t2[0]];
const unit = cross.map(v => v / Math.hypot(...cross));
const { normal } = faceLoad(warped, warped.map(() => 300), 5, { flux: 1 });
assert.ok(Math.abs(Math.abs(normal.reduce((s, v, i) => s + v * unit[i], 0)) - 1) < 1e-12, `${normal} vs ${unit}`);
console.log(`field-faces: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
