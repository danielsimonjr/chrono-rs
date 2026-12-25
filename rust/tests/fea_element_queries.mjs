// Replay of the queries of ChElementShellReissner4, ChElementTetraCorot_10 and ChElementTetraCorot_4_P that the element
// replays leave out, through the Wasm module. Reference: src/tests/rust/fea-element-queries.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCorotationalTetra10, createFeaNodes, createReissnerShell } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const table = (await readFile(new URL("fea-element-queries.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(table.length, 36);
const rows = (code, item) => {
    const out = table.filter(r => r[0] === code && r[1] === item).map(r => r.slice(2));
    assert.ok(out.length > 0);
    return out;
};
// Absolute bounds as in the native replay. Measured: pose 1.1e-15, force 1.2e-10 N (up to 7.0e4 N),
// matrixB 0, points 1.8e-8.
const bounds = { pose: 9e-15, force: 1e-9, matrixB: 1e-14, points: 1.8e-7 };
const largest = {};
function near(name, got, want) {
    assert.equal(got.length, want.length, name);
    for (let i = 0; i < want.length; i++) {
        const e = Math.abs(got[i] - want[i]);
        assert.ok(e <= bounds[name], `${name}[${i}]: ${got[i]} against ${want[i]}`);
        largest[name] = Math.max(largest[name] ?? 0, e);
    }
}
const matrix = ([w, x, y, z]) => [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z),
    1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
const product = (a, b) => a.map((_, k) => [0, 1, 2].reduce((s, m) => s + a[3 * Math.floor(k / 3) + m] * b[3 * m + k % 3], 0));
const four = (v, start, n) => [0, 1, 2, 3].map(i => v.slice(start + n * i, start + n * i + n));
const nodes = v => {
    const [x, q] = [four(v, 0, 3), four(v, 12, 4)];
    return x.map((position, i) => ({ position, rotation: q[i],
        ...(v.length === 52 ? { velocity: four(v, 28, 3)[i], angularVelocity: four(v, 40, 3)[i] } : {}) }));
};

for (let item = 0; item < 2; item++) {
    const instance = await createReissnerShell(source);
    const layers = [[2.1e7, 0.3, 0.04], [2e6, 0.35, 0.02]].slice(0, item + 1).map(([young, poisson, thickness]) =>
        ({ thickness, material: { type: "isotropic", young, poisson, density: 1200 } }));
    const element = instance.element(nodes(rows(1, item)[0]), layers);
    const states = rows(2, item);
    const g = 1 / Math.sqrt(3);
    const places = [[[-g, -g], [g, -g], [g, g], [-g, g]], [[0, 1], [-1, 0], [0, -1], [1, 0]]];
    for (const row of states) {
        const state = nodes(row.slice(1, 53)), r = row.slice(53);
        const p = element.points(state);
        near("pose", matrix(p.averageRotation), matrix(r.slice(0, 4)));
        near("pose", p.gaussPoints.flat(), r.slice(4, 16));
        near("pose", p.nodePoints.flat(), r.slice(16, 28));
        places.forEach((list, k) => list.forEach(([u, v], i) => {
            const s = element.section(state, u, v);
            const [now, first] = [28, 64].map(b => r.slice(b + 72 * k + 9 * i, b + 72 * k + 9 * i + 9));
            near("pose", matrix(s.rotation), now);
            const angle = Math.hypot(...s.rotationVector), f = angle ? Math.sin(angle / 2) / angle : 0.5;
            near("pose", product(matrix([Math.cos(angle / 2), ...s.rotationVector.map(x => x * f)]), first), now);
            const from = element.section(nodes(rows(1, item)[0]), u, v);
            near("pose", s.displacement, s.point.map((x, c) => x - from.point[c]));
        }));
        near("force", element.state(state).forces, r.slice(172));
    }
    for (const row of rows(3, item)) {
        const state = nodes(states[row[0]].slice(1, 53)), r = row.slice(3);
        const s = element.section(state, row[1], row[2], { compiledQuirks: true, incomingVelocity: [1, 2, 3] });
        near("pose", [...s.point, ...s.displacement, ...s.rotationVector, ...s.point, ...s.rotation, ...s.velocity], r);
        const d = element.section(state, row[1], row[2]);
        near("pose", d.velocity.map((x, c) => x + c + 1), r.slice(16));
    }
    const row = rows(4, item)[0];
    const [one, two] = [1, 2].map(s => nodes(states[s].slice(1, 53)));
    assert.equal(element.points(one).easDofs, row[0]);
    element.setAsNeutral(one, { compiledQuirks: true });
    near("force", element.state(one).forces, row.slice(1, 25));
    element.setAsNeutral(one);
    near("force", element.state(two).forces, row.slice(53));
    const collapsed = one.map(n => ({ ...n, position: one[0].position }));
    assert.throws(() => element.setAsNeutral(collapsed));
    assert.throws(() => element.setAsNeutral(one.slice(1)));
    near("force", element.state(two).forces, row.slice(53));
    for (const [u, v] of [[1.01, 0], [0, -2], [NaN, 0]]) assert.throws(() => element.section(one, u, v));
    assert.throws(() => element.section(one, 0, 0, { compiledQuirks: true, incomingVelocity: [NaN, 0, 0] }));
    assert.throws(() => element.points(one.map(n => ({ ...n, rotation: [2, 0, 0, 0] }))));
}

const tetra = await createCorotationalTetra10(source);
for (let item = 0; item < 2; item++) {
    const row = rows(5, item)[0];
    const reference = Array.from({ length: 10 }, (_, i) => row.slice(3 * i, 3 * i + 3));
    const material = { young: 2.1e7, poisson: 0.3, density: 1234, rayleighAlpha: 0.5, rayleighBeta: 0.25 };
    const element = tetra.element(reference, material, { compiledQuirks: true });
    assert.deepEqual(element.material(), material);
    assert.deepEqual([material.young, material.poisson, material.density], row.slice(30, 33));
    const exact = tetra.element(reference, material);
    for (let k = 0; k < 4; k++) {
        const want = row.slice(33 + 180 * k, 213 + 180 * k);
        near("matrixB", element.strainMatrix(k), want);
        if (item === 0) near("points", exact.strainMatrix(k), want);
        else assert.ok(Math.abs(exact.strainMatrix(k)[0] - want[0]) > 1e-3);
    }
    for (const k of [-1, 4, 0.5]) assert.throws(() => element.strainMatrix(k));
    if (item === 0) for (const r of rows(6, 0)) assert.deepEqual(element.shapeFunctions(...r.slice(0, 3)), r.slice(3));
    assert.throws(() => element.shapeFunctions(NaN, 0, 0));
}

const fea = await createFeaNodes(source);
const point = () => fea.node("xyz", [[0, 0, 0]]), field = () => fea.node("xyzP", [[0, 0, 0]]);
[["TetraCorot_4", point, 4], ["TetraCorot_10", point, 10], ["TetraCorot_4_P", field, 4]].forEach(([kind, make, n], k) => {
    const element = fea.element(kind, Array.from({ length: n }, make));
    assert.deepEqual([element.loadableDensity(1234), Number(element.isTetrahedronIntegrationNeeded())], rows(7, k)[0]);
    assert.throws(() => element.loadableDensity(NaN));
});
assert.equal(fea.element("HexaCorot_8", Array.from({ length: 8 }, point)).isTetrahedronIntegrationNeeded(), false);
console.log("fea element queries: 36 rows, largest errors", Object.entries(largest)
    .map(([k, e]) => `${k} ${e.toExponential(1)}`).join(", "));
