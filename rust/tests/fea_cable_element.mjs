// ChElementCableANCF replayed through WebAssembly from fea-cable-element.csv.
// Closed-form records: |a - b| <= 1e-11 max|B| (floors E A, 1 and 1/L for
// forces, strains and curvatures near zero). KRM forward differences with
// step h = 1e-8: |a - b| <= 4 (eps / h) max|H|, plus 2 B_IJ in the plane
// normal to the tangent of a straight damped cable, where rounding decides
// the bending direction; see fea_cable_element.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCableElement } from "../web/chrono.mjs";

const cable = await createCableElement(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-cable-element.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 116);
const sections = [
    cable.section(0.02, { young: 2e8, density: 7800 }),
    { area: 3e-4, inertia: 1e-8, young: 1e9, density: 1500, rayleighDamping: 0.2, alpha: 0.05 },
    cable.section(0.05, { young: 5e6, density: 900, alpha: 1e-11 }),
    cable.section(0.01, { alpha: -0.02 }),
];
let compared = 0;
const worst = [0, 0];
const group = (label, actual, expected, tolerance, floor = Number.MIN_VALUE) => {
    assert.equal(actual.length, expected.length, label);
    const scale = Math.max(floor, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        compared += 1;
        worst[0] = Math.max(worst[0], error);
        assert.ok(error <= tolerance, `${label}: ${a} vs ${expected[i]}`);
    });
};
const block = v => [0, 1, 2, 3].map(i => v.slice(3 * i, 3 * i + 3));
const STEP = 1e-8, DIFFERENCE = 4 * Number.EPSILON / STEP;
const add = (a, b) => a.map((x, i) => x + b[i]);
const scaled = (a, f) => a.map(x => x * f);
const norm = a => Math.hypot(...a);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
// Tangent and the bound B_IJ of the curvature-damping term of a straight
// cable, or null when the cable is curved somewhere.
const straightDampingBound = (q, l, section, rFactor) => {
    const root = Math.sqrt(3 / 5);
    const bound = [0, 1, 2, 3].map(() => [0, 0, 0, 0]);
    let tangent;
    for (const [x, w] of [[0.5 * (1 - root), 5 / 18], [0.5, 8 / 18], [0.5 * (1 + root), 5 / 18]]) {
        const { nd, ndd } = cable.shape(x, l);
        const rx = q.reduce((a, p, i) => add(a, scaled(p, nd[i])), [0, 0, 0]);
        const rxx = q.reduce((a, p, i) => add(a, scaled(p, ndd[i])), [0, 0, 0]);
        const speed = norm(rx);
        if (norm(cross(rx, rxx)) / speed ** 3 > 1e-9 / l) return null;
        tangent = scaled(rx, 1 / speed);
        const b = nd.map((n, i) => (Math.abs(n) * norm(rxx) + speed * Math.abs(ndd[i])) / speed ** 3);
        const scale = Math.abs(rFactor * section.alpha) * section.young * section.inertia * l * w;
        for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) bound[i][j] += scale * b[i] * b[j];
    }
    return { tangent, bound };
};
const krm = (label, actual, expected, straight) => {
    assert.equal(actual.length, 144, label);
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    const step = DIFFERENCE * scale;
    const diff = (i, j) => actual[12 * i + j] - expected[12 * i + j];
    for (let i = 0; i < 12; i++) for (let j = 0; j < 12; j++) {
        const allowance = straight ? 2 * straight.bound[Math.floor(i / 3)][Math.floor(j / 3)] : 0;
        const error = Math.abs(diff(i, j));
        compared += 1;
        if (allowance === 0) worst[1] = Math.max(worst[1], error / scale);
        assert.ok(error <= step + allowance, `${label} (${i}, ${j}): ${actual[12 * i + j]} vs ${expected[12 * i + j]}`);
    }
    if (!straight) return;
    const t = straight.tangent;
    for (let bi = 0; bi < 4; bi++) for (let bj = 0; bj < 4; bj++) for (let c = 0; c < 3; c++) {
        const right = [0, 1, 2].reduce((a, d) => a + diff(3 * bi + c, 3 * bj + d) * t[d], 0);
        const left = [0, 1, 2].reduce((a, d) => a + t[d] * diff(3 * bi + d, 3 * bj + c), 0);
        for (const value of [right, left]) {
            compared += 1;
            worst[1] = Math.max(worst[1], Math.abs(value) / scale);
            assert.ok(Math.abs(value) <= 2 * step, `${label} block (${bi}, ${bj}) ${c}: ${value}`);
        }
    }
};
const stateOf = (c, s) => rows.find(r => r[0] === 1 && r[1] === c && r[2] === s);
// One element per case; the reference is the state-0 record of the case.
const elements = [];
const use = c => (elements[c] ??= cable.element(sections[c], block(stateOf(c, 0).slice(3, 15))));
for (const row of rows) {
    const [kind, c] = row;
    const e = use(c);
    if (kind === 0) {
        group("length", [e.restLength], [row[2]], 1e-11);
        // ChElementBeam::GetMass: length times area times density.
        group("totalMass", [e.totalMass], [row[2] * row[3]], 1e-11);
        group("M", e.mass, row.slice(4, 148), 1e-11);
        group("Fg", e.gravity([0.2, -9.81, 0.3]), row.slice(148, 160), 1e-11);
    } else if (kind === 1) {
        const q = block(row.slice(3, 15)), v = block(row.slice(15, 27));
        group("Fi", e.forces(q, v), row.slice(27, 39), 1e-11, sections[c].young * sections[c].area);
        [[1, 0, 0], [0.3, 0.7, 0.2]].forEach(([kf, rf, mf], k) => {
            const straight = e.usesDamping && rf !== 0
                ? straightDampingBound(q, e.restLength, sections[c], rf) : null;
            krm(`H case ${c} state ${row[2]}`, e.krm(q, v, kf, rf, mf), row.slice(39 + 144 * k, 183 + 144 * k),
                straight);
        });
    } else if (kind === 2) {
        const st = stateOf(c, row[2]);
        const s = e.section(row[3], block(st.slice(3, 15)), block(st.slice(15, 27)));
        group("point", s.point, row.slice(4, 7), 1e-11);
        group("rotation", s.rotation, row.slice(7, 11), 1e-11);
        group("velocity", s.velocity, row.slice(11, 14), 1e-11);
        // EvaluateSectionDisplacement: zero for the cable, as in C++.
        assert.deepEqual(s.displacement, [[0, 0, 0], [0, 0, 0]]);
        group("strain", [s.strain], [row[14]], 1e-11, 1);
        group("curvature", [s.curvature], [row[15]], 1e-11, 1 / e.restLength);
    } else if (kind === 3) {
        const f = row.slice(3, 6);
        const line = e.load(row[2], f), volume = e.load(row[2], f, true);
        group("Qi", [...line.forces, line.detJ], row.slice(6, 19), 1e-11);
        group("Qv", [...volume.forces, volume.detJ], row.slice(19, 32), 1e-11);
    } else {
        const s = cable.shape(row[2], e.restLength);
        group("shape", [...s.n, ...s.nd, ...s.ndd], row.slice(3, 15), 1e-11);
    }
}
assert.equal(elements[3].usesDamping, true);
assert.equal(elements[2].usesDamping, false);
const r = [[0, 0, 0], [1, 0, 0], [1, 0, 0], [1, 0, 0]];
assert.throws(() => cable.element({ ...sections[0], area: 0 }, r));
assert.throws(() => cable.element({ ...sections[0], density: -1 }, r));
assert.throws(() => cable.element({ ...sections[0], extra: 1 }, r));
assert.throws(() => cable.element(sections[0], [[0, 0, 0], [1, 0, 0], [0, 0, 0], [1, 0, 0]]));
assert.throws(() => cable.section(0));
const ok = cable.element(sections[0], r);
assert.throws(() => ok.section(1.5, r, r));
assert.throws(() => ok.krm(r, r, NaN));
assert.throws(() => ok.forces(r, [[0, 0, 0]]));
assert.deepEqual(ok.forces(r, [[0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]]), Array(12).fill(0));
// Two elements of one instance keep their own section and reference.
const g = [0.2, -9.81, 0.3];
const before = ok.gravity(g);
const other = cable.element(sections[1], [[0, 0, 0], [1, 0, 0], [2, 0, 0], [1, 0, 0]]);
assert.notDeepEqual(other.gravity(g), before);
assert.deepEqual(ok.gravity(g), before);
assert.deepEqual(ok.forces(r, r.map(() => [0, 0, 0])), Array(12).fill(0));
console.log(`cable element: ${compared} values compared through WebAssembly, largest scaled error ${worst[0].toExponential(2)} (closed form), ${worst[1].toExponential(2)} (KRM outside the bending direction)`);
