// ChElementCableANCF replayed through WebAssembly from fea-cable-element.csv.
// Closed-form records: |a - b| <= 1e-11 max|B| (floors E A, 1 and 1/L for
// forces, strains and curvatures near zero). KRM forward differences with
// step 1e-8: |a - b| <= 1e-6 max|H|; see fea_cable_element.rs.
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
        const slot = tolerance === 1e-11 ? 0 : 1;
        worst[slot] = Math.max(worst[slot], error);
        assert.ok(error <= tolerance, `${label}: ${a} vs ${expected[i]}`);
    });
};
const block = v => [0, 1, 2, 3].map(i => v.slice(3 * i, 3 * i + 3));
const stateOf = (c, s) => rows.find(r => r[0] === 1 && r[1] === c && r[2] === s);
// One element per case; the reference is the state-0 record of the case.
const elements = [];
const use = c => (elements[c] ??= cable.element(sections[c], block(stateOf(c, 0).slice(3, 15))));
for (const row of rows) {
    const [kind, c] = row;
    const e = use(c);
    if (kind === 0) {
        group("length", [e.restLength], [row[2]], 1e-11);
        group("M", e.mass, row.slice(4, 148), 1e-11);
        group("Fg", e.gravity([0.2, -9.81, 0.3]), row.slice(148, 160), 1e-11);
    } else if (kind === 1) {
        const q = block(row.slice(3, 15)), v = block(row.slice(15, 27));
        group("Fi", e.forces(q, v), row.slice(27, 39), 1e-11, sections[c].young * sections[c].area);
        group("H", e.krm(q, v, 1, 0, 0), row.slice(39, 183), 1e-6);
        group("H", e.krm(q, v, 0.3, 0.7, 0.2), row.slice(183, 327), 1e-6);
    } else if (kind === 2) {
        const st = stateOf(c, row[2]);
        const s = e.section(row[3], block(st.slice(3, 15)), block(st.slice(15, 27)));
        group("point", s.point, row.slice(4, 7), 1e-11);
        group("rotation", s.rotation, row.slice(7, 11), 1e-11);
        group("velocity", s.velocity, row.slice(11, 14), 1e-11);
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
console.log(`cable element: ${compared} values compared through WebAssembly, largest scaled error ${worst[0].toExponential(2)} (closed form), ${worst[1].toExponential(2)} (KRM)`);
