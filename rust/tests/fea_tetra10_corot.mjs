// ChElementTetraCorot_10 replayed through WebAssembly from
// fea-tetra10-corot.csv with compiledQuirks. Groups are compared relative
// to their largest entry, |a - b| <= 1e-11 max|B|, with the floors of
// fea_tetra10_corot.rs (strain 1e-4, stress E 1e-4, force E V^(2/3) 1e-4).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCorotationalTetra10 } from "../web/chrono.mjs";

const tetra = await createCorotationalTetra10(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-tetra10-corot.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 15);
let compared = 0, worst = 0;
const group = (label, actual, expected, floor = Number.MIN_VALUE) => {
    assert.equal(actual.length, expected.length, label);
    const scale = Math.max(floor, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        compared += 1;
        worst = Math.max(worst, error);
        assert.ok(error <= 1e-11, `${label}: ${a} vs ${expected[i]}`);
    });
};
const points = v => Array.from({ length: 10 }, (_, i) => v.slice(3 * i, 3 * i + 3));
let e, young;
for (const row of rows) {
    if (row[0] === 0) {
        const [, , E, poisson, density, rayleighAlpha, rayleighBeta] = row;
        young = E;
        e = tetra.element(points(row.slice(7, 37)), { young, poisson, density, rayleighAlpha, rayleighBeta },
                          { compiledQuirks: true });
        group("volume", [e.volume], [row[37]]);
        group("K", e.stiffness, row.slice(38, 938));
        const l = e.load(0.2, 0.3, 0.1, [1, -2, 3]);
        group("Qi", [...l.forces, l.detJ], row.slice(948, 979));
        continue;
    }
    const p = points(row.slice(3, 33)), v = points(row.slice(33, 63));
    const s = e.state(p, v, 0.5, 0.3, 2);
    group("A", s.rotation, row.slice(63, 72));
    group("Fi", s.forces, row.slice(72, 102), young * e.volume ** (2 / 3) * 1e-4);
    group("H", s.matrix, row.slice(102, 1002));
    for (const [k, [r, q, t]] of [[0, [0.1381966, 0.1381966, 0.1381966]], [1, [0.5, 0.5, 0]]]) {
        const at = 1002 + 12 * k, st = e.strain(p, r, q, t);
        group("strain", st.strain, row.slice(at, at + 6), 1e-4);
        group("stress", st.stress, row.slice(at + 6, at + 12), young * 1e-4);
    }
}
const ref = points(rows[0].slice(7, 37));
const steel = { young: 2e9, poisson: 0.3, density: 7800 };
assert.throws(() => tetra.element(ref, { ...steel, poisson: 0.5 }));
assert.throws(() => tetra.element(ref, { ...steel, extra: 1 }));
assert.throws(() => tetra.element(ref.slice(0, 9), steel));
const ok = tetra.element(ref, steel);
assert.throws(() => ok.strain(ref, 0.6, 0.6, 0.6));
assert.throws(() => ok.state(ref, ref, NaN));
assert.ok(ok.state(ref, ref.map(() => [0, 0, 0])).forces.every(f => Math.abs(f) < 1e-3));
// Two elements of one instance keep their own material and reference.
const before = ok.state(ref, ref.map(() => [0, 0, 0]), 1, 0, 1);
const other = tetra.element(ref.map(([x, y, z]) => [2 * x, 2 * y, 2 * z]), { ...steel, density: 1 });
assert.notDeepEqual(other.state(ref, ref.map(() => [0, 0, 0]), 1, 0, 1), before);
assert.deepEqual(ok.state(ref, ref.map(() => [0, 0, 0]), 1, 0, 1), before);
assert.equal(ok.volume, tetra.element(ref, steel).volume);
console.log(`tetra10 corotational: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);
