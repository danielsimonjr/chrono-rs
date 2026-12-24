// Replays field-point-data.csv (a plastic material whose history lives in
// the point data of each integration point, alone and in parallel with
// ChMaterial3DStressViscoNewton, through the static analyses and the
// implicit Euler steps of a ChFEModelDeformation mesh) through WebAssembly,
// with the tolerances of field_point_data.rs: 1e-12 for positions and for
// residuals (relative to E A), 1e-11 for displacements and velocities,
// 1e-10 for the committed plastic strains, relative to the largest entry of
// the case; iteration counts and converged flags exactly.
const POSITION = 1e-12;
const STATE = 1e-11;
const PLASTIC = 1e-10;
const SECTION = 0.3 * 0.25;
const YOUNG = 2e7;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { newton } = await createFieldStressMaterial(await readFile(path));
// field-plastic-newton.csv holds the same operations with the consistent tangent of the return map, the default;
// the first table keeps the elastic C (elasticTangent).
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const id = (i, j, k) => 4 * i + 2 * j + k;
const elements = [0, 1].map(i => [id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0),
    id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)]);
elements.push([id(2, 1, 0), id(2, 0, 0), id(2, 0, 1), 12]);
const fixed = [0, 1, 2, 3];
const plastic = { kind: "plastic", young: YOUNG, poisson: 0.3, density: 100, yieldStrain: 5e-3 };
const visco = { kind: "visconewton", volumetric: 200, deviatoric: 80 };
const kinds = { 1: "static", 2: "residual", 3: "implicit", 5: "linear", 6: "linearized" };
const gravity = { acceleration: [0, -9.81, 0], points: 1 };
let compared = 0, worst = 0;
for (const [name, elasticTangent] of [["field-point-data.csv", true], ["field-plastic-newton.csv", false]]) {
const rows = await table(name);
assert.equal(rows.length, 65);
const law = { ...plastic, elasticTangent };
const materials = [law, { kind: "parallel", a: law, b: visco }, { kind: "parallel", a: visco, b: law }];
materials.forEach((material, kase) => {
    const expected = rows.filter(r => r[0] === kase);
    const operations = expected.slice(1).map(r => ({ kind: kinds[r[1]], maxIterations: r[4], tolerance: r[5], dt: r[6],
        load: [10, [r[7], r[8], r[9]]] }));
    const states = newton(material, nodes, elements, { gravity, density: 100, fixed, operations, compiledQuirks: true });
    assert.equal(states.length, expected.length);
    const ref = nodes.flat();
    const width = expected[0].length;
    const largest = (lo, hi, base) => Math.max(Number.MIN_VALUE, ...expected.flatMap(r => r.slice(lo, hi).map((v, i) => Math.abs(v - (base ? base[i] : 0)))));
    const sx = largest(12, 51), sdx = largest(12, 51, ref), sv = largest(51, 90), sf = Math.max(largest(90, 129), YOUNG * SECTION);
    const sp = largest(129, width);
    assert.ok(sp > 1e-3, `case ${kase} stays elastic`);
    states.forEach((s, k) => {
        const row = expected[k];
        assert.ok(Math.abs(s.time - row[3]) < 1e-15);
        if (k > 0) {
            assert.equal(s.iterations, row[10], `case ${kase} state ${k} iterations`);
            assert.equal(s.converged, row[11] === 1, `case ${kase} state ${k} converged`);
        }
        const check = (actual, at, scale, tolerance, what) => actual.flat(2).forEach((a, i) => {
            const error = Math.abs(a - row[at + i]) / scale;
            assert.ok(error <= tolerance, `case ${kase} state ${k} ${what} ${i}: ${a} vs ${row[at + i]}`);
            worst = Math.max(worst, error / tolerance);
            compared += 1;
        });
        check(s.positions, 12, sx, POSITION, "x");
        check(s.positions, 12, sdx, STATE, "dx");
        check(s.velocities, 51, sv, STATE, "v");
        check(s.residual, 90, sf, POSITION, "F");
        assert.equal(s.pointData.flat(2).length, width - 129);
        check(s.pointData, 129, sp, PLASTIC, "plastic");
    });
});
}
// Rejections: a plastic material with a zero yield strain or an invalid
// Poisson ratio, an unknown operation kind, and a linearized step of zero.
const options = { gravity, fixed, operations: [{ kind: "linear" }] };
assert.throws(() => newton({ ...plastic, yieldStrain: 0 }, nodes, elements, options));
assert.throws(() => newton({ ...plastic, elasticTangent: 1 }, nodes, elements, options));
assert.throws(() => newton({ ...plastic, poisson: 0.5 }, nodes, elements, options));
assert.throws(() => newton(plastic, nodes, elements, { ...options, operations: [{ kind: "plastic" }] }));
assert.throws(() => newton(plastic, nodes, elements, { ...options, operations: [{ kind: "linearized", dt: 0 }] }));
// A material without plastic parts returns empty point data.
const elastic = newton({ kind: "stvenant", young: YOUNG, poisson: 0.3 }, nodes, elements, options);
assert.ok(elastic.every(s => s.pointData.every(e => e.length === 0)));
console.log(`field-point-data: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
