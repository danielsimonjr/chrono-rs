// Replays field-thermo-plastic.csv (the point data of
// ChFEModelThermoDeformation with a plastic stress part, made by
// ChMaterial3DThermalStress::CreateMaterialPointData and committed by
// PointUpdateEndStep and ComputeUpdateEndStep, and the ComputeB of the
// model) through WebAssembly with the tolerances of
// field_thermo_plastic.rs. thermoModel fixes the loads for all steps, so the
// replay covers the six steps before the load is released.
const TOLERANCES = { T: 1e-15, x: 1e-14, dx: 3e-13, v: 5e-13, plastic: 4e-13 };
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat, createNodeField } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { thermoModel } = await createFieldHeat(bytes);
const { thermoStrainMatrix } = await createNodeField(bytes);
const rows = (await readFile(new URL("field-thermo-plastic.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const elements = [...[0, 4].map(i => [0, 4, 6, 2, 1, 5, 7, 3].map(n => n + i)), [10, 8, 9, 12]];
const clamped = [0, 1, 2, 3];
const start = nodes.map((_, i) => (i < 4 ? 350 : 300));
const plastic = { kind: "plastic", young: 2e7, poisson: 0.3, density: 900, yieldStrain: 5e-3 };
const run = (stress, compiledQuirks = true, maxIterations = 10) => thermoModel({ conductivity: 40, specificHeat: 500 }, stress, nodes, elements,
    { temperatures: start, fixed: clamped, heat: [[12, 40]], orders: [[2, 2]], fixedPositions: clamped,
        loads: [[10, [0, -800, 100]]], density: 900, expansion: 2e-4, rest: 300, steps: 6, dt: 0.01, maxIterations,
        tolerance: 1e-6, compiledQuirks });
const expected = rows.filter(r => r[0] === 1);
assert.equal(expected.length, 12);
const states = run(plastic);
assert.equal(states.length, 7);
// CreateMaterialPointData: 6 zeros per integration point (8, 8 and 4) of the plastic part, none for a Neo-Hookean part.
assert.deepEqual(states[0].pointData, [8, 8, 4].map(n => Array.from({ length: n }, () => [0, 0, 0, 0, 0, 0])));
assert.deepEqual(run({ kind: "neohookean", young: 1e7, poisson: 0.3 })[6].pointData, [[], [], []]);
const zero = Array(120).fill(0), x0 = nodes.flat(), t0 = Array(13).fill(300);
const worst = {};
let compared = 0;
const check = (what, row, got, at, base) => {
    const scale = Math.max(...expected.flatMap(r => got.map((_, i) => Math.abs(r[at + i] - base[i]))));
    got.forEach((g, i) => {
        const e = Math.abs(g - row[at + i]) / scale;
        assert.ok(e <= TOLERANCES[what], `step ${row[1]} ${what} ${i}: ${g} vs ${row[at + i]}`);
        worst[what] = Math.max(worst[what] ?? 0, e);
        compared++;
    });
};
states.slice(1).forEach((s, k) => {
    const row = expected[k], points = s.pointData.flat(2);
    assert.deepEqual([s.iterations, Number(s.converged)], [row[3], row[4]]);
    assert.equal(points.length, 120);
    check("T", row, s.temperatures, 5, t0);
    check("x", row, s.positions.flat(), 18, zero);
    check("dx", row, s.positions.flat(), 18, x0);
    check("v", row, s.velocities.flat(), 57, zero);
    check("plastic", row, points, 96, zero);
});
// A step that ends after one solve commits by default the state it reached, and with compiledQuirks the trial of
// its last residual, at the state before the solve; converged steps commit the same data.
assert.notDeepEqual(run(plastic, false, 1)[6].pointData, run(plastic, true, 1)[6].pointData);
assert.deepEqual(run(plastic, false)[6].pointData, states[6].pointData);

const matrices = rows.filter(r => r[0] === 3);
assert.equal(matrices.length, 2);
const triples = v => Array.from({ length: v.length / 3 }, (_, i) => v.slice(3 * i, 3 * i + 3));
for (const row of matrices) {
    const n = row[1], g = triples(row.slice(2, 2 + 3 * n)), f = triples(row.slice(2 + 3 * n, 11 + 3 * n));
    const b = thermoStrainMatrix(g, f).flat();
    assert.equal(b.length, 36 * n);
    b.forEach((v, i) => assert.ok(Math.abs(v - row[11 + 3 * n + i]) <= 1e-15, `ComputeB ${i}`));
    compared += b.length;
    assert.throws(() => thermoStrainMatrix(g, f.slice(1)));
    assert.throws(() => thermoStrainMatrix([[NaN, 0, 0]], f));
    assert.throws(() => thermoStrainMatrix([], f));
}
// The largest and one above.
const eye = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
assert.equal(thermoStrainMatrix(Array(64).fill([1, 2, 3]), eye)[0].length, 256);
assert.throws(() => thermoStrainMatrix(Array(65).fill([1, 2, 3]), eye));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field-thermo-plastic: ${compared} values compared through WebAssembly, largest relative errors ${JSON.stringify(worst)}`);
