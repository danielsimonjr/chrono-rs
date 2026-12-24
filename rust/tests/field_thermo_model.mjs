// Replays field-thermo-model.csv (ChFEModelThermal and
// ChFEModelThermoDeformation with ChTimestepperEulerImplicit) through
// WebAssembly, with the tolerances of field_thermo_model.rs: 1e-12 for
// temperatures, positions and residuals (heat relative to k · 100 K · 1 m,
// forces to E A), 1e-11 for temperature changes, displacements and
// velocities, relative to the largest entry of the case; iteration counts
// and converged flags exactly.
const POSITION = 1e-12;
const STATE = 1e-11;
const SECTION = 0.3 * 0.25;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { model, thermoModel } = await createFieldHeat(await readFile(path));
const rows = (await readFile(new URL("field-thermo-model.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 21 + 31 + 3 + 11);
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const id = (i, j, k) => 4 * i + 2 * j + k;
const elements = [0, 1].map(i => [id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0),
    id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)]);
elements.push([10, 8, 9, 12]);
const clamped = [0, 1, 2, 3];
const start = boundary => nodes.map((_, i) => clamped.includes(i) ? boundary : 300);
let compared = 0, worst = 0;
const largest = (rs, lo, hi, base) => Math.max(Number.MIN_VALUE,
    ...rs.flatMap(r => r.slice(lo, hi).map((v, i) => Math.abs(v - (base ? base[i] : 0)))));
const compare = (actual, row, at, scale, tolerance, what, base = 0) => actual.flat().forEach((a, i) => {
    const error = Math.abs((a - base) - (row[at + i] - base)) / scale;
    assert.ok(error <= tolerance, `${what} ${i}: ${a} vs ${row[at + i]}`);
    worst = Math.max(worst, error / tolerance);
    compared += 1;
});
const replay = (expected, states, heatScale, mechanics) => {
    assert.equal(states.length, expected.length);
    const st = largest(expected, 6, 19), sdt = largest(expected, 6, 19, new Array(13).fill(300));
    const sq = Math.max(largest(expected, 19, 32), heatScale);
    states.forEach((s, k) => {
        const row = expected[k], what = `case ${row[0]} step ${row[2]}`;
        assert.ok(Math.abs(s.time - row[3]) < 1e-12, what);
        if (k > 0) {
            assert.equal(s.iterations, row[4], `${what} iterations`);
            assert.equal(s.converged, row[5] === 1, `${what} converged`);
        }
        compare(s.temperatures, row, 6, st, POSITION, `${what} T`);
        compare(s.temperatures, row, 6, sdt, STATE, `${what} dT`, 300);
        compare(s.heat, row, 19, sq, POSITION, `${what} Q`);
        if (mechanics) {
            const sx = largest(expected, 32, 71), sdx = largest(expected, 32, 71, nodes.flat());
            const sv = largest(expected, 71, 110), sf = Math.max(largest(expected, 110, 149), 1e7 * SECTION);
            compare(s.positions, row, 32, sx, POSITION, `${what} x`);
            s.positions.flat().forEach((a, i) => {
                const error = Math.abs(a - row[32 + i]) / sdx;
                assert.ok(error <= STATE, `${what} dx ${i}`);
            });
            compare(s.velocities, row, 71, sv, STATE, `${what} v`);
            compare(s.residual, row, 110, sf, POSITION, `${what} F`);
        }
    });
};
const thermal = { density: 7800, conductivity: [[250, 40], [350, 55], [450, 50]], specificHeat: [[250, 450], [380, 520], [500, 500]] };
replay(rows.filter(r => r[0] === 0), model(thermal, nodes, elements, { temperatures: start(400), fixed: clamped,
    heat: [[12, 80]], orders: [[2, 2]], steps: 20, dt: 30, maxIterations: 10, tolerance: 1e-7 }), 55 * 100, false);
const neo = { kind: "neohookean", young: 1e7, poisson: 0.3 };
const coupled = (stress, steps, maxIterations, tolerance) => thermoModel({ conductivity: 40, specificHeat: 500 }, stress,
    nodes, elements, { temperatures: start(350), fixed: clamped, heat: [[12, 40]], orders: [[2, 2]], fixedPositions: clamped,
        loads: [[12, [0, -50, 20]]], gravity: { acceleration: [0, -9.81, 0], points: 1 }, density: 900, expansion: 2e-4,
        rest: 300, steps, dt: 0.05, maxIterations, tolerance });
replay(rows.filter(r => r[0] === 1 && r[1] !== 5), coupled(neo, 30, 10, 1e-6), 40 * 100, true);
const visco = { kind: "parallel", a: neo, b: { kind: "visconewton", volumetric: 20, deviatoric: 8 } };
replay(rows.filter(r => r[0] === 2), coupled(visco, 10, 6, 1e-10), 40 * 100, true);
// Rejections: a node index out of range, a missing temperature, too many
// iterations in all, a zero step, a strict step that does not converge.
const base = { temperatures: start(400), fixed: clamped, steps: 1, dt: 30 };
assert.throws(() => model(thermal, nodes, [[0, 1, 2, 13]], base));
assert.throws(() => model(thermal, nodes, elements, { ...base, temperatures: [300] }));
assert.throws(() => model(thermal, nodes, elements, { ...base, steps: 11, maxIterations: 1000 }));
assert.throws(() => model(thermal, nodes, elements, { ...base, dt: 0 }));
assert.throws(() => model(thermal, nodes, elements, { ...base, maxIterations: 1, tolerance: 1e-12, acceptTerminated: false }));
assert.throws(() => thermoModel(thermal, { kind: "rubber" }, nodes, elements, base));
// The largest accepted total runs: 10 steps of 1000 iterations.
assert.equal(model(thermal, nodes, elements, { ...base, steps: 10, maxIterations: 1000 }).length, 11);
console.log(`field-thermo-model: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
