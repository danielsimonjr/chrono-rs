// Replays field-newton.csv (ChStaticNonLinearAnalysis and
// ChTimestepperEulerImplicit on a ChFEModelDeformation mesh in a ChSystemNSC
// with ChSolverSparseLU) through WebAssembly, with the tolerances of
// field_newton.rs: 1e-12 for positions and for residuals (relative to E A),
// 1e-11 for displacements and velocities, relative to the largest entry of
// the case; iteration counts and converged flags exactly.
const POSITION = 1e-12;
const STATE = 1e-11;
const SECTION = 0.3 * 0.25;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const source = await readFile(path);
const { newton } = await createFieldStressMaterial(source);
const rows = (await readFile(new URL("field-newton.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 70);
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const id = (i, j, k) => 4 * i + 2 * j + k;
const elements = [0, 1].map(i => [id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0),
    id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)]);
elements.push([id(2, 1, 0), id(2, 0, 0), id(2, 0, 1), 12]);
const fixed = [0, 1, 2, 3];
const cases = [
    [{ kind: "neohookean", young: 1e6, poisson: 0.3, density: 800 },
        { gravity: { acceleration: [0.3, -9.81, 0.5], points: 1 } }, 1e6, 0],
    [{ kind: "parallel", a: { kind: "neohookean", young: 1e7, poisson: 0.3 }, b: { kind: "visconewton", volumetric: 20, deviatoric: 8 } },
        { gravity: { acceleration: [0, -9.81, 0], points: 2 }, density: 900 }, 1e7, 1e-2],
    [{ kind: "stvenant", young: 2e7, poisson: 0.25, density: 7800 },
        { gravity: { acceleration: [0, -9.81, 0], points: 1 }, compiledQuirks: true }, 2e7, 5e-3],
];
const kinds = ["", "static", "residual", "implicit"];
let compared = 0, worst = 0;
cases.forEach(([material, options, young, dt], kase) => {
    const expected = rows.filter(r => r[0] === kase);
    const operations = expected.slice(1).map(r => ({ kind: kinds[r[1]], maxIterations: r[4], tolerance: r[5], dt,
        load: [12, [r[6], r[7], r[8]]] }));
    const first = expected[0];
    const states = newton(material, nodes, elements, { ...options, fixed, loads: [[12, [first[6], first[7], first[8]]]], operations });
    assert.equal(states.length, expected.length);
    const ref = nodes.flat();
    const largest = (lo, hi, base) => Math.max(Number.MIN_VALUE, ...expected.flatMap(r => r.slice(lo, hi).map((v, i) => Math.abs(v - (base ? base[i] : 0)))));
    const sx = largest(12, 51), sdx = largest(12, 51, ref), sv = largest(51, 90), sf = Math.max(largest(90, 129), young * SECTION);
    states.forEach((s, k) => {
        const row = expected[k];
        assert.ok(Math.abs(s.time - row[3]) < 1e-15);
        if (k > 0) {
            assert.equal(s.iterations, row[9], `case ${kase} state ${k} iterations`);
            assert.equal(s.converged, row[10] === 1, `case ${kase} state ${k} converged`);
        }
        const check = (actual, at, scale, tolerance, what) => actual.flat().forEach((a, i) => {
            const error = Math.abs(a - row[at + i]) / scale;
            assert.ok(error <= tolerance, `case ${kase} state ${k} ${what} ${i}: ${a} vs ${row[at + i]}`);
            worst = Math.max(worst, error / tolerance);
            compared += 1;
        });
        check(s.positions, 12, sx, POSITION, "x");
        check(s.positions, 12, sdx, STATE, "dx");
        check(s.velocities, 51, sv, STATE, "v");
        check(s.residual, 90, sf, POSITION, "F");
    });
});
// Rejections: an unknown kind, too many iterations, a strict step that does
// not converge, a zero step, too many operations, too many iterations in all.
const [neo, opts] = cases[2];
const base = { ...opts, fixed, loads: [[12, [0, -5000, 1000]]] };
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: [{ kind: "explicit" }] }));
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: [{ kind: "static", maxIterations: 1001 }] }));
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: [{ kind: "implicitStrict", maxIterations: 1, tolerance: 1e-10, dt: 5e-3 }] }));
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: [{ kind: "implicit", maxIterations: 2, tolerance: 1e-10, dt: 0 }] }));
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: Array(1001).fill({ kind: "static", maxIterations: 1 }) }));
assert.throws(() => newton(neo, nodes, elements, { ...base, operations: Array(11).fill({ kind: "static", maxIterations: 1000 }) }));
// The same strict step with room to converge passes; ten operations of 1000
// iterations are the largest accepted total.
const ok = newton(neo, nodes, elements, { ...base, operations: [{ kind: "implicitStrict", maxIterations: 8, tolerance: 1e-6, dt: 5e-3 }] });
assert.ok(ok[1].converged);
const most = newton(neo, nodes, elements, { ...base, operations: Array(10).fill({ kind: "static", maxIterations: 1000 }) });
assert.equal(most.length, 11);
console.log(`field-newton: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
