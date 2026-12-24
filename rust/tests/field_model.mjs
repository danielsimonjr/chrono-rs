// Replays field-model.csv (ChFEModelDeformation over a mesh in a ChSystemNSC
// with ChSolverSparseLU) through WebAssembly, with the tolerances of
// field_model.rs: 1e-12 for positions and for residuals (relative to E A),
// 1e-11 for displacements and velocities, relative to the largest entry of
// the case.
const POSITION = 1e-12;
const STATE = 1e-11;
const SECTION = 0.3 * 0.25;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { model } = await createFieldStressMaterial(await readFile(path));
const rows = (await readFile(new URL("field-model.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 106);
const nodes = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
    nodes.push([0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j]);
nodes.push([1.25, 0.15, 0.12]);
const id = (i, j, k) => 4 * i + 2 * j + k;
const elements = [0, 1].map(i => [id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0),
    id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)]);
elements.push([id(2, 1, 0), id(2, 0, 0), id(2, 0, 1), 12]);
const common = { fixed: [0, 1, 2, 3], loads: [[12, [0, -20, 5]]] };
const cases = [
    [{ kind: "neohookean", young: 1e7, poisson: 0.3, density: 800 },
        { ...common, gravity: { acceleration: [0.3, -9.81, 0.5], points: 1 }, statics: 3 }, 1e7],
    [{ kind: "parallel", a: { kind: "neohookean", young: 1e7, poisson: 0.3 }, b: { kind: "visconewton", volumetric: 20, deviatoric: 8 } },
        { ...common, gravity: { acceleration: [0, -9.81, 0], points: 2 }, density: 900, steps: 50, dt: 5e-3, compiledQuirks: true }, 1e7],
    [{ kind: "stvenant", young: 2e7, poisson: 0.25, density: 7800 },
        { ...common, gravity: { acceleration: [0, -9.81, 0], points: 1 }, steps: 50, dt: 5e-3, compiledQuirks: true }, 2e7],
];
let compared = 0, worst = 0;
cases.forEach(([material, options, young], kase) => {
    const expected = rows.filter(r => r[0] === kase);
    const states = model(material, nodes, elements, options);
    assert.equal(states.length, expected.length);
    const ref = nodes.flat();
    const largest = (lo, hi, base) => Math.max(Number.MIN_VALUE, ...expected.flatMap(r => r.slice(lo, hi).map((v, i) => Math.abs(v - (base ? base[i] : 0)))));
    const sx = largest(4, 43), sdx = largest(4, 43, ref), sv = largest(43, 82), sf = Math.max(largest(82, 121), young * SECTION);
    states.forEach((s, k) => {
        const row = expected[k], loose = row[1] === 0 ? POSITION : STATE;
        assert.ok(Math.abs(s.time - row[3]) < 1e-15);
        const check = (actual, at, scale, tolerance, what) => actual.flat().forEach((a, i) => {
            const error = Math.abs(a - row[at + i]) / scale;
            assert.ok(error <= tolerance, `case ${kase} state ${k} ${what} ${i}: ${a} vs ${row[at + i]}`);
            worst = Math.max(worst, error / tolerance);
            compared += 1;
        });
        check(s.positions, 4, sx, POSITION, "x");
        check(s.positions, 4, sdx, loose, "dx");
        check(s.velocities, 43, sv, loose, "v");
        check(s.residual, 82, sf, POSITION, "F");
    });
});
// Rejections: an index out of range, an inverted tetrahedron, a mesh with
// every node fixed, too many states, a zero step.
const neo = cases[0][0];
assert.throws(() => model(neo, nodes, [[0, 1, 2, 13]]));
assert.throws(() => model(neo, nodes, [[0, 4, 2, 1]]));
assert.throws(() => model(neo, nodes, elements, { fixed: nodes.map((_, i) => i), statics: 1 }));
assert.throws(() => model(neo, nodes, elements, { ...common, steps: 1 << 20, dt: 1e-3 }));
assert.throws(() => model(neo, nodes, elements, { ...common, steps: 1, dt: 0 }));
console.log(`field-model: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
