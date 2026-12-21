// Full demo_FEA_thermal beam. The optional CSV and TetGen path prefix
// allow src/tests/rust/field-thermal.sh to check a fresh C++ run.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMesh } from "../web/chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? file("field-thermal.csv"), "utf8");
const input = ext => readFile(process.argv[4] ? process.argv[4] + ext : file("../../data/fea/beam" + ext), "utf8");
const elements = await input(".ele");
const original = await parseMesh(source, "tetgen", await input(".node"), elements);
const n = original.points.length;
assert.deepEqual([n, original.tetrahedra.length], [208, 450]);
// The demo scales the nodes before assembly. Reimport scaled coordinates
// because parseMesh returns copies of its points.
const nodes = [n + " 3 0 0", ...original.points.map(([x, y, z], i) =>
    [i + 1, 3 * x, y, 3 * z].join(" "))].join("\n");
const mesh = await parseMesh(source, "tetgen", nodes, elements);
const prescribed = new Map();
let previous = new Float64Array(n);
for (const [i, [, y]] of mesh.points.entries()) {
    if (i >= n - 2 || y < 0.01) {
        previous[i] = i >= n - 2 ? 0.5 : 10;
        prescribed.set(i, previous[i]);
    }
}
const sources = new Float64Array(n);
sources[180] = 20;
const dt = 0.01;
const near = (a, b, tolerance) => assert.ok(Math.abs(a - b) <= tolerance, `${a} vs ${b}`);
let heat = 17.376;
const rows = csv.trim().split("\n");
assert.equal(rows.length, 501);
for (const [i, line] of rows.entries()) {
    const row = line.split(",").map(Number);
    const step = i + 1;
    const snapshot = step === 1 || step === 501 || step % 50 === 0;
    assert.equal(row.length, snapshot ? 9 + 2 * n : 9);
    assert.equal(row[0], step);
    near(row[1], dt * step, 1e-13);
    const { values, reactions, energy, thermalEnergy } = mesh.solveField({
        coefficient: 200, capacity: 2000, capacityMode: "lumped", prescribed, sources,
        previous, dt, tolerance: 1e-12, maxIterations: 1000,
    });
    assert.equal(values.length, n);
    assert.equal(reactions.length, n);
    let base = 0;
    for (let j = 0; j < n; ++j) {
        if (prescribed.has(j)) {
            assert.equal(values[j], prescribed.get(j));
            if (j < n - 2) base += reactions[j];
        } else near(reactions[j], 0, 1e-9);
        if (snapshot) {
            near(values[j], row[9 + j], 1e-10);
            near(reactions[j], row[9 + n + j], 1e-9);
        }
    }
    const tip = reactions[n - 2] + reactions[n - 1];
    near(thermalEnergy - heat, dt * (base + tip + sources[180]), 1e-10);
    near(thermalEnergy, row[2], 1e-9);
    near(energy, row[3], 1e-8);
    near(base, row[4], 1e-9);
    near(tip, row[5], 1e-9);
    near(values[180], row[6], 1e-10);
    near(Math.min(...values), row[7], 1e-10);
    near(Math.max(...values), row[8], 1e-10);
    heat = thermalEnergy;
    previous = values;
}

// One unit conductance to each outer corner, 4 J/K total. Switch capacity
// modes on the same mesh to ensure the cache distinguishes the two matrices.
const cell = await parseMesh(source, "tetgen", "4 3 0 0\n1 0 0 0\n2 1 0 0\n3 0 1 0\n4 0 0 1", "1 4 0\n1 1 2 3 4");
const solve = options => cell.solveField({
    coefficient: 6, capacity: 24, prescribed: new Map([[0, 1]]), previous: [0, 0, 0, 0], dt: 1, ...options,
});
const defaultResult = solve();
for (const [result, t] of [[defaultResult, 4 / 9], [solve({ capacityMode: "lumped" }), 0.5]]) {
    for (const value of result.values.slice(1)) near(value, t, 1e-14);
    near(result.thermalEnergy, 1 + 3 * t, 1e-14);
    near(result.reactions[0], 1 + 3 * t, 1e-14);
}
assert.deepEqual(solve({ capacityMode: "consistent" }), defaultResult);
for (const capacityMode of ["other", null, 1]) assert.throws(() => solve({ capacityMode }), RangeError);
assert.throws(() => cell.solveField({ coefficient: 6, capacityMode: "lumped" }), RangeError);
const cube = await parseMesh(source, "abaqus10", await readFile(file("../web/quadratic.inp"), "utf8"));
assert.throws(() => cube.solveField({ coefficient: 6, capacity: 24, capacityMode: "lumped" }), RangeError);
