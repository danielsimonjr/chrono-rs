// Replays field-extractors.csv (the material-point extractors of the field
// models of src/chrono/fea/multiphysics) through WebAssembly with
// createFieldModel extract, as field_extractors.rs does natively.
// Tolerance, declared before the comparison: 1e-13 relative to the largest
// entry of each tensor or flux (at least 1).
const TOLERANCE = 1e-13;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldModel } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const models = await createFieldModel(await readFile(path));
const rows = (await readFile(new URL("field-extractors.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const at = [[0, 0, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], [1, 1, 1], [2, 1, 1],
    [2, 2, 1], [1, 2, 1], [1, 1, 2], [2, 1, 2], [2, 2, 2], [1, 2, 2]];
const nodes = at.map(([x, y, z], k) => ({ reference: [x, y, z],
    position: [x + 0.05 * y + 0.01 * k, y + 0.03 * z * x, z - 0.04 * x + 0.002 * k * k],
    temperature: 300 + 10 * k + 5 * x * y }));
const elements = [[0, 1, 2, 3], [4, 5, 6, 7, 8, 9, 10, 11]];
const names = ["deformationGradientF", "rightCauchyGreenC", "leftCauchyGreenB", "greenLagrangeStrain",
    "eulerAlmansiStrain", "stress2ndPiolaKirchhoff", "stressCauchy"];
const kinds = ["deformation", "thermal", "thermoDeformation"];
let compared = 0, worst = 0;
function compare(what, got, want) {
    for (let k = 0; k < want.length; k += got === null ? want.length : 9) {
        const w = want.slice(k, k + 9);
        const g = got.slice(k, k + 9);
        const scale = Math.max(1, ...w.filter(v => !Number.isNaN(v)).map(Math.abs));
        g.forEach((v, i) => {
            if (Number.isNaN(w[i])) assert.ok(Number.isNaN(v), `${what}[${k + i}]`);
            else {
                const e = Math.abs(v - w[i]) / scale;
                assert.ok(e <= TOLERANCE, `${what}[${k + i}]: ${v} against ${w[i]}`);
                worst = Math.max(worst, e);
            }
            ++compared;
        });
    }
}
const results = kinds.map(kind => models.extract(kind, { nodes, elements, expansion: 1e-4, rest: 300, compiledQuirks: true }));
const counts = [0, 0, 0];
for (const row of rows) {
    const [kind, element, point] = row;
    ++counts[kind];
    const p = results[kind][element][point];
    const tensors = kind === 1 ? [] : names.flatMap(n => p[n] ?? new Array(9).fill(NaN));
    const flux = kind === 0 ? [] : p.heatFlux;
    compare(`${kind},${element},${point}`, [...tensors, ...flux], row.slice(3));
}
assert.deepEqual(counts, [9, 9, 9]);

// The documented stress of the thermo-deformation extractors.
const documented = models.extract("thermoDeformation", { nodes, elements, expansion: 1e-4, rest: 300 });
assert.ok(documented[0][0].stress2ndPiolaKirchhoff !== null && results[2][0][0].stress2ndPiolaKirchhoff === null);
// Rejections: a degenerate element, a node out of range, nonfinite values.
const flat = [[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]].map(reference => ({ reference }));
assert.throws(() => models.extract("deformation", { nodes: flat, elements: [[0, 1, 2, 3]] }));
assert.throws(() => models.extract("thermal", { nodes, elements: [[0, 1, 2, 12]] }));
assert.throws(() => models.extract("thermal", { nodes: [{ reference: [0, 0, 0], temperature: NaN }] }));
// Limits: the largest node count and one above it.
const many = Array.from({ length: 4000 }, (_, k) => ({ reference: [k, 0, 0] }));
assert.equal(models.extract("thermal", { nodes: many }).length, 0);
assert.throws(() => models.extract("thermal", { nodes: [...many, { reference: [0, 0, 0] }] }));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_extractors: ${rows.length} rows, ${compared} values, largest relative error ${worst}`);
