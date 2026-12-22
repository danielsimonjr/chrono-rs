// Replay ChLoaderGravity and ChLoaderPressure on a ChElementTetraCorot_4
// through WebAssembly (fea-element-load.csv, the table of fea_element_load.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createElementLoads } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const loads = await createElementLoads(module);
const rows = (await readFile(new URL("fea-element-load.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const faces = [[2, 1, 3], [3, 0, 2], [3, 1, 0], [0, 1, 2]];
// Closed-form sums of at most seven products.
const tolerance = 1e-13;
let largest = 0;
// Loads scale with the face area: tiny elements compare relative to their
// squared size.
const near = (actual, expected, label, scale = 1) => actual.forEach((x, i) => {
    const error = Math.abs(x - expected[i]);
    largest = Math.max(largest, error / scale);
    assert.ok(error <= tolerance * scale, `${label}: ${x} vs ${expected[i]}`);
});
const counts = [0, 0, 0];
const handed = [0, 0];
const handedness = ([a, b, c, d]) => {
    const [u, v, w] = [b, c, d].map(p => p.map((x, i) => x - a[i]));
    return (u[1] * v[2] - u[2] * v[1]) * w[0] + (u[2] * v[0] - u[0] * v[2]) * w[1] + (u[0] * v[1] - u[1] * v[0]) * w[2];
};
for (const row of rows) {
    counts[row[0]]++;
    if (row[0] === 0) {
        const q = loads.tetraGravity({ points: row[1], density: row[2], acceleration: row.slice(3, 6),
            volume: row[6], elementDensity: row[7], compiledQuirks: row[2] === 0 });
        near(q.flat(), row.slice(8, 20), `gravity ${row.slice(0, 3)}`);
    } else if (row[0] === 1) {
        const positions = [0, 1, 2, 3].map(i => row.slice(4 + 3 * i, 7 + 3 * i));
        // The compiled normal follows the node order: outward on a left-handed
        // element, as ChMeshFileLoader builds TetGen ones, inward on a right-handed one.
        const rightHanded = handedness(positions) > 0;
        const scale = Math.min(1, Math.max(...positions.flat().map(Math.abs)) ** 2);
        handed[rightHanded ? 1 : 0]++;
        const opposite = [0, 1, 2, 3].find(i => !faces[row[1]].includes(i));
        for (const compiledQuirks of [true, false]) {
            const q = loads.tetraPressure(positions, row[1], row[3], { points: row[2], compiledQuirks });
            const sign = rightHanded && !compiledQuirks ? -1 : 1;
            near(faces[row[1]].flatMap(i => q[i]).map(x => sign * x), row.slice(16, 25),
                `pressure ${row.slice(0, 4)} ${compiledQuirks}`, scale);
            assert.deepEqual(q[opposite], [0, 0, 0]);
        }
    } else {
        assert.deepEqual(row.slice(1), [1, 0, -9.8, 0, 1, 0]);
    }
}
assert.deepEqual(counts, [30, 88, 1]);
assert.deepEqual(handed, [40, 48]);

// The documented zero density keeps the element density.
const keep = rows.find(r => r[0] === 0 && r[2] === -1);
near(loads.tetraGravity({ points: keep[1], density: 0, acceleration: keep.slice(3, 6), volume: keep[6],
    elementDensity: keep[7] }).flat(), keep.slice(8, 20), "zero density");

// Rejections.
const unit = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
for (const points of [0, 6, 1.5]) {
    assert.throws(() => loads.tetraGravity({ volume: 1, elementDensity: 1, points }), RangeError);
    assert.throws(() => loads.tetraPressure(unit, 0, 1, { points }), RangeError);
}
assert.throws(() => loads.tetraGravity({ volume: 0, elementDensity: 1 }), RangeError);
assert.throws(() => loads.tetraPressure(unit, 4, 1), RangeError);
assert.throws(() => loads.tetraPressure(unit, 0, NaN), RangeError);
assert.throws(() => loads.tetraPressure(unit.slice(1), 0, 1), RangeError);
console.log(`Replayed ${rows.length} rows; largest error ${largest.toExponential(2)}`);
