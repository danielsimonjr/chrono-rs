// Chrono shape functions and thermal law, independently integrated by
// src/tests/rust/field-curved.sh on three graded quadratic meshes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("field-curved.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 18);
const sum = a => a.reduce((s, v) => s + v, 0);
const near = (x, y, tol) => assert.ok(Math.abs(x - y) <= tol, `${x} vs ${y}`);
const maxima = [0, 0, 0, 0, 0];
function compare(actual, expected, index) {
    assert.equal(actual.length, expected.length);
    for (const [i, value] of actual.entries()) {
        maxima[index] = Math.max(maxima[index], Math.abs(value - expected[i]));
        near(value, expected[i], [1e-11, 1e-10, 1e-10, 1e-10, 1e-9][index]);
    }
}

function curvedBlock(n) {
    const m = 2*n + 1;
    const lines = ["*NODE"];
    const grade = i => (i / (2*n) + (i / (2*n)) ** 2) / 2;
    for (let k = 0; k < m; k++) for (let j = 0; j < m; j++) for (let i = 0; i < m; i++) {
        const x = i % 2 ? (grade(i - 1) + grade(i + 1)) / 2 : grade(i);
        const y = j / (2*n), z = k / (2*n) + x*y / 4;
        lines.push([lines.length, x, y, z].join(","));
    }
    lines.push("*ELEMENT, TYPE=DC3D10");
    let id = 0;
    const strides = [2, 2*m, 2*m*m];
    for (let k = 0; k < n; k++) for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        const a = 1 + 2*(i + m*(j + m*k)), d = a + sum(strides);
        for (const s of strides) for (const t of strides) {
            if (s === t) continue;
            const b = a + s, c = b + t;
            lines.push([++id, a,b,c,d, (a+b)/2,(b+c)/2,(c+a)/2,(a+d)/2,(b+d)/2,(c+d)/2].join(","));
        }
    }
    return lines.join("\n");
}

let previousError = Infinity;
for (const n of [1, 2, 4]) {
    const mesh = await parseMesh(wasm, "abaqus10", curvedBlock(n));
    const count = mesh.points.length;
    const boundary = mesh.boundary();
    assert.equal(count, (2*n + 1)**3);
    assert.equal(mesh.tetrahedra.length, 6*n**3);
    assert.equal(boundary.length, 12*n*n);
    const edges = new Set(boundary.flat());
    const uniform = mesh.volumeSources(new Float64Array(count).fill(12));
    const graded = mesh.volumeSources(mesh.points.map(([x]) => 72*x*x));
    const off = new Float64Array(count);
    near(sum(uniform), 12, 1e-11);
    near(sum(graded), 24, 1e-11);
    let heat = 480;
    let previous = new Float64Array(count).fill(20);
    for (let stage = 0; stage < 6; stage++) {
        const row = rows.shift();
        assert.equal(row.length, 4 + 3*count + boundary.length);
        assert.deepEqual(row.slice(0, 2), [n, stage]);
        const exact = mesh.points.map(([x]) => stage < 2 ? 20 + x - x ** (stage === 0 ? 2 : 4) : 20);
        const prescribed = new Map(Array.from(edges, i => [i, exact[i]]));
        const sources = stage === 0 ? uniform : stage < 4 ? graded : off;
        const { values, reactions, thermalEnergy, energy } = mesh.solveField({
            coefficient: 6, capacity: 24, prescribed, sources, tolerance: 1e-13,
            ...(stage < 2 ? {} : { previous, dt: 1 / 16 }),
        });
        const flows = mesh.boundaryHeatFlow(values, 6);
        compare(sources, row.slice(4, 4 + count), 0);
        compare(values, row.slice(4 + count, 4 + 2*count), 1);
        compare(reactions, row.slice(4 + 2*count, 4 + 3*count), 2);
        compare(flows, row.slice(4 + 3*count), 3);
        compare([thermalEnergy, energy], row.slice(2, 4), 4);
        const input = sum(sources) + sum(reactions);
        if (stage < 2) {
            near(input, 0, 1e-10);
            const error = Math.max(...values.map((v, i) => Math.abs(v - exact[i])));
            if (stage === 0) {
                near(error, 0, 1e-10);
                near(sum(flows), 12, 1e-10);
            } else {
                assert.ok(error < previousError);
                previousError = error;
                if (n === 4) near(sum(flows), 24, 1.2);
            }
        } else {
            near(thermalEnergy - heat, input / 16, 1e-10);
            assert.equal(thermalEnergy > heat, stage <= 3);
            heat = thermalEnergy;
            previous = values;
        }
    }
    assert.throws(() => mesh.volumeSources([1]), RangeError);
    assert.throws(() => mesh.volumeSources(new Float64Array(count).fill(NaN)), RangeError);
    assert.throws(() => mesh.boundaryHeatFlow(previous, 0), RangeError);
    assert.throws(() => mesh.boundaryHeatFlow(previous.slice(1), 6), RangeError);
}

const linear = await parseMesh(wasm, "abaqus", `*NODE
1,0,0,0
2,1,0,0
3,0,1,0
4,0,0,1
*ELEMENT, TYPE=C3D4
1,1,3,2,4`);
compare(linear.volumeSources([120, 0, 0, 0]), [2, 1, 1, 1], 0);
compare(linear.boundaryHeatFlow([20, 21, 22, 23], 2), [3, 2, 1, -6], 3);
console.log("Curved block max errors in powers, temperatures, reactions, flows and energies", maxima);
