// ChElementBar replayed through WebAssembly from fea-bar-element.csv.
// Closed-form values: |a - b| <= 1e-11 max(1, max|B|) per group.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("fea-bar-element.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
let compared = 0, worst = 0;
const group = (label, actual, expected) => {
    const scale = Math.max(1, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        compared += 1;
        worst = Math.max(worst, error);
        assert.ok(error <= 1e-11, `${label}: ${a} vs ${expected[i]}`);
    });
};
for (const row of rows) {
    assert.equal(row.length, 108);
    const [area, density, young, damping] = row;
    const mesh = await createMesh(source);
    const a = mesh.addNode(row.slice(4, 7)), b = mesh.addNode(row.slice(7, 10));
    const bar = mesh.addBar(a, b, { area, density, young, damping });
    mesh.setPosition(a, row.slice(10, 13));
    mesh.setPosition(b, row.slice(13, 16));
    mesh.setVelocity(a, row.slice(16, 19));
    mesh.setVelocity(b, row.slice(19, 22));
    const s = mesh.bar(bar);
    group("state", [s.restLength, s.mass, s.length, s.strain, s.stress, s.force], row.slice(22, 28));
    group("Fi", mesh.barForces(bar).flat(), row.slice(28, 34));
    group("nodal mass", [mesh.node(a).mass, mesh.node(b).mass], row.slice(34, 36));
    group("H", mesh.barMatrix(bar, 1, 0, 0), row.slice(36, 72));
    group("H", mesh.barMatrix(bar, 0.4, 0.3, 2), row.slice(72, 108));
}
const mesh = await createMesh(source);
const a = mesh.addNode([0, 0, 0]), b = mesh.addNode([1, 0, 0]);
assert.throws(() => mesh.addBar(a, b, { area: 1, density: 1, young: 1, damping: -0.1 }));
const bar = mesh.addBar(a, b, { area: 1, density: 1, young: 1 });
assert.throws(() => mesh.barMatrix(bar, NaN));
assert.throws(() => mesh.barForces(bar + 1));
assert.throws(() => mesh.setPosition(b, [0, 0, 0]));
assert.ok(mesh.barForces(bar).flat().every(x => x === 0));
console.log(`bar element: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);
