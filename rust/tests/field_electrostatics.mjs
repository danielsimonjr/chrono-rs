// The optional CSV and deck arguments allow a live C++ comparison.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMesh } from "../web/chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? file("field-electrostatics.csv"), "utf8");
const deck = await readFile(process.argv[4] ?? file("../../data/fea/electrostatics.INP"), "utf8");
const mesh = await parseMesh(source, "abaqus", deck);
const electrodes = new Map([["IMPV1", 0], ["IMPV2", 21]]);
const { values, reactions, charges, energy, electricField } = mesh.solveElectrostatics({
    permittivity: 1, electrodes, tolerance: 1e-12,
});
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const [nodes, cells, low, high, stored, minimum, maximum] = rows[0];
assert.deepEqual([nodes, cells], [4572, 23745]);
assert.equal(rows.length, 1 + nodes + cells);
assert.equal(values.length, nodes);
assert.equal(reactions.length, nodes);
assert.equal(electricField.length, cells);
assert.equal(Math.min(...values), minimum);
assert.equal(Math.max(...values), maximum);
const near = (a, b, tolerance) => assert.ok(Math.abs(a - b) <= tolerance, `${a} vs ${b}`);
near(charges.get("IMPV1"), low, 1e-10);
near(charges.get("IMPV2"), high, 1e-10);
near(energy, stored, 1e-9);
near(charges.get("IMPV1") + charges.get("IMPV2"), 0, 1e-10);
near(energy, 10.5 * charges.get("IMPV2"), 1e-9);

const labels = new Uint8Array(nodes);
for (const [label, [name, potential]] of [...electrodes].entries()) {
    for (const i of mesh.sets.get(name)) {
        labels[i] = label + 1;
        assert.equal(values[i], potential);
    }
}
for (let i = 0; i < nodes; i++) {
    const [label, voltage, reaction] = rows[1 + i];
    assert.equal(labels[i], label);
    near(values[i], voltage, 1e-10);
    near(reactions[i], reaction, 1e-11);
}
for (let i = 0; i < cells; i++) {
    const row = rows[1 + nodes + i];
    assert.deepEqual(mesh.tetrahedra[i], row.slice(0, 4));
    if (i % 257 === 0) {
        for (let j = 0; j < 3; j++) near(electricField[i][j], row[4 + j], 1e-8);
    }
}

// Independent parallel-plate solution on a unit cube of quadratic cells.
const cube = await parseMesh(source, "abaqus10", await readFile(file("../web/quadratic.inp"), "utf8"));
const plates = new Map([["TOP", 3], ["BASE", 0]]);
const solve = extra => cube.solveElectrostatics({ permittivity: 2, electrodes: plates, tolerance: 1e-12, ...extra });
for (const invalid of [
    { electrodes: {} }, { electrodes: new Map() }, { electrodes: new Map([["unknown", 2]]) },
    { electrodes: new Map([["TOP\0BASE", 2]]) }, { electrodes: new Map([["TOP", NaN]]) },
    { permittivity: 0 }, { tolerance: 1 }, { maxIterations: 0 },
]) assert.throws(() => solve(invalid), RangeError);
assert.throws(() => mesh.solveElectrostatics({
    permittivity: 1, electrodes: new Map([["IMPV1", 0], ["NSET1", 21]]),
}), RangeError);
const parallel = solve();
near(parallel.energy, 9, 1e-10);
near(parallel.charges.get("TOP"), 6, 1e-10);
near(parallel.charges.get("BASE"), -6, 1e-10);
for (const [x, y, z] of parallel.electricField) near(Math.hypot(x, y, z + 3), 0, 1e-10);
