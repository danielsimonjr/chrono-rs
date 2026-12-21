// Chrono_core Euler cantilevers from src/tests/rust/beam-sections.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveFrame, solveFrameSections, createDynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("beam-sections.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (a, b, tolerance) => assert.ok(Math.abs(a - b) <= tolerance, `${a} vs ${b}`);
assert.equal(rows.length, 15);
for (const [i, row] of rows.entries()) {
    const [kind, n, ea, gj, eiy, eiz, cy, cz, sy, sz, rotation] = row;
    assert.equal(n, 3 + Math.floor(i / 3));
    assert.equal(kind, i % 3);
    assert.equal(row.length, 23 + 6 * (n + 1));
    const section = { centroid: [cy, cz], shearCenter: [sy, sz], rotation };
    const nodes = Array.from({ length: n + 1 }, (_, j) =>
        ({ position: [0.4 * (j / n), 0, 0], fixed: j === 0 }));
    nodes[n].force = row.slice(11, 14);
    nodes[n].torque = row.slice(14, 17);
    const beams = Array.from({ length: n }, (_, a) =>
        ({ a, b: a + 1, up: [0, 1, 0], ea, gj, eiy, eiz, section }));
    const { displacements, reactions } = await solveFrameSections(wasm, nodes, beams);
    assert.equal(displacements.length, n + 1);
    assert.equal(reactions.length, n + 1);
    const legacy = await solveFrame(wasm, nodes, beams);
    for (const [j, { translation, rotation }] of displacements.entries()) {
        for (const [k, value] of [...translation, ...rotation].entries()) {
            near(value, row[23 + 6 * j + k], 1e-12);
            near(value, [...legacy[j].translation, ...legacy[j].rotation][k], 1e-12);
        }
        reactions[j].force.forEach((value, k) => near(value, j === 0 ? row[17 + k] : 0, j === 0 ? 1e-7 : 0));
        reactions[j].torque.forEach((value, k) => near(value, j === 0 ? row[20 + k] : 0, j === 0 ? 3e-8 : 0));
    }
    const tip = displacements[n];
    const [, fy, fz] = nodes[n].force;
    assert.equal(fy, -2 * (n - 2));
    if (kind === 2) {
        near(tip.rotation[0], (nodes[n].torque[0] - sy * fz + sz * fy) * 0.4 / gj, 1e-12);
    } else {
        near(tip.translation[1], fy * 0.4 ** 3 / (3 * eiz), 1e-12);
        near(tip.rotation[0], 0, 1e-12);
    }
}

const nodes = [{ position: [0, 0, 0], fixed: true }, { position: [1, 0, 0], force: [0, -1, 0] }];
const beam = { a: 0, b: 1, up: [0, 1, 0], ea: 1000, gj: 100, eiy: 10, eiz: 5 };
const centered = await solveFrameSections(wasm, nodes, [beam]);
near(centered.reactions[0].torque[2], 1, 1e-12);
for (const section of [null, [], { centroid: [0] }, { centroid: [0, NaN] },
    { shearCenter: [1, Infinity] }, { rotation: null }, { angle: 0.1 }]) {
    await assert.rejects(solveFrameSections(wasm, nodes, [{ ...beam, section }]), RangeError);
}
await assert.rejects(createDynamics(wasm, { nodes, beams: [{
    ...beam, section: { centroid: [0.1, 0] }, massPerLength: 1, polarInertiaPerLength: 1,
}] }), RangeError);
