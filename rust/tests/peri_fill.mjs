// Replay of peri-fill.csv (src/tests/rust/peri-fill.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-fill.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 220);
// One rotation and translation of magnitude 4 m; quotients for volume and mass.
const POSITION = 1e-13, RELATIVE = 1e-14;
const half = 0.35, axis = [1 / 3, 2 / 3, 2 / 3];
const rotation = [Math.cos(half), ...axis.map(a => a * Math.sin(half))];
const frame = { position: [2, -3, 1], rotation };
const box = { type: "box", lengths: [2.25, 1.5, 1.2], spacing: 0.5, horizonFactor: 2.5, collisionFactor: 0.375, seed: 7 };
const cases = [
    [{ ...box, ...frame }, 800],
    [{ ...box, ...frame, randomness: 0.35 }, 800],
    [{ type: "sphere", radius: 1, spacing: 0.5 }, 1200],
    [{ type: "sphere", radius: 1.3, spacing: 0.4, horizonFactor: 1.75, collisionFactor: 0.25, ...frame }, 950],
    [{ type: "points", points: [[0, 0, 0], [0.3, 0, 0], [0, -0.25, 0.1], [0.2, 0.2, -0.4]], volume: 0.024,
        spacing: 0.3, horizonFactor: 1.5, collisionFactor: 0.2, ...frame }, 500],
];
const rel = (a, b) => Math.abs(a - b) <= RELATIVE * Math.abs(b);
let checked = 0;
for (const [id, [options, density]] of cases.entries()) {
    const { nodes, horizon, contact } = await fillPeridynamics(wasm, options);
    const expected = rows.filter(r => r[0] === id);
    assert.equal(nodes.length, expected.length);
    for (const [i, node] of nodes.entries()) {
        const row = expected[i];
        assert.ok(Math.hypot(...node.position.map((x, k) => x - row[2 + k])) < POSITION, `${id} ${row}`);
        assert.ok(rel(density * node.volume, row[5]) && rel(node.volume, row[6]), `${id} ${row}`);
        assert.ok(rel(horizon, row[7]) && rel(contact.radius, row[8]));
        assert.equal(node.boundary, row[10] !== 0);
        checked++;
    }
}
assert.equal(checked, 220);
console.log(`peri-fill: ${checked} nodes`);
