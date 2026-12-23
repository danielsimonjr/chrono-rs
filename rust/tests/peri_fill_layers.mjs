// Replay of peri-fill-layers.csv (src/tests/rust/peri-fill-layers.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamicsLayers } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-fill-layers.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 24);
const POSITION = 1e-13, RELATIVE = 1e-14;  // as in peri_fill_layers.rs
const half = 0.35, axis = [1 / 3, 2 / 3, 2 / 3];
const options = { lengths: [3, 1, 0.5], thicknesses: [1, 0.75, 1], spacing: 0.5, horizonFactor: 2.5,
    collisionFactor: 0.375, seed: 11, position: [2, -3, 1], rotation: [Math.cos(half), ...axis.map(a => a * Math.sin(half))],
    compiledQuirks: true };
for (const id of [0, 1]) {
    const { nodes } = await fillPeridynamicsLayers(wasm, { ...options, randomness: id ? 0.35 : 0 });
    const expected = rows.filter(r => r[0] === id);
    assert.equal(nodes.length, expected.length);
    for (const [i, node] of nodes.entries()) {
        const r = expected[i];
        assert.ok(Math.hypot(...node.position.map((x, k) => x - r[2 + k])) < POSITION, `${r}`);
        assert.ok(Math.abs(node.volume - r[6]) <= RELATIVE * r[6] && node.boundary === (r[8] !== 0));
        const member = [0, 0, 0];
        member[node.layer] = 1;
        if (node.shared !== null) member[node.shared] = 1;
        assert.deepEqual(member, r.slice(9, 12));
    }
}
// The compiled C++ reads past its layer list here; the port rejects it.
await assert.rejects(fillPeridynamicsLayers(wasm, { ...options, thicknesses: [3] }));
const documented = await fillPeridynamicsLayers(wasm, { ...options, compiledQuirks: false });
assert.deepEqual(documented.nodes.filter((_, i) => i % 2 === 0).map(n => [n.layer, n.shared]),
    [[0, null], [0, null], [1, null], [1, 2], [2, null], [2, null]]);
console.log(`peri-fill-layers: ${rows.length} nodes`);
