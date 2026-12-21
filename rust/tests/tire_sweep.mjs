// Replay ChTire.cpp on the shared wheel terrain, including lost contact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("tire-sweep.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
world.resetWheelTerrain(0, 0.75);
world.addWheelHeightfield([0, 0, 0], 1, 2, 0.375, 3, [0, 0.125, 0.125, 0, 0.125, 0.125]);
const original = world.checkpoint();
const methods = ["single", "four-points", "envelope"];
const hits = [0, 0, 0];
assert.equal(rows.length, 513);
rows.forEach((row, i) => {
    assert.equal(row.length, 21);
    const kind = row[0];
    const patch = world.discTerrainContact(row.slice(1, 4), row.slice(4, 7), row[7], row[8], methods[kind]);
    assert.equal(patch !== null, row[9] === 1, `row ${i}`);
    if (!patch) return;
    hits[kind]++;
    const values = [patch.depth, patch.friction, ...patch.point, ...patch.normal, ...patch.forward];
    values.forEach((v, j) => assert.ok(Math.abs(v - row[10 + j]) < 1e-12,
        `row ${i}, field ${j + 10}: ${v} vs ${row[10 + j]}`));
});
assert.deepEqual(hits, [83, 85, 117]);

const center = [0.625, 0, 0.53125], axis = [0, 1, 0];
assert.equal(world.discTerrainContact(center, axis, 0.5, 0.25), null);
assert.ok(world.discTerrainContact(center, axis, 0.5, 0.25, "envelope").depth > 0);
for (const args of [
    [axis, 0.5, 0.25, "unknown"], [axis, 0, 0.25], [axis, 1, NaN],
    [[0, 2, 0], 0.5, 0.25], [[0, 0, 0], 0.5, 0.25],
]) {
    assert.throws(() => world.discTerrainContact(center, ...args), RangeError);
}
assert.deepEqual(world.checkpoint(), original);

// At i=100 the rounded offset lies beyond the 0.221 m disc, whereas the
// 0.25 m disc ends exactly on its rim and includes the narrow raised patch.
const edges = (await readFile(new URL("tire-edge.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.deepEqual(edges.map(row => row[2]), [0, 1]);
world.resetWheelTerrain(-1, 0.8);
world.addWheelPatch([0.221, 0, 0.22], 0.001, 1, 0.8);
for (const [x, radius, hit, depth, friction] of edges) {
    const patch = world.discTerrainContact([x, 0, 0.21], axis, radius, 0.1, "envelope");
    assert.equal(patch !== null, !!hit);
    if (hit) {
        assert.ok(Math.abs(patch.depth - depth) < 1e-14);
        assert.equal(patch.friction, friction);
    }
}
assert.equal(world.wheelTerrain(0, 0).friction, 0.8);
