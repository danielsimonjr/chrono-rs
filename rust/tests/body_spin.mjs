// ChSystemNSC short flight and sliding impact after changing the world spin.
// The two binary checkpoints are shared with body_spin.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const [legacy, edited] = (await read("body-spin-checkpoints.txt")).trim().split(/\r?\n/)
    .map(line => Uint8Array.from(Buffer.from(line, "hex")));
const rows = (await read("body-spin.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 18);
const world = await createSystem(module);
const resumed = await createSystem(module);

world.restore(legacy);
assert.deepEqual(world.checkpoint(), legacy);
const spin = [-0.5, 0.75, 0.125];
world.setAngularVelocity(0, spin);
assert.deepEqual(world.checkpoint(), edited);
resumed.restore(edited);
assert.deepEqual(resumed.checkpoint(), edited);
assert.deepEqual(resumed.state(0).angularVelocity, spin);

// Fixed/free toggles before the next step retain the pose even when the derivative is stale.
resumed.setFixed(0, true);
resumed.restore(resumed.checkpoint());
resumed.setFixed(0, false);
assert.deepEqual(resumed.checkpoint(), edited);
resumed.setOrientation(0, [1, 0, 0, 0]);
const changed = Buffer.from(resumed.checkpoint());
assert.ok(!changed.includes("QP01") && !changed.includes("QD01"));
resumed.restore(edited);

for (const [step, row] of rows.entries()) {
    assert.equal(row.length, 17);
    assert.equal(row[0], step);
    if (step) {
        world.step(1 / 256);
        resumed.step(1 / 256);
        assert.deepEqual(resumed.checkpoint(), world.checkpoint(), `restart at step ${step}`);
    }
    const bytes = Buffer.from(resumed.checkpoint());
    const index = bytes.indexOf(step ? "QD01" : "QP01");
    assert.ok(index > 0);
    assert.equal(bytes.readUInt32LE(index + 4), 1);
    assert.equal(bytes.readUInt32LE(index + 8), 0);
    const q = Array.from({ length: 4 }, (_, j) => bytes.readDoubleLE(index + 12 + 8 * j));
    const { position, velocity: v, angularVelocity: w, orientation } = resumed.state(0);
    assert.ok(Math.abs(Math.hypot(...orientation) - 1) <= 1e-15);
    // Normalizing the initial pose changes the first product by one ulp.
    if (step <= 1) assert.equal(q[1], row[5]);
    const values = [...position, ...q, ...v, ...w, v[0] - 0.5 * w[1], v[1] + 0.5 * w[0]];
    const tolerance = step === 17 ? 5e-12 : 2e-14;
    values.forEach((x, j) => assert.ok(Math.abs(x - row[j + 1]) <= tolerance,
        `step ${step}, column ${j + 1}: ${x} vs ${row[j + 1]}`));
    assert.equal(resumed.contactLoad(0).force[2] > 0, row[16] === 1);
}
console.log("body spin, free flight and contact re-entry passed");
