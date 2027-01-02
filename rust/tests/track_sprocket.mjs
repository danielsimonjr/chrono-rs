import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-sprocket.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const original = world.checkpoint();
const totals = [0, 0, 0, 0];
assert.equal(rows.length, 102);
rows.forEach((row, i) => {
    assert.equal(row[0], i);
    const pose = j => ({ position: row.slice(j, j + 3), orientation: row.slice(j + 3, j + 7) });
    const hits = world.m113SprocketContacts(pose(2), pose(9), Boolean(row[1]));
    assert.equal(hits.length, row[16], `case ${i}`);
    assert.equal(row.length, 17 + 12 * hits.length);
    hits.forEach(({ guide, depth, normal, pointA, pointB, effectiveRadius }, index) => {
        const fields = [Number(guide), depth, ...normal, ...pointA, ...pointB, effectiveRadius];
        fields.forEach((value, k) => {
            const expected = row[17 + 12 * index + k];
            assert.ok(Math.abs(value - expected) < 1e-12, `case ${i}, hit ${index}, field ${k}: ${value} vs ${expected}`);
        });
        totals[guide ? 2 + Number(depth === 0) : Number(depth > 0)]++;
    });
});
assert.deepEqual(totals, [220, 58, 2, 2]);
for (const side of ["left", "right"]) {
    const { shoes } = world.singlePinTrack(side);
    for (const [angle, expected] of [[0, 8], [0.2, 22]]) {
        const gear = { position: [0, side === "left" ? 1.0795 : -1.0795, 0],
            rotation: [Math.cos(angle / 2), 0, Math.sin(angle / 2), 0] };
        assert.equal(shoes.flatMap(shoe => world.m113SprocketContacts(gear, shoe)).length, expected);
    }
}
for (const invalid of [{ position: [0, 0, Infinity] }, { rotation: [2, 0, 0, 0] },
    { orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] }]) {
    assert.throws(() => world.m113SprocketContacts({}, invalid));
    assert.throws(() => world.m113SprocketContacts(invalid, {}));
}
assert.throws(() => world.m113SprocketContacts({}, {}, 1));
const far = { position: [1e16, 1e16, 1e16] };
assert.throws(() => world.m113SprocketContacts(far, far));
// Replay the two C++ sprocket pairs at step 23 independently of trajectory drift.
const trace = (await readFile(new URL("vehicle-cosim-tracked-steps.csv", import.meta.url), "utf8"))
    .split("\n").filter(line => line.startsWith("B,23,") || line.startsWith("C,23,"));
function tracePose(id) {
    const row = trace.find(line => line.startsWith(`B,23,${id},`)).split(",").map(Number);
    return { position: row.slice(3, 6), orientation: row.slice(6, 10) };
}
for (const [a, b] of [[1, 18], [77, 94]]) {
    const gear = tracePose(a), shoe = tracePose(b);
    const expected = trace.filter(line => line.startsWith(`C,23,${a},${b},`))
        .map(line => line.split(",").slice(4, 14).map(Number));
    const candidates = world.m113SprocketContacts(gear, shoe);
    assert.equal(candidates.length, 4);
    const hits = candidates.filter(h => h.depth < 0);
    assert.equal(expected.length, 2);
    assert.equal(hits.length, 2);
    hits.forEach(({ guide, depth, normal, pointA, pointB }, i) => {
        assert.equal(guide, false);
        // Contact reporting normalizes the callback normal once more.
        const [x, y, z] = normal;
        const scale = 1 / Math.sqrt(x * x + y * y + z * z);
        assert.deepEqual([...pointA, ...pointB, ...normal.map(x => x * scale), depth], expected[i]);
    });
    shoe.position[0] += 0.001;
    const separated = world.m113SprocketContacts(gear, shoe);
    assert.equal(separated.length, 4);
    assert.ok(separated.every(h => !h.guide && h.depth > 0));
}
assert.deepEqual(world.checkpoint(), original);
