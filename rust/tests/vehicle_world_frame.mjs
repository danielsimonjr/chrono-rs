// Replay ChWorldFrame and the base ChTerrain queries through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleCore } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-world-frame.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const core = await createVehicleCore(module);

// Closed-form products of unit vectors: 1e-15 times the location magnitude (at
// least 1); the measured error is 0 (see vehicle_world_frame.rs).
const TOLERANCE = 1e-15;
let worst = 0;
assert.equal(rows.length, 35);
for (const r of rows) {
    const options = r[0] === 0 ? {} : r[0] === 1 ? { yUp: true } : { rotation: r.slice(1, 10) };
    const loc = r.slice(10, 13);
    const w = core.worldFrame(loc, { ...options, compiledQuirks: true });
    const actual = [Number(w.iso), ...w.quaternion, ...w.rotation, ...w.vertical, ...w.forward, ...w.toISO,
        ...w.fromISO, w.height, ...w.project, ...w.terrain.point, w.terrain.height, ...w.terrain.normal,
        w.terrain.friction];
    const expected = r.slice(13);
    assert.equal(actual.length, expected.length);
    const scale = Math.max(1, Math.hypot(...loc));
    actual.forEach((a, i) => (worst = Math.max(worst, Math.abs(a - expected[i]) / scale)));
    actual.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) <= TOLERANCE * scale,
        `frame ${r[0]} field ${i}: ${a} vs ${expected[i]}`));
    // Without the quirk, the point is the projection onto the world horizontal plane.
    const plain = core.worldFrame(loc, options);
    assert.deepEqual(plain.terrain.point, plain.project);
}
assert.deepEqual(core.worldFrame([1, 2, 3], { yUp: true }).terrain.point, [1, 0, 3]);
assert.deepEqual(core.worldFrame([1, 2, 3], { yUp: true, compiledQuirks: true }).terrain.point, [1, 2, 0]);
assert.equal(core.worldFrame([0, 0, 0]).terrain.friction, Math.fround(0.8));

for (const options of [{ rotation: [2, 0, 0, 0, 2, 0, 0, 0, 2] }, { rotation: [1, 0, 0, 0, -1, 0, 0, 0, 1] },
    { rotation: [1, 0, 0] }, { yUp: true, rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1] }, { yUp: 1 }, { other: true }]) {
    assert.throws(() => core.worldFrame([0, 0, 0], options), RangeError);
}
assert.throws(() => core.worldFrame([0, NaN, 0]), RangeError);
console.log(`vehicle-world-frame: largest scaled error ${worst}`);
