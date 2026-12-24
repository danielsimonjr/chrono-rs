// Original C++ ChTrackAssemblySinglePin and ChSprocketSinglePin geometry.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-single-pin.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const original = world.checkpoint();
let cursor = 0;
function compare(test, index, fields) {
    const row = rows[cursor++];
    assert.equal(row.length, 15);
    assert.deepEqual(row.slice(0, 2), [test, index]);
    assert.equal(fields.length, 13);
    fields.forEach((x, j) => assert.ok(Math.abs(x - row[j + 2]) < 1e-12,
        `case ${test} index ${index} field ${j}: ${x} vs ${row[j + 2]}`));
}
const short = {
    count: 62, sprocketRadius: 0.245, idlerRadius: 0.255, wheelRadius: 0.305, pitch: 0.154, height: 0.06,
    sprocket: [0, 1.0795, 0], idler: [-3.95, 1.0795, -0.12],
    roadWheels: [-0.655, -1.322, -1.989, -2.656, -3.322].map(x => [x, 1.0795, -0.215]),
};
const mirror = ([x, y, z]) => [-x, y, z];
const mirrored = { ...short, count: 63, idler: mirror(short.idler), roadWheels: short.roadWheels.map(mirror).reverse() };
for (const [test, spec] of ["left", "right", mirrored, short].entries()) {
    const { ccw, shoes, pins, missingDistance, closureError } = world.singlePinTrack(spec);
    assert.equal(ccw, test !== 2);
    assert.equal(shoes.length, [63, 64, 63, 62][test]);
    assert.equal(pins.length, shoes.length + 1);
    shoes.forEach(({ position, orientation }, j) =>
        compare(test, j, [...position, ...orientation, ...pins[j], ...pins[j + 1]]));
    if (test === 3) {
        assert.ok(Math.abs(missingDistance - 0.170279) < 5e-7);
        assert.ok(closureError > 0.31);
    } else {
        assert.equal(missingDistance, 0);
        assert.ok(closureError < 1e-13);
    }
}
world.m113SprocketProfile().forEach(({ points, center, radius, angles }, j) =>
    compare(4, j, [...points.flat(), ...center, radius, ...angles]));
assert.equal(cursor, 262);
assert.equal(rows.length, cursor);
for (const overrides of [{ count: 0 }, { count: 63.5 }, { count: 4097 }, { pitch: 0.5 }, { pitch: Number.MIN_VALUE },
    { roadWheels: Array(4097).fill(short.roadWheels[0]) },
    { idler: short.sprocket }, { sprocketRadius: NaN }, { roadWheels: [] }, { roadWheels: [[1, 2]] }]) {
    assert.throws(() => world.singlePinTrack({ ...short, ...overrides }));
}
assert.throws(() => world.singlePinTrack("unknown"));
assert.deepEqual(world.checkpoint(), original);
