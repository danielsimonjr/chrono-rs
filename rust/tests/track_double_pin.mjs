// Double-pin track layouts, replayed through Wasm from the C++ Assemble and Initialize.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-11;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-double-pin.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const original = world.checkpoint();
let worst = 0, shoes = 0, cases = 0, open = 0;
function near(actual, expected, context) {
    const error = Math.abs(actual - expected);
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `${context}: ${actual} vs ${expected}`);
}
const bodyNear = (body, r, j, context) =>
    [...body.position, ...body.orientation].forEach((v, k) => near(v, r[j + k], context));

for (const config of rows.filter(r => r[1] === -1)) {
    const sign = config[4] ? -1 : 1, left = Boolean(config[5]), y = left ? 1.0795 : -1.0795;
    const xs = left ? [-0.655, -1.322, -1.989, -2.656, -3.322] : [-0.740, -1.407, -2.074, -2.740, -3.407];
    const two = Boolean(config[3]);
    const layout = world.doublePinTrack({ count: config[2], topology: two ? "twoConnectors" : "oneConnector",
        teeth: config[6], sprocketRadius: config[7], idlerRadius: config[8], wheelRadius: config[9],
        shoeLength: config[10], connectorLength: config[11], width: config[12], height: config[13],
        sprocket: [0, y, 0], idler: [-3.83 * sign, y, -0.12], roadWheels: xs.map(x => [sign * x, y, -0.215]) });
    const expected = rows.filter(r => r[0] === config[0] && r[1] >= 0);
    assert.equal(layout.shoes.length, expected.length);
    assert.equal(Number(layout.ccw), expected[0][2]);
    layout.shoes.forEach((s, i) => {
        const r = expected[i], context = `case ${config[0]} shoe ${i}`;
        assert.equal(r[1], i);
        bodyNear(s.shoe, r, 3, context);
        bodyNear(s.connectorLeft, r, 10, context);
        if (two) bodyNear(s.connectorRight, r, 17, context);
        else assert.deepEqual(s.connectorRight, s.connectorLeft);
        shoes++;
    });
    if (layout.missingDistance > 0) open++;
    cases++;
}
assert.deepEqual([cases, shoes, open], [16, 931, 6]);
console.log(`double-pin tracks: ${cases} cases, ${shoes} shoes, largest error ${worst.toExponential(3)}`);

// The M113 presets equal the first two configurations.
for (const [name, id] of [["left", 0], ["right", 1]]) {
    const layout = world.doublePinTrack(name);
    const expected = rows.filter(r => r[0] === id && r[1] >= 0);
    assert.equal(layout.shoes.length, expected.length);
    layout.shoes.forEach((s, i) => bodyNear(s.shoe, expected[i], 3, `${name} ${i}`));
    assert.ok(layout.closureError < 1e-9 && layout.missingDistance === 0);
}

const custom = {
    count: 63, topology: "oneConnector", teeth: 10, sprocketRadius: 0.242, idlerRadius: 0.255, wheelRadius: 0.305,
    shoeLength: 0.0984, connectorLength: 0.054, width: 0.2781, height: 0.06,
    sprocket: [0, 1.0795, 0], idler: [-3.83, 1.0795, -0.12], roadWheels: [[-0.655, 1.0795, -0.215], [-3.322, 1.0795, -0.215]],
};
assert.ok(world.doublePinTrack(custom).shoes.length === 63);
for (const bad of [{ ...custom, count: 5 }, { ...custom, count: 1.5 }, { ...custom, topology: "none" },
    { ...custom, roadWheels: [] }, { ...custom, extra: 1 }, { ...custom, shoeLength: 0 },
    { ...custom, idler: [0, 1.0795, -0.12] }, { ...custom, idlerRadius: 0.01 }, "middle", null]) {
    assert.throws(() => world.doublePinTrack(bad));
}
assert.deepEqual(world.doublePinJoints("oneConnector", false, 0), ["spherical", "universal"]);
assert.deepEqual(world.doublePinJoints("oneConnector", false, 1), ["revolute", "revolute"]);
assert.deepEqual(world.doublePinJoints("oneConnector", true, 0), ["revolute", "revolute"]);
assert.deepEqual(world.doublePinJoints("twoConnectors", true, 4), ["revolute", "revolute"]);
assert.equal(world.doublePinJoints("twoConnectors", false, 0), null);
assert.throws(() => world.doublePinJoints("none", true, 0));
assert.throws(() => world.doublePinJoints("oneConnector", 1, 0));
assert.throws(() => world.doublePinJoints("oneConnector", true, -1));
assert.deepEqual(world.checkpoint(), original);
