// SynEnvironmentAgent through Wasm against the C++ class
// (synchrono-environment.csv and .hex, src/tests/rust/synchrono-environment.sh).
// Usage: node rust/tests/synchrono_environment.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynEnvironment, createSynLanes } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const read = name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
const rows = read("synchrono-environment.csv").map(r => r.split(",").map(Number));
const hexes = read("synchrono-environment.hex").map(l => l.split(" ")[1]);
const hex = bytes => Buffer.from(bytes).toString("hex");
const [GREEN, YELLOW, RED] = [0, 1, 2];

const env = await createSynEnvironment(wasm);
const lane = (width, y) => ({ width, controlPoints: [[20, y, 0], [0, y, 0.5]] });
assert.equal(env.addLane(0, 0, lane(3.5, 0), RED, [2, 1.5, 0.5]), 0);
assert.equal(env.addLane(0, 0, lane(3.25, 3.5), GREEN, [1, 0.25]), 1);
assert.equal(env.addLane(1, 2, lane(4, -10), YELLOW, [0.75]), 0);
assert.equal(env.addLane(0, 1, lane(3, 7), RED, [0, 1]), 0);
env.setKey([3, 1]);

const manual = [[0, 0, 1, RED], [2, 0, 0, GREEN]];
rows.forEach((row, k) => {
    const [step, time, call, count] = row;
    if (call === 0) env.update(time);
    else env.setColor(...manual.shift());
    const spat = env.message().spat.state.lanes;
    assert.equal(spat.length, count);
    assert.deepEqual(spat.flat(), row.slice(4), `step ${step}`);
    assert.equal(hex(env.packet()), hexes[k], `step ${step}`);
});
assert.equal(rows.length, 22);
// The schedule state: lane (0, 0, 0) turned YELLOW at 12 s (late) and changes 0.5 s later.
assert.deepEqual(env.lanes()[0], { intersection: 0, approach: 0, lane: 0, color: YELLOW, current: 2, timeToChange: 12.5 });

// The message feeds the lane functions of a controller.
const lanes = await createSynLanes(wasm);
const message = env.message();
assert.deepEqual(lanes.findLane(message, [10, 0.5, 0], { compiledQuirks: true }), { intersection: 0, approach: 0, lane: 0, distance: Math.sqrt(100.25) });
assert.equal(lanes.laneColor(message, 0, 0, 0), YELLOW);

// Rejections leave the agent unchanged.
const before = hex(env.packet());
assert.throws(() => env.addLane(0, 0, lane(3, 0), RED, []));
assert.throws(() => env.addLane(0, 0, lane(3, 0), 7, [1]));
assert.throws(() => env.addLane(-1, 0, lane(3, 0), RED, [1]));
assert.throws(() => env.setColor(0, 0, 0, 3));
assert.throws(() => env.update(NaN));
assert.equal(hex(env.packet()), before);
console.log(`synchrono environment ok ${rows.length} rows`);
