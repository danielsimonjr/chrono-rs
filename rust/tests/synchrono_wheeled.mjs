import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createWheeledChannel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("synchrono-wheeled.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 110);
const channels = await Promise.all([0, 1].map(node =>
    createWheeledChannel(module, { key: [node, 1], wheelCount: 4 })));
const frame = row => ({
    position: row.slice(7,10), orientation: row.slice(10,14), velocity: row.slice(14,17),
    angularVelocity: row.slice(17,20), acceleration: row.slice(20,23), angularAcceleration: row.slice(23,26),
});
for (let offset = 0; offset < rows.length; offset += 5) {
    const [node, agent, time, accepted, next, stamp] = rows[offset];
    const channel = channels[node];
    const [chassis, ...wheels] = rows.slice(offset, offset + 5).map(frame);
    const source = [node, agent];
    assert.equal(channel.synchronize({ source, time, chassis, wheels }), !!accepted);
    assert.equal(channel.nextSync(), next);
    const remote = channel.latest();
    assert.equal(remote.time, stamp);
    assert.deepEqual(remote.source, source);
    [remote.chassis, ...remote.wheels].forEach((part, i) => {
        const row = rows[offset + i];
        assert.equal(row.length, 47);
        assert.equal(row[6], i);
        const fields = [...part.position, ...part.orientation, ...part.velocity,
            ...part.rotationDt, ...part.acceleration, ...part.rotationDt2];
        fields.forEach((x, j) => assert.ok(Math.abs(x - row[26 + j]) < 1e-12, `${time} part ${i} field ${j}`));
    });
}

const channel = channels[0];
const state = channel.latest();
for (const bad of [
    { ...state, source: [1, 1], time: 1 }, { ...state, time: -1 }, state,
    { ...state, time: 1, wheels: [] }, { ...state, time: 1, chassis: { ...state.chassis, orientation: [2,0,0,0] } },
]) {
    assert.throws(() => channel.synchronize(bad), RangeError);
    assert.deepEqual(channel.latest(), state);
}
channel.disconnect();
assert.equal(channel.latest(), null);
assert.equal(channel.nextSync(), null);
assert.equal(channel.poseAt(state.time), null);
assert.throws(() => channel.synchronize(state), RangeError);
channel.reset();
assert.equal(channel.nextSync(), 0);
const start = { ...structuredClone(state), time: 0 };
assert.equal(channel.synchronize(start), true);
state.time = .01;
state.chassis.position = [2,0,0];
state.wheels[0].orientation = state.wheels[0].orientation.map(x => -x);
assert.equal(channel.synchronize(state), true);
const mid = channel.poseAt(.005);
assert.equal(mid.chassis.position[0], (start.chassis.position[0] + 2) / 2);
assert.ok(mid.wheels[0].orientation[0] > 0);
assert.deepEqual(channel.poseAt(.01).wheels[0].orientation, state.wheels[0].orientation);
assert.equal(channel.poseAt(.02), null);
for (const heartbeat of [0, -1, Infinity]) {
    await assert.rejects(createWheeledChannel(module, { key: [0,1], wheelCount: 1, heartbeat }), RangeError);
}
