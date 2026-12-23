// ChROSManager over the group transport in Wasm, against ros-manager.sh.
// Usage: node rust/tests/ros_manager.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createNetNode, createRosManager } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = readFileSync(new URL("ros-manager.csv", import.meta.url), "utf8").trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 395);

// The rate clocks of five clock handlers through Update.
const rates = [0, 10, 7, 30, 2.5];
const solo = await createRosManager(wasm, { rank: 0, founders: [0] });
for (const rate of rates) assert.equal(solo.register({ kind: "clock", rate, topic: "/clock" }), rates.indexOf(rate));
assert.throws(() => solo.update(0.01, 0.01));
assert.equal(solo.initialized, false);
solo.initialize();
assert.equal(solo.initialized, true);
let previous = [0, 0, 0, 0, 0];
for (let s = 0; s < rows.length; s += 5) {
    const [, time, dt] = rows[s];
    const result = solo.update(time, dt);
    assert.equal(result.alive, true);
    assert.deepEqual(result.rates, rates);
    for (let h = 0; h < 5; h++) {
        const [step, , , handler, ticked, count] = rows[s + h];
        assert.equal(result.ticks[h], count, `step ${step} handler ${handler}`);
        assert.equal(result.ticks[h] - previous[h], ticked, `step ${step} handler ${handler}`);
    }
    previous = result.ticks;
}

// A driver node publishes inputs; the manager delivers them before the tick.
const sim = await createRosManager(wasm, { nodeName: "vehicle_bridge", rank: 0, founders: [0, 1] });
const driver = await createNetNode(wasm, { rank: 1, founders: [0, 1] });
assert.equal(sim.register({ kind: "driverInputs", rate: 0, topic: "/driver_inputs" }), 0);
assert.equal(sim.register({ kind: "camera", rate: 0, frame: "camera", topic: "/camera", width: 1, height: 1 }), 1);
const pump = () => {
    for (let moved = true; moved;) {
        moved = false;
        for (const [from, to] of [[sim.node, driver], [driver, sim.node]]) {
            for (let t = from.transmit(); t; t = from.transmit()) {
                assert.equal(to.frame(from.rank, t.bytes, 0), 0);
                moved = true;
            }
        }
    }
};
sim.node.peerUp(1, 0);
driver.peerUp(0, 0);
pump();
assert.equal(driver.subscribers("/driver_inputs"), 0);
sim.initialize();
pump();
// ChROSPublisher::GetSubscriptionCount before any publication.
assert.equal(driver.subscribers("/driver_inputs"), 1);
const inputs = Uint8Array.from(Buffer.from(readFileSync(new URL("ros-handlers.hex", import.meta.url), "utf8")
    .split("\n").find(l => l.startsWith("driver_inputs ")).split(" ")[1], "hex"));
assert.equal(driver.publish("/driver_inputs", "chrono_ros_interfaces/msg/DriverInputs",
    { reliable: true, latched: false, depth: 10 }, inputs), 1);
pump();
const pixel = new Uint8Array([1, 2, 3, 4]);
// Nobody subscribes to the camera: it builds nothing.
let result = sim.update(0.01, 0.01, [{}, {}], [new Uint8Array(0), pixel]);
assert.deepEqual(result.outputs[0], [0.25, 0.5, 0.125]);
assert.deepEqual(result.ticks, [1, 1]);
assert.equal(driver.event().kind, "peerJoined");
assert.equal(driver.event(), null);
driver.subscribe("/camera");
pump();
result = sim.update(0.02, 0.01, [{}, {}], [new Uint8Array(0), pixel]);
pump();
const image = driver.event();
assert.equal(image.kind, "topic");
assert.equal(image.topic, "/camera");
assert.equal(image.type, "sensor_msgs/msg/Image");
// The peer event of the connection stays queued for the caller of the node.
assert.equal(sim.node.event().kind, "peerJoined");

// Refusals: a bad node name, a handler of a bad description, inputs for
// handlers that do not exist, a payload longer than the payloads.
await assert.rejects(createRosManager(wasm, { nodeName: "1bad", rank: 0, founders: [0] }));
await assert.rejects(createRosManager(wasm, { nodeName: "a-b", rank: 0, founders: [0] }));
assert.throws(() => sim.register({ kind: "clock", rate: -1, topic: "/clock" }));
assert.throws(() => sim.update(0.03, 0.01, [{}, {}, {}]));
assert.throws(() => sim.update(-1, 0.01));
assert.deepEqual(sim.update(0.03, 0.01).ticks, [3, 3]);
const outside = await createRosManager(wasm, { rank: 4, founders: [] });
outside.register({ kind: "clock", rate: 0, topic: "/clock" });
outside.initialize();
assert.equal(outside.update(0.01, 0.01).alive, false);
console.log(`ros manager: ${rows.length} clock rows and the inbound order match`);
