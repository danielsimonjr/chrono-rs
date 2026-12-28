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
// ChROSManager::SetChannelCapacity and ChROSBridge::GetDroppedOutboundCount:
// the outbound limit drops the frame that the channel cannot take, the
// inbound limit drops the oldest samples; refusals keep the limits.
const capped = await createRosManager(wasm, { nodeName: "capacity", rank: 0, founders: [0, 1] });
const peer = await createNetNode(wasm, { rank: 1, founders: [0, 1] });
const move = (a, b) => {
    for (let moved = true; moved;) {
        moved = false;
        for (const [from, to] of [[a, b], [b, a]]) {
            for (let t = from.transmit(); t; t = from.transmit()) {
                assert.equal(to.frame(from.rank, t.bytes, 0), 0);
                moved = true;
            }
        }
    }
};
const MiB = 2 ** 20;
assert.deepEqual(capped.node.channelCapacity(), [24 * MiB, 24 * MiB]);
capped.setChannelCapacity(24 * MiB, 24 * MiB);
assert.throws(() => capped.setChannelCapacity(24 * MiB + 1, 30000));
assert.throws(() => capped.node.setChannelCapacity(30000, 24 * MiB + 1), { code: 2 });
capped.setChannelCapacity(20000, 30000);
for (const [out, inbound] of [[16383, 30000], [30000, 16383], [NaN, 30000], [-1, 30000]]) {
    assert.throws(() => capped.setChannelCapacity(out, inbound));
    assert.deepEqual(capped.node.channelCapacity(), [20000, 30000]);
}
capped.node.peerUp(1, 0);
peer.peerUp(0, 0);
peer.subscribe("/big");
move(capped.node, peer);
const qos = { reliable: true, latched: false, depth: 10 };
for (let i = 0; i < 3; i++) assert.equal(capped.node.publish("/big", "t/msg/T", qos, new Uint8Array(9000).fill(7)), 1);
assert.equal(capped.node.dropped(), 1);
assert.throws(() => capped.node.setChannelCapacity(16384, 30000), { code: 2 });
move(capped.node, peer);
capped.initialize();
assert.throws(() => capped.setChannelCapacity(40000, 40000));
assert.deepEqual(capped.node.channelCapacity(), [20000, 30000]);
for (let e = peer.event(); e; e = peer.event());
peer.setChannelCapacity(20000, 20000);
for (let i = 0; i < 3; i++) {
    capped.node.publish("/big", "t/msg/T", qos, new Uint8Array(8000).fill(i));
    move(capped.node, peer);
}
assert.equal(peer.dropped(), 1);
assert.deepEqual([peer.event().bytes[0], peer.event().bytes[0], peer.event()], [1, 2, null]);

// ChROSSubscription: GetTopic, GetTypeName, GetReceivedCount and
// WaitForMessage with a pump; refused names leave the node unchanged.
const DRIVER = "chrono_ros_interfaces/msg/DriverInputs";
assert.throws(() => capped.node.subscription("/cmd", ""));
assert.throws(() => capped.node.subscription("", DRIVER));
assert.throws(() => capped.node.subscription("/cmd", "t".repeat(1025)));
move(capped.node, peer);
assert.equal(peer.subscribers("/cmd"), 0);
const sub = capped.node.subscription("/cmd", DRIVER, 10);
assert.deepEqual([sub.topic, sub.typeName, sub.receivedCount], ["/cmd", DRIVER, 0]);
move(capped.node, peer);
assert.equal(peer.subscribers("/cmd"), 1);
let pumps = 0;
assert.equal(sub.waitForMessage(() => (pumps++, false), () => assert.fail("no message")), false);
assert.equal(pumps, 1);
peer.publish("/cmd", DRIVER, qos, inputs);
peer.publish("/cmd", DRIVER, qos, inputs);
move(capped.node, peer);
const got = [];
assert.equal(sub.waitForMessage(() => false, s => got.push(s)), true);
assert.deepEqual(got.map(s => [s.from, Array.from(s.bytes)]), [[1, Array.from(inputs)], [1, Array.from(inputs)]]);
assert.equal(sub.receivedCount, 2);
peer.publish("/cmd", DRIVER, qos, inputs);
let rounds = 0;
assert.equal(sub.waitForMessage(() => {
    rounds++;
    for (let t = peer.transmit(); t; t = peer.transmit()) capped.node.frame(1, t.bytes, 0);
    return rounds < 5;
}), true);
assert.deepEqual([rounds, sub.receivedCount, sub.processIncoming()], [1, 3, 0]);
sub.close();
move(capped.node, peer);
assert.equal(peer.subscribers("/cmd"), 0);
// The bridge lifecycle on the node: IsInitialized (admitted), IsNodeAlive
// (the peers that are up), Unadvertise and Shutdown (close).
assert.equal(capped.node.admitted, true);
assert.deepEqual(capped.node.peers(), [1]);
assert.equal(outside.node.admitted, false);
outside.node.join();
assert.equal(outside.node.admitted, false);
peer.unsubscribe("/big");
move(capped.node, peer);
assert.equal(capped.node.publish("/big", "t/msg/T", qos, new Uint8Array(1)), 0);
capped.node.peerDown(1, 1);
assert.deepEqual(capped.node.peers(), []);
capped.close();
assert.equal(capped.node.admitted, false);
console.log(`ros manager: ${rows.length} clock rows and the inbound order match`);

// Every message of ros-handlers.hex (the C++ core codec bytes) crosses two
// Wasm nodes through their frames, the bytes of a WebSocket or WebRTC data
// channel link, once and byte for byte.
{
    const a = await createNetNode(wasm, { rank: 0, founders: [0, 1] });
    const b = await createNetNode(wasm, { rank: 1, founders: [0, 1] });
    const move = () => {
        for (let moved = true; moved;) {
            moved = false;
            for (const [from, to] of [[a, b], [b, a]]) {
                for (let t = from.transmit(); t; t = from.transmit()) {
                    assert.equal(to.frame(from.rank, t.bytes, 0), 0);
                    moved = true;
                }
            }
        }
    };
    a.peerUp(1, 0);
    b.peerUp(0, 0);
    move();
    // Current C++ payloads plus archived sensor bytes at b4ef051ab.
    const messages = ["ros-handlers.hex", "ros-handlers-b4ef051ab.hex"]
        .flatMap(name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split(/\r?\n/))
        .map(l => l.split(" ")).map(([name, hex]) => [name, Uint8Array.from(Buffer.from(hex, "hex"))]);
    for (const [name] of messages) b.subscribe(`/${name}`, 4);
    move();
    for (let e = b.event(); e; e = b.event()) assert.notEqual(e.kind, "topic");
    for (const [name, bytes] of messages) {
        assert.equal(a.publish(`/${name}`, "cdr", { reliable: true, latched: false, depth: 4 }, bytes), 1, name);
        move();
        const got = b.event();
        assert.equal(got.kind, "topic");
        assert.equal(got.topic, `/${name}`);
        assert.deepEqual(Uint8Array.from(got.bytes), bytes, name);
        assert.equal(b.event(), null);
    }
    console.log(`ros manager: ${messages.length} C++ messages crossed the frame path byte for byte`);
}
