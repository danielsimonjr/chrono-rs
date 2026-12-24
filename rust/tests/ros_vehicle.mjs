// Compare ChROSHandler scheduling, CDR bytes and steering input consumption.
import assert from "node:assert/strict";
import { once } from "node:events";
import { readFile } from "node:fs/promises";
import { MessageChannel } from "node:worker_threads";
import { createRosVehicle, createVehicle } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("ros-vehicle.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const config = { width: 5, frameId: "front/lidar", fov: 2.3, far: 80.5, sensorRate: 200, publishRate: 0 };
assert.equal(rows.length, 48);
for (let id = 0; id < 2; ++id) {
    const bridge = await createRosVehicle(source, id ? {...config, frameId: "μ"} :
        {...config, publishRate: 100, driverRate: 75});
    let subscription;
    for (let i = 1; i <= 24; ++i) {
        const [scenario, step, t, dt, online, ready, count, scanTicks, driverTicks, steering,
            throttle, brake, ...bytes] = rows[id * 24 + i - 1];
        assert.equal(scenario, id);
        assert.equal(step, i);
        if (online && !subscription) subscription = bridge.subscribe();
        if (!online && subscription) {
            bridge.unsubscribe(subscription);
            subscription = undefined;
        }
        for (let k = 0; k < count; ++k) {
            bridge.publishDriver({steering: (i - 12) / 8 + k, throttle: (i % 6) / 4 - k,
                braking: (i % 4) / 2 - k});
        }
        const samples = Array.from({length: 5}, (_, j) => [j ? 0.1 * i + 0.25 * j : 0, j / 8]).flat();
        assert.deepEqual(bridge.update(t, dt, ready ? samples : null), {
            inputs: {steering, throttle, brake}, driverTicks, scanTicks, published: bytes.length > 0,
        });
        if (subscription) {
            assert.deepEqual(bridge.receive(subscription), bytes.length ? Uint8Array.from(bytes) : null);
            assert.equal(bridge.receive(subscription), null);
        }
    }
    bridge.shutdown();
}

for (const bad of [{width: 65537}, {frameId: "\uD800"}, {driverRate: -1}, {sensorRate: 0}])
    await assert.rejects(createRosVehicle(source, {...config, ...bad}), RangeError);

// Caller-owned portable transport. The receiver reads a sensor_msgs LaserScan
// packet, then sends decoded command fields back to the simulated vehicle.
const {port1, port2} = new MessageChannel();
try {
    const car = await createVehicle(source, {speed: 5});
    car.addObstacle({position: [5, 0, 0], radius: 1});
    const bridge = await createRosVehicle(source, config);
    const scan = car.scan({width: config.width, fov: config.fov, far: config.far});
    assert.equal(bridge.update(0, 0, scan).published, false);
    const fast = bridge.subscribe(), slow = bridge.subscribe();
    assert.equal(bridge.receive(fast), null);
    assert.throws(() => bridge.update(0, 1, [0, 1]), RangeError);
    assert.throws(() => bridge.update(0, 1, {...scan, returnsPerBeam: 2}), RangeError);
    assert.throws(() => bridge.update(0, 1, new Array(10).fill(1e300)), RangeError);
    for (let i = 1; i <= 8; ++i) {
        const s = bridge.update(i, 0.001, scan);
        assert.equal(s.scanTicks, i + 1);
        const packet = bridge.receive(fast);
        port1.postMessage(packet, [packet.buffer]);
        const [received] = await once(port2, "message");
        const view = new DataView(received.buffer, received.byteOffset, received.byteLength);
        assert.equal(view.getUint32(4, true), i);
        assert.equal(view.getFloat32(68, true), 4);
        if (i === 1) {
            port2.postMessage({steering: 2, throttle: 0.5, braking: 0});
            bridge.publishDriver((await once(port1, "message"))[0]);
            assert.throws(() => bridge.publishDriver({steering: 0, throttle: NaN, braking: 0}), RangeError);
        }
        assert.equal(s.inputs.steering, i === 1 ? 0 : 1);
        car.step(0.001, s.inputs);
        assert.deepEqual(car.state().inputs, s.inputs);
    }
    assert(Math.abs(car.state().yawRate) > 0);
    for (let i = 4; i <= 8; ++i)
        assert.equal(new DataView(bridge.receive(slow).buffer).getUint32(4, true), i);
    assert.equal(bridge.receive(slow), null);
    bridge.unsubscribe(slow);
    assert.throws(() => bridge.receive(slow), RangeError);
    bridge.shutdown();
    assert.throws(() => bridge.receive(fast), RangeError);
    assert.throws(() => bridge.update(9, 0), RangeError);
    assert.throws(() => bridge.subscribe(), RangeError);
} finally {
    port1.close();
    port2.close();
}
// ChLidarSensor stores the field of view as a float: one turn is 6.2831854820251465.
for (const [fov, accepted] of [[Math.fround(2 * Math.PI), true], [2 * Math.PI, true], [6.2831858, false]]) {
    const made = createRosVehicle(source, {...config, fov});
    if (accepted) await made; else await assert.rejects(made, RangeError);
}
