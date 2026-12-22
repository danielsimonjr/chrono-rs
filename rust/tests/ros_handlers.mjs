// The chrono_ros handlers in Wasm against the bytes of the chrono_ros core codec.
// Usage: node rust/tests/ros_handlers.mjs chrono_rs.wasm
// ros-handlers.hex and ros-handlers.csv come from src/tests/rust/ros-handlers.sh.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRosHandler } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const folder = new URL("./", import.meta.url);
const cpp = new Map();
for (const line of readFileSync(new URL("ros-handlers.hex", folder), "utf8").trim().split(/\r?\n/)) {
    const [name, bytes] = line.split(" ");
    cpp.set(name, [...(cpp.get(name) ?? []), bytes]);
}
const rows = readFileSync(new URL("ros-handlers.csv", folder), "utf8").trim().split(/\r?\n/);
assert.equal(rows.length, [...cpp.values()].reduce((n, v) => n + v.length, 0));

const hex = bytes => Buffer.from(bytes).toString("hex");
const got = new Map();
const keep = (name, publication) => got.set(name, [...(got.get(name) ?? []), hex(publication.bytes)]);
const f32 = values => new Uint8Array(new Float32Array(values).buffer);

async function once(name, description, call, payload) {
    const handler = await createRosHandler(wasm, description);
    const result = handler.advance(call, payload);
    result.publications.forEach((p, i) => keep(Array.isArray(name) ? name[i] : name, p));
    handler.close();
    return result;
}

await once("clock", { kind: "clock", rate: 0, topic: "/clock" }, { time: 12.345678901, dt: 0.01 });
const body = await once(["body_pose", "body_twist", "body_accel"], { kind: "body", rate: 0, name: "chassis", topic: "~" }, {
    time: 3.25, dt: 0.01,
    body: {
        position: [1.5, -2.25, 0.75], rotation: [0.5, 0.5, -0.5, 0.5], linearVelocity: [0.1, 0.2, 0.3],
        angularVelocity: [-0.4, 0.5, -0.6], linearAcceleration: [7, 8, 9], angularAcceleration: [-1, -2, -3],
    },
});
assert.deepEqual(body.publications.map(p => p.topic), ["~/pose", "~/twist", "~/accel"]);
await once("tf", { kind: "tf", rate: 0 }, {
    time: 3.25, dt: 0.01,
    transforms: [
        { parent: "base", child: "wheel_fl", translation: [0.1, 0.2, 0.3], rotation: [1, 0, 0, 0] },
        { parent: "base", child: "lidar", translation: [1, 0, 2], rotation: [0.5, -0.5, 0.5, -0.5] },
    ],
});
const samples = {
    accelerometer: ["acceleration", [[0.1, -9.81, 0.3], [0.2, -9.7, 0.35], [0.05, -9.9, 0.2]]],
    gyroscope: ["angularVelocity", [[0.01, 0.02, -0.03], [0.015, -0.02, 0.04], [-0.01, 0, 0.05]]],
    magnetometer: ["magneticField", [[2.1e-5, -1.2e-5, 4.0e-5], [2.2e-5, -1.1e-5, 4.1e-5], [2.0e-5, -1.3e-5, 3.9e-5]]],
};
for (const [name, [axis, values]] of Object.entries(samples)) {
    const handler = await createRosHandler(wasm, { kind: "sensor", axis, rate: 0, frame: "imu_link", topic: "/sensor" });
    values.forEach((sample, k) => keep(name, handler.advance({ time: 1.0 + 0.1 * k, dt: 0.1, sample }).publications[0]));
    handler.close();
}
const gps = await createRosHandler(wasm, { kind: "gps", rate: 0, frame: "gps", topic: "/gps", reference: [-89.4, 43.07, 260] });
for (const [latitude, longitude, altitude, time] of [[43.0701, -89.3999, 261.5, 0.5], [43.0702, -89.3998, 262, 0.6], [43.0699, -89.4002, 261, 0.7]]) {
    keep("gps", gps.advance({ time: 0.1, dt: 0.1, fix: { latitude, longitude, altitude, time } }).publications[0]);
}
const pixels = Uint8Array.from({ length: 16 }, (_, i) => i * 17);
await once("camera", { kind: "camera", rate: 0, frame: "camera", topic: "/camera", width: 2, height: 2 }, { time: 2.5, dt: 0.1, subscribers: 1 }, pixels);
await once("lidar_cloud", { kind: "lidar", message: "pointCloud2", rate: 0, sensorRate: 10, frame: "lidar", topic: "/cloud", width: 2, height: 1, hfov: 1.5707964, maxDistance: 25 },
    { time: 2.5, dt: 0.1, subscribers: 1 }, f32([1, 2, 3, 0.5, -1.5, 0.25, 8, 1]));
await once("lidar_scan", { kind: "lidar", message: "laserScan", rate: 0, sensorRate: 10, frame: "lidar", topic: "/scan", width: 4, height: 1, hfov: 1.5707964, maxDistance: 25 },
    { time: 2.5, dt: 0.1, subscribers: 1, row: true }, f32([1, 2.5, 3.25, 25, 0.1, 0.2, 0.3, 0.4]));
const model = await once("robot_model", { kind: "robotModel", model: '<robot name="r"><link name="a"/></robot>', topic: "/robot_description" }, { time: 0 });
assert.deepEqual([model.publications[0].reliable, model.publications[0].latched, model.publications[0].depth], [true, true, 1]);

// The messages that a driver and a Viper controller publish are read back by the subscribing handlers.
const bytes = name => Uint8Array.from(Buffer.from(cpp.get(name)[0], "hex"));
const driver = await createRosHandler(wasm, { kind: "driverInputs", rate: 0, topic: "/driver" });
assert.equal(driver.receive(bytes("driver_inputs")), true);
assert.deepEqual(driver.advance({ time: 0, dt: 0.1 }).inputs, [0.25, 0.5, 0.125]);
assert.equal(driver.receive(bytes("clock")), false);
assert.equal(driver.receive(bytes("driver_inputs_full")), true);
assert.deepEqual(driver.advance({ time: 0.1, dt: 0.1 }).inputs, [-0.75, 1, 0.0625]);
const viper = await createRosHandler(wasm, { kind: "viper", rate: 0, topic: "/viper" });
assert.equal(viper.receive(bytes("viper")), true);
const actions = viper.advance({ time: 0, dt: 0.1 }).actions;
assert.deepEqual(actions.steering, [[0.1, 2], [-0.2, null]]);
assert.deepEqual(actions.stallTorque, [[1.5, 1]]);
assert.deepEqual(actions.noLoadSpeed.map(([, wheel]) => wheel), [0, 1, 2, 3]);

for (const name of ["driver_inputs", "driver_inputs_full", "viper"]) got.set(name, cpp.get(name));
assert.deepEqual([...got.keys()].sort(), [...cpp.keys()].sort());
for (const [name, expected] of cpp) assert.deepEqual(got.get(name), expected, name);
// No subscriber: the camera builds nothing.
const camera = await createRosHandler(wasm, { kind: "camera", rate: 0, frame: "camera", topic: "/camera", width: 2, height: 2 });
assert.deepEqual(camera.advance({ time: 1, dt: 0.1, subscribers: 0 }, pixels).publications, []);
console.log(`ros handlers ok ${rows.length}`);
