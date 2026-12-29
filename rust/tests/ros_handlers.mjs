// The chrono_ros handlers in Wasm against the bytes of the chrono_ros core codec.
// Usage: node rust/tests/ros_handlers.mjs chrono_rs.wasm
// ros-handlers.hex and ros-handlers.csv come from src/tests/rust/ros-handlers.sh.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRosHandler, createRosImu, rosMessageRead, rosSchema } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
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
    magnetometer: ["magneticField", [[0.305, -0.2, 0.0], [0.205, -0.1, 0.1], [0.2, -0.13, 0.39]]],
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
// ChROSHandler::Initialize: the endpoints of the C++ CreatePublisher and
// CreateSubscription calls; a sensor without its access filter fails.
const init = async description => {
    const h = await createRosHandler(wasm, description);
    try {
        return h.initialize();
    } finally {
        h.close();
    }
};
const endpoint = (topic, type, reliable, latched, depth, subscribe = false) => ({ topic, type, subscribe, reliable, latched, depth });
assert.deepEqual(await init({ kind: "clock", rate: 0, topic: "/clock" }), [endpoint("/clock", "rosgraph_msgs/msg/Clock", false, false, 1)]);
assert.deepEqual((await init({ kind: "body", rate: 0, name: "chassis", topic: "/b" })).map(e => e.topic), ["/b/pose", "/b/twist", "/b/accel"]);
assert.deepEqual(await init({ kind: "tf", rate: 0 }), [endpoint("/tf", "tf2_msgs/msg/TFMessage", true, false, 10)]);
assert.deepEqual(await init({ kind: "robotModel", model: "<robot/>", topic: "/robot_description" }),
    [endpoint("/robot_description", "std_msgs/msg/String", true, true, 1)]);
assert.deepEqual(await init({ kind: "driverInputs", rate: 0, topic: "/cmd" }),
    [endpoint("/cmd", "chrono_ros_interfaces/msg/DriverInputs", true, false, 10, true)]);
assert.deepEqual(await init({ kind: "viper", rate: 0, topic: "/viper" }),
    [endpoint("/viper", "chrono_ros_interfaces/msg/ViperDCMotorControl", true, false, 10, true)]);
for (const [axis, filter, type] of [["acceleration", "ChFilterAccelAccess", "sensor_msgs/msg/Imu"],
    ["angularVelocity", "ChFilterGyroAccess", "sensor_msgs/msg/Imu"], ["magneticField", "ChFilterMagnetAccess", "sensor_msgs/msg/MagneticField"]]) {
    const description = { kind: "sensor", axis, rate: 0, frame: "imu", topic: "/imu" };
    assert.deepEqual(await init(description), [endpoint("/imu", type, true, false, 10)]);
    await assert.rejects(init({ ...description, filters: ["ChFilterGrayscale"] }), { message: filter });
    assert.deepEqual(await init({ ...description, filters: ["ChFilterGrayscale", filter] }), [endpoint("/imu", type, true, false, 10)]);
}
await assert.rejects(createRosHandler(wasm, { kind: "sensor", axis: "acceleration", topic: "/imu", frame: "imu", filters: ["NoSuchFilter"] }));
await assert.rejects(createRosHandler(wasm, { kind: "sensor", axis: "acceleration", topic: "/imu", frame: "imu",
    filters: Array(257).fill("ChFilterGrayscale") }));
await assert.rejects(createRosHandler(wasm, { kind: "clock", topic: "/clock", filters: [] }));
await assert.rejects(init({ kind: "gps", rate: 0, frame: "gps", topic: "/gps", reference: [0, 0, 0], filters: [] }), { message: "ChFilterGPSAccess" });
await assert.rejects(init({ kind: "camera", rate: 0, frame: "c", topic: "/c", width: 2, height: 2, filters: ["ChFilterR8Access"] }),
    { message: "ChFilterRGBA8Access" });
for (const [message, filter, type] of [["pointCloud2", "ChFilterXYZIAccess", "sensor_msgs/msg/PointCloud2"],
    ["laserScan", "ChFilterDIAccess", "sensor_msgs/msg/LaserScan"]]) {
    const description = { kind: "lidar", message, rate: 0, sensorRate: 10, frame: "l", topic: "/l", width: 4, height: 1, hfov: 1, maxDistance: 50 };
    await assert.rejects(init({ ...description, filters: [] }), { message: filter });
    assert.deepEqual(await init({ ...description, filters: [filter] }), [endpoint("/l", type, false, false, 5)]);
}
await assert.rejects(init({ kind: "clock", rate: 0, topic: "" }), { message: "config" });

// ChROSTFHandler::AddTransform of two bodies against ros-tf.csv (1e-12).
const tfRows = readFileSync(new URL("ros-tf.csv", folder), "utf8").trim().split(/\r?\n/).map(l => l.split(","));
const bodyFrames = tfRows.filter(r => r[0] === "0").map(r => ({ position: r.slice(3, 6).map(Number), rotation: r.slice(6, 10).map(Number) }));
const pairs = tfRows.filter(r => r[0] === "1");
const tf = await createRosHandler(wasm, { kind: "tf", rate: 0, bodyTransforms: pairs.map(r => ({
    parent: +r[1], parentName: `body${r[1]}`, child: +r[2], childName: `body${r[2]}` })) });
const tfMessage = tf.advance({ time: 0.5, dt: 0.01, bodies: bodyFrames }).publications[0];
assert.equal(tfMessage.type, "tf2_msgs/msg/TFMessage");
const tfSchema = await rosSchema(wasm, { type: "tf2_msgs/msg/TFMessage" });
const axes = ["translation.x", "translation.y", "translation.z", "rotation.w", "rotation.x", "rotation.y", "rotation.z"];
const calls = pairs.flatMap((_, i) => [["message", "transforms", i], ["string", "header.frame_id"], ["string", "child_frame_id"],
    ...axes.map(a => ["double", `transform.${a}`]), ["up"]]);
const read = await rosMessageRead(wasm, tfSchema, hex(tfMessage.bytes), calls);
let worst = 0;
const values = read.filter(v => typeof v === "number" || typeof v === "string");
pairs.forEach((r, i) => {
    const got = values.slice(9 * i, 9 * i + 9);
    assert.deepEqual(got.slice(0, 2), [`body${r[1]}`, `body${r[2]}`]);
    got.slice(2).forEach((g, k) => { worst = Math.max(worst, Math.abs(g - Number(r[3 + k]))); });
});
assert.ok(worst <= 1e-12, `tf ${worst}`);
assert.throws(() => tf.advance({ time: 0.6, dt: 0.01, bodies: bodyFrames.slice(0, 2) }));
await assert.rejects(createRosHandler(wasm, { kind: "tf", bodyTransforms: [{ parent: -1, child: 0 }] }));
await assert.rejects(createRosHandler(wasm, { kind: "tf", frameTransforms: [{ parent: 0, frame: { position: [0, 0], rotation: [1, 0, 0, 0] } }] }));
const urdfTf = await createRosHandler(wasm, { kind: "tf", rate: 0, urdfBodies: [0, 1],
    urdf: '<robot name="r"><link name="b"/><link name="a"/><joint name="j" type="fixed"><parent link="b"/><child link="a"/></joint></robot>' });
assert.equal(urdfTf.advance({ time: 0, dt: 0, bodies: [bodyFrames[0], bodyFrames[1]] }).publications.length, 1);

// ChROSRobotModelHandler(ChParserURDF&): file names become file:// URIs.
const urdfModel = await createRosHandler(wasm, { kind: "robotModel", topic: "/robot_description", directory: "/d",
    urdf: '<robot name="r"><link name="a"><visual><geometry><mesh filename="m.stl"/></geometry></visual></link></robot>' });
const published = new TextDecoder().decode(urdfModel.advance({ time: 0, dt: 0 }).publications[0].bytes);
assert.ok(published.includes('filename="file:///d/m.stl"'), published);
await assert.rejects(createRosHandler(wasm, { kind: "robotModel", topic: "/r", urdf: "<robot" }));

// Decode the wire fields independently of the byte-for-byte C++ comparison above.
const schemaFor = type => rosSchema(wasm, { type: "sensor_msgs/msg/" + type });
const matrix = ({ elementSize, count, bytes }) => {
    assert.deepEqual([elementSize, count], [8, 9]);
    const data = Buffer.from(bytes, "hex");
    return Array.from({ length: 9 }, (_, i) => data.readDoubleLE(8 * i));
};
const magnetic = await schemaFor("MagneticField");
const components = await rosMessageRead(wasm, magnetic, got.get("magnetometer")[0],
    ["x", "y", "z"].map(k => ["double", "magnetic_field." + k]));
[3.05e-5, -2e-5, 0].forEach((v, i) => assert(Math.abs(v - components[i]) < 1e-19));
const [cov] = await rosMessageRead(wasm, magnetic, got.get("magnetometer")[1], [["blob", "magnetic_field_covariance"]]);
const delta = [-0.05, 0.05, 0.05];
matrix(cov).forEach((v, i) => assert(Math.abs(v - delta[Math.floor(i / 3)] * delta[i % 3] * 1e-8) < 1e-24));

const imuSchema = await schemaFor("Imu");
const noEstimate = [-1, ...Array(8).fill(0)], zeros = Array(9).fill(0);
const imuFields = ["orientation", "angular_velocity", "linear_acceleration"].map(k => ["blob", k + "_covariance"]);
for (const [axis, gyro, accel] of [["acceleration", noEstimate, zeros], ["angularVelocity", zeros, noEstimate]]) {
    const h = await createRosHandler(wasm, { kind: "sensor", axis, rate: 0, frame: "imu", topic: "/imu" });
    const p = h.advance({ time: 1, dt: 0, sample: [0, 0, 0] }).publications[0];
    assert.deepEqual((await rosMessageRead(wasm, imuSchema, hex(p.bytes), imuFields)).map(matrix), [noEstimate, gyro, accel]);
    h.close();
}
const combined = await createRosImu(wasm, { rate: 0 });
const packet = combined.advance(1, 0, [0, 0, 0], [0, 0, 0]);
assert.deepEqual((await rosMessageRead(wasm, imuSchema, hex(packet), imuFields)).map(matrix), [noEstimate, zeros, zeros]);

const nav = await schemaFor("NavSatFix");
for (const [lon, lat, alt] of [[0, 0, 0], [-89.4, 43.07, 260], [179.9995, 0, 0]]) {
    for (const [dx, dy] of [[1 / 1024, 0], [0, 0.001], [1 / 1024, -0.002]]) {
        const h = await createRosHandler(wasm, { kind: "gps", rate: 0, frame: "gps", topic: "/gps", reference: [lon, lat, alt] });
        const send = (longitude, latitude) => h.advance({ time: 4, dt: 0, fix: { longitude, latitude, altitude: alt, time: 1.25 } });
        send(lon, lat);
        const longitude = lon + dx > 180 ? lon + dx - 360 : lon + dx;
        const p = send(longitude, lat + dy).publications[0];
        const [c, ...fields] = await rosMessageRead(wasm, nav, hex(p.bytes), [
            ["blob", "position_covariance"], ["uint", "position_covariance_type"], ["time", "header.stamp"],
            ["double", "longitude"], ["double", "latitude"], ["double", "altitude"]]);
        assert.deepEqual(fields, ["1", 1.25, longitude, lat + dy, alt]);
        const half = 6371000 * Math.PI / 360;
        const d = [half * dx * Math.cos((lat + dy) * Math.PI / 180), half * dy, 0];
        matrix(c).forEach((x, i) => {
            const expected = d[Math.floor(i / 3)] * d[i % 3];
            assert(Math.abs(x - expected) <= 2e-11 * Math.abs(expected));
        });
        h.close();
    }
}

// Decode binary CDR directly for full-sized RGBA frames (without hex expansion).
{
    const h = await createRosHandler(wasm, { kind: "camera", rate: 0, frame: "camera", topic: "/camera", width: 640, height: 480 });
    for (const [time, acquisitionTime, width, height] of [[1.10, 1, 640, 480], [1.11, 1, 640, 480], [1.25, 1.25, 320, 240]]) {
        const rgba = new Uint8Array(width * height * 4);
        for (let i = 0; i < width * height; ++i) rgba.set([i % width, i / width, i >> 16, 255], 4 * i);
        const size = width === 640 ? {} : { width, height };
        const { bytes } = h.advance({ time, dt: 0.01, subscribers: 1, acquisitionTime, ...size }, rgba).publications[0];
        const data = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
        const u32 = offset => data.getUint32(offset, true);
        assert.equal(u32(4) + u32(8) / 1e9, acquisitionTime);
        // Header includes a length-prefixed frame ID. Strings include the trailing NUL.
        const image = 16 + Math.ceil(u32(12) / 4) * 4;
        assert.deepEqual([u32(image), u32(image + 4)], [height, width]);
        const encoding = image + 12;
        assert.equal(new TextDecoder().decode(bytes.slice(encoding, encoding + 5)), "rgba8");
        const stride = encoding + Math.ceil((u32(image + 8) + 1) / 4) * 4;
        assert.deepEqual([u32(stride), u32(stride + 4)], [4 * width, rgba.length]);
        assert.deepEqual(bytes.subarray(stride + 8), rgba);
    }
    assert.throws(() => h.advance({ time: 2, dt: 0, subscribers: 1, width: 1 }, pixels));
    h.close();
}

{
    const cloud = await schemaFor("PointCloud2");
    const h = await createRosHandler(wasm, { kind: "lidar", message: "pointCloud2", rate: 0, sensorRate: 10,
        frame: "lidar", topic: "/cloud", width: 2, height: 2, hfov: 1, maxDistance: 25 });
    const step = { time: 1.1, dt: 0.01, subscribers: 1, compacted: true, acquisitionTime: 0 };
    assert.equal(h.advance({ ...step, compacted: false }).publications.length, 0);
    for (const n of [8, 4, 2, 0]) {
        const xyzi = f32(Array.from({ length: 4 * n }, (_, i) => i + 1));
        const p = h.advance(step, xyzi).publications[0];
        const [data, ...fields] = await rosMessageRead(wasm, cloud, hex(p.bytes), [
            ["blob", "data"], ["time", "header.stamp"], ["uint", "width"], ["uint", "height"],
            ["uint", "point_step"], ["uint", "row_step"]]);
        assert.deepEqual(fields, [0, String(n), "1", "16", String(16 * n)]);
        assert.equal(data.bytes, hex(xyzi));
    }
    assert.throws(() => h.advance(step, new Uint8Array(17)));
    assert.throws(() => h.advance(step, new Uint8Array(9 * 16)));
    h.close();
}

const laser = await schemaFor("LaserScan");
{
    const h = await createRosHandler(wasm, { kind: "lidar", message: "laserScan", rate: 0, sensorRate: 10,
        frame: "lidar", topic: "/scan", width: 2, height: 1, hfov: 1, maxDistance: 25 });
    for (const time of [1.10, 1.11]) {
        const p = h.advance({ time, dt: 0.01, subscribers: 1, row: true, acquisitionTime: 1, collectionWindow: 0.0625 },
            f32([1, 2, 0.1, 0.2])).publications[0];
        const stamp = await rosMessageRead(wasm, laser, hex(p.bytes), [
            ["uint", "header.stamp.sec"], ["uint", "header.stamp.nanosec"]]);
        assert.deepEqual(stamp, ["0", "937500000"]);
    }
    h.close();
}

for (const width of [1, 2, 3, 1024]) {
    const hfov = Math.fround(1.2);
    const h = await createRosHandler(wasm, { kind: "lidar", message: "laserScan", rate: 0, sensorRate: 10, frame: "lidar",
        topic: "/scan", width, height: 1, hfov, maxDistance: 25 });
    const step = { time: 2.5, dt: 0, subscribers: 1 };
    assert.equal(h.advance({ ...step, row: true }).publications.length, 0);
    const ranges = Array.from({ length: width }, (_, i) => 1 + i / 100), intensities = Array(width).fill(0.5);
    const p = h.advance({ ...step, row: true }, f32([...ranges, ...intensities])).publications[0];
    const [min, max, increment, r, a] = await rosMessageRead(wasm, laser, hex(p.bytes), [
        ["double", "angle_min"], ["double", "angle_max"], ["double", "angle_increment"], ["blob", "ranges"], ["blob", "intensities"]]);
    if (width === 1) assert.deepEqual([min, max, increment], [-hfov / 2, -hfov / 2, 0]);
    for (let i = 0; i < width; i++) {
        const ray = hfov * (i / Math.max(1, width - 1) - 0.5);
        assert(Math.abs(min + i * increment - ray) < 1e-7);
    }
    assert(Math.abs(min + (width - 1) * increment - max) < 1e-7);
    assert.equal(r.bytes, hex(f32(ranges)));
    assert.equal(a.bytes, hex(f32(intensities)));
    h.close();
}
console.log(`ros handlers ok ${rows.length}`);

// The motion channels receive world linear derivatives and body angular derivatives.
const baseHandler = await createRosHandler(wasm, { kind: "body", name: "base", topic: "/robot", worldFrame: "map" });
for (const [rotation, local] of [
    [[1, 0, 0, 0], [1, 0, 0]],
    [[Math.SQRT1_2, 0, 0, Math.SQRT1_2], [0, -1, 0]],
    [[1, 2, 3, 4].map(x => x / Math.sqrt(30)), [-2 / 3, 2 / 15, 11 / 15]],
]) {
    const { publications } = baseHandler.advance({ time: 1.25, dt: 0.01, body: {
        position: [1, 2, 3], rotation, linearVelocity: [1, 0, 0], angularVelocity: local,
        linearAcceleration: [2, 0, 0], angularAcceleration: local.map(x => 2 * x),
    } });
    assert.deepEqual(publications.map(p => p.topic), ["/robot/pose", "/robot/twist", "/robot/accel"]);
    for (const [i, p] of publications.entries()) {
        const schema = await rosSchema(wasm, { type: p.type });
        const fields = i === 0 ? ["pose.position.z", "pose.orientation.w"] :
            ["linear", "angular"].flatMap(k => ["x", "y", "z"].map(axis => `${i === 1 ? "twist" : "accel"}.${k}.${axis}`));
        const [frame, stamp, ...values] = await rosMessageRead(wasm, schema, hex(p.bytes),
            [["string", "header.frame_id"], ["time", "header.stamp"], ...fields.map(f => ["double", f])]);
        assert.equal(frame, i === 0 ? "map" : "base");
        assert.equal(stamp, 1.25);
        if (i === 0) assert.deepEqual(values, [3, rotation[0]]);
        else values.forEach((value, j) => assert.ok(Math.abs(value - i * local[j % 3]) < 1e-12));
    }
}
baseHandler.close();
