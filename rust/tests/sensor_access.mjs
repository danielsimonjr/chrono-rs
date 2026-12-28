// Replay sensor-access.csv through Wasm: ChFilterAccess of the ray-traced sensors in the manager, with the comparisons
// of sensor_access.rs, and the limit of all queues.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-access.csv", import.meta.url), "utf8");
const sm = await createSensorManager(module);
const convert = "ChFilterImageHalf4ToRGBA8";
// The sensor class, the filters before the access filter and the bytes of an element.
const graphs = {
    R8: ["camera", [convert, "ChFilterGrayscale"], 1], RGBA8: ["camera", [convert], 4],
    RGBA16: ["physCamera", ["ChFilterRGBDHalf4ToImageHalf4", "ChFilterImageHalf4ToRGBA16"], 8],
    RGBDHalf4: ["physCamera", [], 8], Semantic: ["segmentation", [], 4], Depth: ["depth", [], 4],
    Normal: ["normal", [], 12], DI: ["lidar", [], 8], XYZI: ["lidar", ["ChFilterPCfromDepth"], 16],
    Radar: ["radar", [], 32], RadarXYZ: ["radar", ["ChFilterRadarProcess"], 32],
};
function manager(buffer, lag, collectionWindow, quirks) {
    const [kind, before] = graphs[buffer];
    const sensor = sm.rendered({ kind, rate: 10, lag, collectionWindow });
    for (const f of before) assert.ok(sensor.pushFilter(f));
    assert.ok(sensor.pushFilter({ access: buffer }));
    const m = sm.manager();
    m.setCompiledQuirks(quirks);
    assert.equal(m.addSensor(sensor), 0);
    return { m, place: before.length };
}
let state, buffer, given, reads = 0;
for (const line of csv.trim().split("\n")) {
    const r = line.split(",").map(Number);
    if (r[0] === 0) {
        state?.forEach(s => s.m.dispose());
        buffer = sm.buffers[r[2]];
        state = [true, false].map(quirks => manager(buffer, r[3], r[4], quirks));
        given = [];
    } else if (r[0] === 1) {
        const [width, height, launched, timeStamp, returns, dual, invalid, count] = r.slice(2);
        const clusters = Array.from({ length: count }, (_, i) => ({ centroid: Array(3).fill(launched + i),
            velocity: Array(3).fill(launched + i), amplitude: launched + i }));
        const data = new Uint8Array(width * height * (dual ? 2 : 1) * graphs[buffer][2]).fill(launched);
        const frame = { width, height, data, returns, dual: dual === 1, invalid, clusters };
        for (const { m, place } of state) assert.ok(m.deliver(0, place, { launched, timeStamp }, frame), line);
        given.push(frame);
    } else if (r[0] === 2) {
        for (const { m } of state) assert.ok(m.raySensor(0).setLag(r[2]));
    } else {
        reads++;
        const f = state[0].m.mostRecentBuffer(0, buffer, r[2]);
        const values = f ? [f.width, f.height, f.launched, f.timeStamp, f.returns, +f.dual, f.invalid, f.clusters.length,
            f.data[0], f.data.at(-1)] : Array(10).fill(0);
        const expected = r.slice(3);
        expected[3] = Math.fround(expected[3]);
        assert.deepEqual(values, expected, line);
        if (f) assert.equal(f.data.length, f.width * f.height * graphs[buffer][2]);
        // The documented queue delivers the same launch with its metadata and both echoes of a dual scan.
        const plain = state[1].m.mostRecentBuffer(0, buffer, r[2]);
        assert.equal(plain?.launched ?? 0, r[5], line);
        if (plain) {
            const source = given[plain.launched - 1];
            for (const key of ["returns", "dual", "invalid", "clusters"]) assert.deepEqual(plain[key], source[key], line);
            const cloud = buffer === "XYZI" || buffer === "RadarXYZ";
            assert.deepEqual([plain.width, plain.height], cloud ? [source.returns, 1] : [source.width, source.height], line);
            assert.equal(plain.data.length, cloud ? source.returns * graphs[buffer][2] : source.data.length, line);
            assert.ok(plain.data.every(v => v === plain.launched), line);
        }
    }
}
assert.equal(reads, 737);
state.forEach(s => s.m.dispose());

// Refused frames leave the queue as it is.
const { m, place } = manager("RGBA8", 0.1, 0, false);
const launch = n => ({ launched: n, timeStamp: 0.1 * n });
const small = { width: 1, height: 1, data: new Uint8Array([1, 2, 3, 4]) };
assert.equal(m.mostRecentBuffer(0, "RGBA8", 1), null);
assert.equal(m.deliver(0, 0, launch(1), small), false);
assert.equal(m.deliver(1, place, launch(1), small), false);
assert.equal(m.deliver(0, place, launch(1), { ...small, width: 2 }), false);
assert.equal(m.deliver(0, place, launch(1), { ...small, dual: true }), false);
assert.throws(() => m.deliver(0, place, launch(1), { ...small, data: [1, 2, 3, 4] }), RangeError);
assert.throws(() => m.deliver(0, place, { launched: 1 }, small), RangeError);
assert.equal(m.mostRecentBuffer(0, "RGBA8", 1), null);
assert.throws(() => m.mostRecentBuffer(0, "DI", 1), /does not contain an entry of type ChFilterDIAccess$/);
assert.ok(m.deliver(0, place, launch(1), small));
assert.throws(() => m.mostRecentBuffer(2 ** 32, "RGBA8", 1), RangeError);
assert.equal(m.mostRecentBuffer(0, "RGBA8", 0.1), null);
assert.deepEqual(m.mostRecentBuffer(0, "RGBA8", 1).data, small.data);
// Largest frames: 2^21 pixels of 4 bytes. The queues hold 44 MiB at most, a full queue replaces its oldest frame, and
// the memory stays below 96 MiB.
const large = { width: 2048, height: 1024, data: new Uint8Array(2 ** 23).fill(9) };
for (let n = 2; n < 40; n++) assert.ok(m.deliver(0, place, launch(n), large), `${n}`);
assert.equal(m.mostRecentBuffer(0, "RGBA8", 10).launched, 39);
const others = [];
let held = 0;
for (let i = 0; i < 8; i++) {
    others.push(manager("RGBA8", 0.1, 0, false));
    if (others[i].m.deliver(0, 1, launch(1), large)) held++;
}
assert.equal(held, 4);
assert.ok(sm.memoryBytes() < 96 * 2 ** 20, `${sm.memoryBytes()} bytes`);
others.forEach(o => o.m.dispose());
assert.ok(m.deliver(0, place, launch(40), large));
m.dispose();

// A cloud with few returns keeps the memory of its returns only, also when the frame before was large. The memory of
// an instance never shrinks, so each case has its own.
const cloudFrame = { width: 1024, height: 1024, data: new Uint8Array(2 ** 24), returns: 1 };
async function instance() {
    const one = await createSensorManager(module);
    const sensor = one.rendered({ kind: "lidar", rate: 10, lag: 0.5, collectionWindow: 0 });
    assert.ok(sensor.pushFilter("ChFilterPCfromDepth") && sensor.pushFilter({ access: "XYZI" }));
    const list = one.manager();
    list.addSensor(sensor);
    return { one, list };
}
{
    const { one, list } = await instance();
    for (let n = 1; n <= 12; n++) assert.ok(list.deliver(0, 1, launch(n), cloudFrame), `${n}`);
    assert.equal(list.mostRecentBuffer(0, "XYZI", 9).data.length, 16);
    assert.ok(one.memoryBytes() < 48 * 2 ** 20, `${one.memoryBytes()} bytes`);
}
// The largest frame is read back below 96 MiB, and one element more is refused with the queue as it is.
{
    const { one, list } = await instance();
    const count = (44 * 2 ** 20 - 64) / 16;
    const whole = n => ({ width: n, height: 1, data: new Uint8Array(16 * n).fill(7), returns: n });
    assert.equal(list.deliver(0, 1, launch(1), whole(count + 1)), false);
    assert.equal(list.mostRecentBuffer(0, "XYZI", 9), null);
    assert.ok(list.deliver(0, 1, launch(1), whole(Math.floor(count))));
    assert.equal(list.deliver(0, 1, launch(2), { ...cloudFrame, width: 1, height: 1, data: new Uint8Array(64) }), false);
    assert.equal(list.mostRecentBuffer(0, "XYZI", 9).launched, 1);
    assert.equal(list.mostRecentBuffer(0, "XYZI", 9).data.length, 16 * Math.floor(count));
    assert.ok(one.memoryBytes() < 96 * 2 ** 20, `${one.memoryBytes()} bytes`);
}
// Clusters count before they are decoded.
{
    const one = await createSensorManager(module);
    const sensor = one.rendered({ kind: "radar", rate: 10, lag: 0, collectionWindow: 0 });
    assert.ok(sensor.pushFilter("ChFilterRadarProcess") && sensor.pushFilter({ access: "RadarXYZ" }));
    const list = one.manager();
    list.addSensor(sensor);
    const cluster = { centroid: [1, 2, 3], velocity: [0, 0, 0], amplitude: 1 };
    const frame = { width: 1, height: 1, data: new Uint8Array(32), returns: 1 };
    assert.equal(list.deliver(0, 1, launch(1), { ...frame, clusters: new Array(1.7e6).fill(cluster) }), false);
    assert.equal(list.deliver(0, 1, launch(1), { ...frame, clusters: [{ ...cluster, amplitude: 1e100 }] }), false);
    assert.ok(list.deliver(0, 1, launch(1), { ...frame, clusters: [cluster] }));
    assert.ok(one.memoryBytes() < 4 * 2 ** 20, `${one.memoryBytes()} bytes`);
    // A valid cluster list can be longer than the JS function argument limit.
    assert.ok(list.deliver(0, 1, launch(2), { ...frame, clusters: new Array(131072).fill(cluster) }));
    const latest = list.mostRecentBuffer(0, "RadarXYZ", 1);
    assert.equal(latest.clusters.length, 131072);
    assert.deepEqual(latest.clusters.at(-1), cluster);
}
// The raw export keeps the bytes of a refused frame.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const at = wasm.input_buffer(4) >>> 0;
    new Uint8Array(wasm.memory.buffer, at, 4).set([1, 2, 3, 4]);
    assert.equal(wasm.manager_deliver(0, 0, 0, 1, 1, 1, 0), 0);
    assert.equal(wasm.sensor_text(), 4);
    assert.deepEqual([...new Uint8Array(wasm.memory.buffer, at, 4)], [1, 2, 3, 4]);
    // A model of a wrong length is refused before its values are copied.
    assert.ok(wasm.mesh_values(1 << 22));
    const size = wasm.memory.buffer.byteLength;
    assert.equal(wasm.sensor_change(-1, 0, 7), 0);
    assert.equal(wasm.memory.buffer.byteLength, size);
}

// The raw queue must keep its first frame across invalid writes and reads.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const h = w.manager_new();
    const pending = w.sensor_new_rendered(5, 0, 10, 0, 0, 0.1);
    assert.equal(w.sensor_push(pending, 9, false, false), 1);
    assert.equal(w.sensor_push(pending, 101, false, false), 1);
    assert.equal(w.manager_add(h, pending), 0);
    const send = (launched, stamp, meta) => {
        const src = w.input_buffer(4) >>> 0;
        new Uint8Array(w.memory.buffer, src, 4).set([launched, 2, 3, 4]);
        const offset = w.mesh_values(meta.length) >>> 0;
        new Float64Array(w.memory.buffer, offset, meta.length).set(meta);
        return w.manager_deliver(h, 0, 1, 1, 1, launched, stamp);
    };
    assert.equal(send(1, 0.1, [0, 0, 0]), 1);
    assert.equal(send(2, 0.1, [0, 0, 0, 1]), 0);
    assert.equal(send(3, NaN, [0, 0, 0]), 0);
    assert.equal(w.manager_frame(h, 0, 1, NaN), -1);
    assert.equal(w.manager_frame(h, 0, 99, 1), -1);
    assert.equal(w.manager_frame(h, 1, 1, 1), -1);
    assert.equal(w.manager_frame(h, 0, 1, 0.1), 0);
    assert.equal(w.manager_frame(h, 0, 1, 0.2), 7);
    assert.deepEqual([...new Float64Array(w.memory.buffer, w.output_buffer() >>> 0, 3)], [1, 1, 1]);
}
// Check the same 44 MiB queue boundary directly, including the frame header.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const h = w.manager_new();
    const pending = w.sensor_new_rendered(10, 0, 10, 0, 0, 0);
    assert.equal(w.sensor_push(pending, 20, false, false), 1);
    assert.equal(w.sensor_push(pending, 110, false, false), 1);
    assert.equal(w.manager_add(h, pending), 0);
    const send = count => {
        assert.ok(w.input_buffer(16 * count));
        const ptr = w.mesh_values(3) >>> 0;
        new Float64Array(w.memory.buffer, ptr, 3).set([count, 0, 0]);
        return w.manager_deliver(h, 0, 1, count, 1, 1, 0);
    };
    const count = (44 * 2 ** 20 - 64) / 16;
    assert.equal(send(count + 1), 0);
    assert.equal(w.manager_frame(h, 0, 10, 1), 0);
    assert.equal(send(count), 1);
    assert.equal(w.manager_frame(h, 0, 10, 1), 7);
    assert.equal(new Float64Array(w.memory.buffer, w.output_buffer() >>> 0, 1)[0], count);
}
// Finite JS numbers outside the sensor's f32 range must not produce infinite cluster metadata.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const h = w.manager_new();
    const pending = w.sensor_new_rendered(11, 0, 10, 0, 0, 0);
    assert.equal(w.sensor_push(pending, 26, false, false), 1);
    assert.equal(w.sensor_push(pending, 112, false, false), 1);
    assert.equal(w.manager_add(h, pending), 0);
    assert.ok(w.input_buffer(32));
    const offset = w.mesh_values(10) >>> 0;
    const meta = new Float64Array(w.memory.buffer, offset, 10);
    meta.set([1, 0, 0, 1, 2, 3, 4, 5, 6, 1e100]);
    assert.equal(w.manager_deliver(h, 0, 1, 1, 1, 1, 0), 0);
    assert.equal(w.manager_frame(h, 0, 12, 1), 0);
    meta[9] = 1;
    assert.equal(w.manager_deliver(h, 0, 1, 1, 1, 1, 0), 1);
    assert.equal(w.manager_frame(h, 0, 12, 1), 14);
}
console.log(`sensor_access.mjs: ${reads} reads, ${(sm.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
