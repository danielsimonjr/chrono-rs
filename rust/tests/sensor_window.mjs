// Replay sensor-window.csv through Wasm: the point cloud windows of the lidar and the radar, with the bounds of
// sensor_window.rs; the matrices pass as f32.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const filters = await createImageFilters(module);
const csv = await readFile(new URL("sensor-window.csv", import.meta.url), "utf8");
const kinds = ["lidar", "radar", "clusters"];
const counts = [0, 0, 0, 0];
let kind, clusters, view, input, drawn;
for (const line of csv.trim().split("\n")) {
    const [row, , ...v] = line.split(",").map(Number);
    counts[row]++;
    if (row === 0) {
        kind = kinds[v[0]];
        clusters = v[1];
        view = kind === "lidar" ? { zoom: v[3] } : { hFov: v[3], vFov: v[4], near: v[5], far: v[6] };
        [input, drawn] = [[], []];
    } else if (row === 1) {
        const { matrix, size } = filters.cloudWindow(kind, view);
        assert.deepEqual(size ?? { width: 640, height: 480 }, { width: v[0], height: v[1] });
        matrix.forEach((a, i) => assert.ok(Math.abs(a - v[2 + i]) <= 2 ** -23 * Math.max(Math.abs(v[2 + i]), 1e-2), `${line} ${i}: ${a}`));
    } else if (row === 2) {
        const stride = kind === "lidar" ? 4 : 8;
        input.push(...v.slice(0, stride));
        drawn.push(...v.slice(stride));
    } else {
        assert.equal(drawn.length, 6 * v[0]);
        const points = Float32Array.from(input.length ? input : new Array(8).fill(1));
        assert.deepEqual(filters.cloudVertices(points, kind, { clusters }), Float32Array.from(drawn));
    }
}
assert.deepEqual(counts, [21, 21, 156, 21]);

// The images of sensor_window.rs.
const pixels = (image, w) => Array.from({ length: image.length / 4 }, (_, i) => [i % w, Math.floor(i / w), ...image.slice(4 * i, 4 * i + 3)])
    .filter(p => p[2] || p[3] || p[4]);
const quarter = { hFov: Math.PI / 2, vFov: Math.PI / 2, near: 0.5, far: 100 };
const near = Float32Array.of(10, -4.8, 4.9, 0, 0, 0, 0.25, 0);
assert.deepEqual(pixels(filters.drawCloud(near, "radar", { ...quarter, width: 40, height: 20 }), 40), [[29, 14, 191, 64, 0]]);
assert.equal(filters.drawCloud(near, "radar", quarter).length, 4 * 960 * 960);
const cluster = Float32Array.of(10, 0.1, 0.1, 0, 0, 0, 1, 1);
assert.deepEqual(pixels(filters.drawCloud(cluster, "clusters", { ...quarter, clusters: 2, width: 41, height: 21 }), 41),
    [[20, 10, 128, 128, 64]]);
assert.deepEqual(pixels(filters.drawCloud(Float32Array.of(0, 0, 10, 1), "lidar", { zoom: 1, width: 101, height: 100 }), 101),
    [[50, 71, 0, 255, 0]]);

const point = Float32Array.of(0, 0, 0, 1);
for (const refused of [
    () => filters.cloudWindow("lidar", { zoom: 0 }), () => filters.cloudWindow("lidar", { zoom: NaN }),
    () => filters.cloudWindow("radar", { ...quarter, hFov: 3.15 }), () => filters.cloudWindow("radar", { ...quarter, near: 100 }),
    () => filters.cloudWindow("camera", {}), () => filters.cloudVertices(new Float32Array(3), "lidar"),
    () => filters.cloudVertices(new Float32Array(0), "lidar"), () => filters.cloudVertices(undefined, "lidar"),
    () => filters.cloudVertices(cluster, "clusters", { clusters: -1 }), () => filters.cloudVertices([0, 0, 0, 1], "lidar"),
    () => filters.drawCloud(point, "lidar", { zoom: 1 }), () => filters.drawCloud(point, "lidar", { zoom: 1, width: 2049, height: 1024 }),
]) assert.throws(refused, RangeError);

// The largest clouds and image in a fresh instance, one point above, and the input after a refusal.
const peaks = [];
for (const [name, code, stride] of [["lidar", 0, 4], ["radar", 1, 8]]) {
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const view = code ? [1, 1, 0.1, 100] : [1, 0, 0, 0];
    const fill = n => {
        const at = wasm.image_input(true, stride * n) >>> 0;
        assert.ok(at);
        new Float32Array(wasm.memory.buffer, at, stride * n).fill(0.5);
        return at;
    };
    const largest = 2 ** 20;
    if (!code) {
        const at = fill(largest + 1);
        for (const op of [0, 2]) assert.equal(wasm.image_cloud(op, code, 0, 8, 8, ...view), -1);
        assert.equal(wasm.image_output(true) >>> 0, at);
        assert.equal(new Float32Array(wasm.memory.buffer, at, 1)[0], 0.5);
    } else {
        assert.equal(wasm.image_input(true, stride * largest + 1), 0);
    }
    const at = fill(largest);
    assert.equal(wasm.image_cloud(2, code, 0, 2048, 1025, ...view), -1);
    assert.equal(wasm.image_cloud(3, code, 0, 8, 8, ...view), -1);
    assert.equal(wasm.image_cloud(2, 3, 0, 8, 8, ...view), -1);
    assert.equal(wasm.image_output(true) >>> 0, at);
    assert.equal(wasm.image_cloud(2, code, 0, 2048, 1024, ...view), 2 ** 23);
    assert.equal(wasm.image_cloud(0, code, 0, 0, 0, ...view), 6 * largest);
    peaks.push(wasm.memory.buffer.byteLength / 2 ** 20);
    assert.ok(peaks.at(-1) < 96, `${name}: ${peaks.at(-1)} MiB`);
}
console.log(`sensor_window.mjs: ${counts[1]} windows, ${Math.max(...peaks).toFixed(1)} MiB`);
