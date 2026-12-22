// `raySensors` on the CPU against the older scan calls of the same world.
// Usage: node rust/tests/ray_sensors.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { cameras, lidars, materials, radars, rayWorld } from "./ray-scene.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await rayWorld(createSystem, source);
const plain = await world.raySensors();

function compare(actual, expected, scale = () => 1) {
    assert.equal(actual.data.length, expected.data.length);
    let hits = 0;
    for (let i = 0; i < actual.data.length; i += 6) {
        const [a, b] = [actual, expected].map(frame => frame.data.subarray(i, i + 6));
        assert.equal(a[2], b[2], `body at ${i / 6}`);
        const factor = b[2] < 0 ? 1 : scale(b[2]);
        for (const k of [0, 3, 4, 5]) assert.ok(Math.abs(a[k] - b[k]) < 1e-9, `${i / 6} ${k}: ${a[k]} ${b[k]}`);
        assert.ok(Math.abs(a[1] - factor * b[1]) < 1e-9, `intensity at ${i / 6}`);
        hits += b[0] > 0;
    }
    return hits;
}

const before = world.checkpoint();
let hits = 0;
for (const options of lidars) hits += compare(await plain.lidar(options), world.scan(options));
assert.ok(hits > 2000, `${hits} hits`);
assert.deepEqual(world.checkpoint(), before);

// The intensity of each body. One sample per beam, because a mean mixes bodies.
const rich = await world.raySensors({ materials });
const tone = body => materials[body].lidarIntensity ?? 1;
for (const options of lidars.slice(0, 2)) compare(await rich.lidar(options), world.scan(options), tone);
// A new set of sensors ends the old one.
await assert.rejects(plain.lidar(lidars[0]), RangeError);

// The radar and the cameras of the same world, with the values of the materials.
const backscatter = materials.map(m => m.radarBackscatter ?? 1);
const labels = materials.map(m => m.label ?? [0, 0]);
for (const [actual, expected] of [
    ...await Promise.all(radars.map(async o => [await rich.radar(o), world.radar({ ...o, backscatter })])),
    ...await Promise.all(cameras.map(async o => [await rich.surfaceCamera(o), world.surfaceCamera({ ...o, labels })])),
]) {
    assert.equal(actual.data.length, expected.data.length);
    for (const [i, v] of expected.data.entries()) {
        assert.ok(Math.abs(actual.data[i] - v) < 1e-9, `${i}: ${actual.data[i]} ${v}`);
    }
}
await assert.rejects(async () => rich.radar({ mount: 5, velocity: [1, 0, 0] }), RangeError);
await assert.rejects(async () => rich.surfaceCamera({ lens: "fisheye" }), RangeError);

// An exposure against the opening key of a scan window. Every call can use it.
for (const options of lidars) {
    rich.advance();
    const window = world.beginScan(options);
    world.step(0.125);
    rich.advance({ exposure: true });
    const moving = await rich.lidar(options);
    const expected = window.finish();
    if (options.beam) continue; // the materials change a mean
    compare(moving, expected, tone);
    compare(await rich.lidar(options), expected, tone);
    // Without an exposure the image is still.
    rich.advance();
    compare(await rich.lidar(options), world.scan(options), tone);
}

// A free sensor that moves by itself sees a still world from each column pose.
rich.advance();
const from = { position: [0, 0, 0] }, end = [1, 0.5, 0];
const base = { ...lidars[0], width: 4, position: end };
const swept = await rich.lidar({ ...base, from });
for (const column of [0, 1, 2, 3]) {
    const still = world.scan({ ...base, position: end.map(x => x * column / 4) });
    for (let row = 0; row < base.height; ++row) {
        const [a, b] = [swept, still].map(frame => frame.hit(column, row)?.range ?? 0);
        assert.ok(Math.abs(a - b) < 1e-9, `${column} ${row}: ${a} ${b}`);
    }
}

for (const bad of [{ far: Number.MAX_VALUE * 10 }, { near: 1, far: 1 }, { mount: 9 }, { width: 0 },
    { mount: 0, from }]) {
    await assert.rejects(async () => rich.lidar(bad), RangeError);
}
await assert.rejects(world.raySensors({ materials: materials.slice(1) }), RangeError);
await assert.rejects(world.raySensors({ materials: [{ colour: 1 }] }), RangeError);
await assert.rejects(world.raySensors({ backend: "cuda" }), RangeError);
rich.dispose();

// The lidar shader of OptiX, optix-sensors.csv: the scene at rest. The world has
// no vertex normals and materials per face, so this compares the ranges.
{
    const [rest] = (await readFile(new URL("optix-sensors.csv", import.meta.url), "utf8")).split("w,1\n");
    const table = rest.trim().split("\n").map(row => row.split(","));
    const rows = tag => table.filter(row => row[0] === tag).map(row => row.slice(1).map(Number));
    const [vertices, triangles] = [rows("v"), rows("f").map(row => row.slice(0, 3))];
    const world = await createSystem(source);
    world.reset([0, 0, 0]);
    for (const [kind, ...v] of rows("o")) {
        const [a, b, c] = v;
        const shape = [
            () => ({ box: [a, b, c] }),
            () => ({ radius: a }),
            () => ({ cylinder: [a, c] }),
            () => ({ mesh: { vertices: vertices.map(([x, y, z]) => [a * x, b * y, c * z]), triangles } }),
        ][kind]();
        const body = world.addBody({ ...shape, position: v.slice(3, 6) });
        world.setOrientation(body, v.slice(6, 10));
        world.setCollisionFilter(body, 0, 0);
    }
    const sensors = await world.raySensors();
    const scans = [];
    for (const [tag, ...row] of table) {
        const v = row.map(Number);
        if (tag === "s") scans.push({ v, returns: [] });
        if (tag === "r") scans.at(-1).returns.push(v);
    }
    let count = 0;
    for (const { v, returns } of scans.filter(scan => scan.v[0] < 2)) {
        const [, width, height] = v;
        const [fov, minElevation, maxElevation, near, far, sampleRadius, shape, horizontal, vertical] = v.slice(19);
        const frame = await sensors.lidar({
            width, height, fov: Math.min(fov, 2 * Math.PI), minElevation, maxElevation, near, far: 1.5 * far,
            position: v.slice(3, 6), rotation: v.slice(6, 10),
            // The shader traces to 1.5 times the distance of the sensor.
            // One nearest sample per beam. The reduction is another filter.
            ...(sampleRadius > 1 ? { beam: { sampleRadius, horizontal, vertical,
                shape: ["elliptical", "rectangular"][shape], mode: "first" } } : {}),
        });
        const samples = (2 * sampleRadius - 1) ** 2;
        assert.equal(returns.length, samples * width * height);
        if (samples > 1) continue;
        for (const [i, [range]] of returns.entries()) {
            const hit = frame.hit(i % width, Math.floor(i / width));
            assert.equal(hit !== null, range > 0, `ray ${i}`);
            if (!hit) continue;
            // A hit point moves by 6e-6 m in the f32 shader.
            assert.ok(Math.abs(hit.range - range) * Math.max(hit.intensity, 1e-3) < 6e-6, `ray ${i}: ${hit.range} ${range}`);
            count++;
        }
    }
    assert.ok(count > 200, `${count} C++ returns`);
    sensors.dispose();
}
console.log(`ray sensors: ${hits} hits`);
