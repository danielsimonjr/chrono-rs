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
            width, height, fov: Math.min(fov, 2 * Math.PI), minElevation, maxElevation, near, far,
            position: v.slice(3, 6), rotation: v.slice(6, 10),
            // One nearest sample per beam. The reduction is another filter.
            ...(sampleRadius > 1 ? { beam: { sampleRadius, horizontal, vertical,
                shape: ["rectangular", "elliptical"][shape], compiledQuirks: true, mode: "first" } } : {}),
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

// The clipping defaults of ChLidarSensor.h:103 and ChRadarSensor.h:76: rays
// start at 1e-3 (float), so a sensor inside a sphere of 0.5 mm sees nothing.
{
    const tiny = await createSystem(source, [0, 0, 0]);
    tiny.addBody({ fixed: true, radius: 5e-4 });
    const sensors = await tiny.raySensors();
    const views = [
        options => tiny.scan(options).hit(0, 0),
        options => tiny.radar(options).hit(0),
        async options => (await sensors.lidar(options)).hit(0, 0),
        async options => (await sensors.radar(options)).hit(0),
    ];
    for (const view of views) {
        assert.equal(await view({}), null);
        const hit = await view({ near: 0 });
        assert.ok(Math.abs(hit.range - 5e-4) < 1e-12, `${hit.range}`);
        assert.equal(await view({ near: Math.fround(1e-3) }), null);
    }
    sensors.dispose();
}
// lidar_raygen.cu:61 and radar_raygen.cu:62 trace to 1.5 times the maximum distance.
{
    const far = await createSystem(source, [0, 0, 0]);
    far.addBody({ fixed: true, position: [121, 0, 0], box: [2, 100, 100] });
    const sensors = await far.raySensors();
    assert.ok(Math.abs((await sensors.lidar({ far: 100 })).hit(0, 0).range - 120) < 1e-9);
    assert.ok(Math.abs((await sensors.radar({ far: 100 })).hit(0).range - 120) < 1e-9);
    assert.equal((await sensors.lidar({ far: 79 })).hit(0, 0), null);
    assert.equal((await sensors.radar({ far: 79 })).hit(0), null);
    sensors.dispose();
}
// The velocities of the compiled back-ends of ChRadarSensor. A body at the origin moves
// at 0.5 m/s along X and spins at 2 rad/s about Z. Its radar sits at 1 m along X, turned
// by 90 degrees about X. A sphere 9 m ahead moves at 1 m/s along X, and one 4 m behind
// it is at rest.
{
    const world = await createSystem(source, [0, 0, 0]);
    const base = world.addBody({ radius: 0.1 });
    world.setVelocity(base, [0.5, 0, 0]);
    world.setAngularVelocity(base, [0, 0, 2]);
    const target = world.addBody({ position: [11, 0, 0], radius: 1 });
    world.setVelocity(target, [1, 0, 0]);
    const rotation = [Math.SQRT1_2, Math.SQRT1_2, 0, 0];
    const sensors = await world.raySensors();
    const expected = { false: [0.5, 0, 2], optix: [0.5, -2, 0], vulkan: [0.5, 0, 0] };
    for (const [quirks, velocity] of Object.entries(expected)) {
        const compiledQuirks = quirks === "false" ? false : quirks;
        const options = { position: [1, 0, 0], rotation, mount: base, compiledQuirks };
        for (const hit of [world.radar(options).hit(0), (await sensors.radar(options)).hit(0)]) {
            assert.ok(Math.abs(hit.range - 9) < 1e-9, `${hit.range}`);
            hit.velocity.forEach((v, k) => assert.ok(Math.abs(v - velocity[k]) < 1e-9, `${quirks}: ${hit.velocity}`));
        }
    }
    // A target at rest has no velocity in the compiled back-ends.
    world.setVelocity(target, [0, 0, 0]);
    sensors.advance();
    for (const compiledQuirks of [false, "optix", "vulkan"]) {
        const options = { velocity: [3, 0, 0], position: [1, 0, 0], compiledQuirks };
        for (const hit of [world.radar(options).hit(0), (await sensors.radar(options)).hit(0)]) {
            assert.equal(hit.radialSpeed, compiledQuirks ? 0 : -3);
        }
    }
    assert.throws(() => world.radar({ compiledQuirks: "metal" }), RangeError);
    await assert.rejects(async () => sensors.radar({ compiledQuirks: true }), RangeError);
    sensors.dispose();
}
// The raw export with the largest 32-bit code of the compiled back-end.
{
    const { exports: wasm } = await WebAssembly.instantiate(source);
    // DATA holds the backscatter on input and the returns on output.
    const radar = quirks => (wasm.mesh_values(0), wasm.radar(1, 1, 0, 0, 1e-3, 100, 0, 0, 0, 1, 0, 0, 0, -1, 0, 0, 0, quirks));
    assert.deepEqual([0, 1, 2, 3, 4294967295].map(radar), [9, 9, 9, 0, 0]);
}
console.log(`ray sensors: ${hits} hits`);
