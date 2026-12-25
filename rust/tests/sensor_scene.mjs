// Replay sensor-scene.csv and sensor-nvdb-shape.txt through Wasm, as sensor_scene.rs: the fog distance, the sprite list,
// deformable meshes and ChNVDBVolume. Usage: node rust/tests/sensor_scene.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const table = (await read("sensor-scene.csv")).trim().split("\n").map(line => line.split(","));
const rows = tag => table.filter(r => r[0] === tag).map(r => r.slice(1).map(Number));
const triples = list => Array.from({ length: list.length / 3 }, (_, i) => list.slice(3 * i, 3 * i + 3));
const sm = await createSensorManager(module);

// The volume bodies and the archive of their shape.
let volumes = 0;
for (const r of rows("v")) {
    const { mass, inertia, shape } = sm.volume({ size: r.slice(0, 3), density: r[3], visualize: r[4] === 1 });
    [mass, ...inertia].forEach((v, k) => assert.ok(Math.abs(v - r[5 + k]) <= 1e-15 * r[5 + k]));
    assert.equal(shape !== null, r[12] === 1);
    if (shape) assert.deepEqual(shape.lengths, r.slice(13));
    volumes++;
}
assert.equal(volumes, 8);
assert.equal(sm.volume({ size: [1, 1, 1], density: 1, visualize: false }).shape, null);
for (const bad of [{ size: [0, 1, 1], density: 1 }, { size: [1, 1, 1], density: -1 }, { size: [1, 1], density: 1 }]) {
    assert.throws(() => sm.volume(bad), RangeError);
}
const file = await read("sensor-nvdb-shape.txt");
const cut = file.indexOf("\n");
const archive = file.slice(cut + 1);
const compact = text => text.replace(/\s/g, "");
const shape = sm.volumeShape(archive);
assert.deepEqual({ ...shape, archive: compact(shape.archive) }, { visible: true, mutable: false, doubleFaced: false,
    lengths: file.slice(0, cut).split(",").map(Number), archive: compact(archive) });
assert.equal(sm.volumeShape(archive.replace('"is_mutable"\t: false', '"is_mutable" : true')).mutable, true);
// The longest text and one byte more.
assert.equal(sm.volumeShape(archive.padEnd(8192)).visible, true);
for (const bad of [archive.padEnd(8193), "{}", archive.replace("0.7", "-0.7")]) {
    assert.throws(() => sm.volumeShape(bad), RangeError);
}

// The sprite list.
{
    const m = sm.manager();
    const [first, second] = rows("s");
    assert.deepEqual(m.sprites(), []);
    for (const body of [3, 1, 3]) m.addSprite(body);
    assert.deepEqual(m.sprites(), first);
    m.setSprites([4, 0, 2, 1]);
    m.addSprite(3);
    assert.deepEqual(second.map((_, i) => m.sprite(i)), second);
    for (const bad of [() => m.sprite(5), () => m.addSprite(-1), () => m.addSprite(0.5), () => m.addSprite(2 ** 32),
        () => m.setSprites([1, NaN]), () => m.setSprites(new Array(4097).fill(1))]) {
        assert.throws(bad, RangeError);
        assert.deepEqual(m.sprites(), second);
    }
    m.setSprites(new Array(4096).fill(2 ** 32 - 1));
    assert.throws(() => m.addSprite(1), RangeError);
    assert.equal(m.sprites().length, 4096);
    m.setSprites([]);
    assert.deepEqual(m.sprites(), []);
    m.dispose();
}

// The fog distance: 3 * 2^-24 of the value, as in sensor_scene.rs.
const world = await createSystem(module);
world.reset([0, 0, 0]);
const n = 5;
const sheet = Array.from({ length: n * n }, (_, i) => [0.25 * (i % n) - 0.5, 0.25 * Math.floor(i / n) - 0.5, 0]);
const triangles = Array.from({ length: (n - 1) ** 2 }, (_, i) => {
    const k = Math.floor(i / (n - 1)) * n + i % (n - 1);
    return [[k, k + 1, k + n + 1], [k, k + n + 1, k + n]];
}).flat();
const place = (target, vertices) => {
    for (const x of [0, 2]) {
        const body = target.addBody({ mesh: { vertices, triangles }, position: [x, 0, 0] });
        target.setCollisionFilter(body, 0, 0);
    }
    target.setCollisionFilter(target.addBody({ radius: 0.4, position: [-2, 0, 0] }), 0, 0);
};
place(world, sheet);
const sensors = await world.raySensors();
let distances = 0;
for (const [distance, ...expected] of rows("f")) {
    const value = sensors.fogScattering(distance);
    for (const e of expected) assert.ok(Math.abs(value - e) <= 1.8e-7 * e, `${distance}: ${value}`);
    distances++;
}
assert.equal(distances, 11);
assert.throws(() => sensors.fogScattering(NaN), RangeError);
assert.throws(() => sensors.fogScattering("1"), RangeError);
const down = { width: 60, height: 40, fov: 1.2, position: [0, 0, 4], rotation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] };
const foggy = { ...down, fog: true, fogColor: [0.5, 0.6, 0.7] };
const image = async options => (await sensors.colorCamera(options)).data;
assert.deepEqual(await image({ ...foggy, fogDistance: 9 }), await image({ ...foggy, fogScattering: sensors.fogScattering(9) }));
assert.notDeepEqual(await image({ ...foggy, fogDistance: 9 }), await image(foggy));

// Deformed meshes: the image of a world whose meshes have these vertices from the start.
const [input] = rows("d");
const vertices = triples(input.slice(2, 2 + 3 * input[0]));
const flat = await image(down);
assert.equal(await sensors.deformMesh(1, { vertices }), 1);
const one = await image(down);
assert.notDeepEqual(one, flat);
assert.equal(await sensors.deformMesh(0, { vertices }), 1);
const both = await image(down);
assert.notDeepEqual(both, one);
const other = await createSystem(module);
other.reset([0, 0, 0]);
place(other, vertices);
const direct = await other.raySensors();
assert.deepEqual(both, (await direct.colorCamera(down)).data);
for (const [body, mesh] of [[0, { vertices: vertices.slice(1) }], [0, { vertices: [...vertices, [0, 0, 0]] }],
    [0, { vertices: vertices.map(v => [v[0], NaN, v[2]]) }], [2, { vertices }],
    [3, { vertices }], [0, { vertices: 5 }]]) {
    await assert.rejects(sensors.deformMesh(body, mesh), RangeError);
    assert.deepEqual(await image(down), both);
}
// A step of the world keeps the deformed mesh.
sensors.advance();
assert.deepEqual(await image(down), both);
sensors.dispose();

// The largest mesh of a body, 2^16 vertices and triangles, keeps the Wasm memory below 96 MiB. One vertex more is
// refused before it reaches the module, and the scene stays.
const large = await createSystem(module);
large.reset([0, 0, 0]);
const side = 256;
const wide = Array.from({ length: side * side }, (_, i) => [(i % side) / 64 - 2, Math.floor(i / side) / 64 - 2, 0]);
const faces = Array.from({ length: 2 ** 15 }, (_, i) => {
    const k = Math.floor(i / (side - 1)) * side + i % (side - 1);
    return [[k, k + 1, k + side + 1], [k, k + side + 1, k + side]];
}).flat();
large.setCollisionFilter(large.addBody({ mesh: { vertices: wide, triangles: faces } }), 0, 0);
const many = await large.raySensors();
const waves = height => wide.map(([x, y]) => [x, y, height * Math.sin(3 * x)]);
assert.equal(await many.deformMesh(0, { vertices: waves(0.3) }), 1);
assert.equal(await many.deformMesh(0, { vertices: waves(0.2) }), 1);
const wave = (await many.colorCamera(down)).data;
const memory = many.memoryBytes();
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
await assert.rejects(many.deformMesh(0, { vertices: [...waves(0.1), [0, 0, 0]] }), RangeError);
assert.equal(many.memoryBytes(), memory);
assert.deepEqual((await many.colorCamera(down)).data, wave);
many.dispose();
console.log(`sensor_scene.mjs: ${volumes} volumes, ${distances} fog distances, ${(memory / 2 ** 20).toFixed(1)} MiB with 2^16 vertices`);
