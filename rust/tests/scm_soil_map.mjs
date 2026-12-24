// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
// The ray-cast and recorded-node counters are checked by terrain_scm.mjs.
const contactCounts = ({ hits, patches, active }) => ({ hits, patches, active });

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const world = await createSystem(module);
const plate = world.addBody({ fixed: true, position: [0, 0, 0.125], box: [0.6, 0.6, 0.5] });
const defaults = { kPhi: 2e6, kC: 0, n: 1.1, cohesion: 50, frictionDegrees: 20, janosi: 0.01, elastic: 5e7, damping: 0 };
const base = { kPhi: 512, kC: 0, n: 1, cohesion: 1, frictionDegrees: 7, janosi: 0.07, elastic: 256, damping: 5 };
const soft = { kPhi: 960, kC: 16, n: 1, cohesion: 33, frictionDegrees: 12, janosi: 0.03, elastic: 4096, damping: 13 };
const hard = { kPhi: 1920, kC: 32, n: 1, cohesion: 70, frictionDegrees: 21, janosi: 0.02, elastic: 8192, damping: 23 };
const soils = [soft, hard];
const indices = [0, 0, 1, 1, 0, 1, 1, 1, 0];
const soilMap = { soils, indices };
const config = { spacing: 0.25, soil: base, bodies: [plate] };
const grid = { columns: 3, rows: 3, origin: [-0.25, -0.25, 0] };
const flat = { ...config, ...grid };
const elevated = { ...grid, origin: [-0.25, -0.25, -0.125] };
const terrainMesh = { vertices: [[-0.5, -0.5, 0], [0.5, -0.5, 0], [0.5, 0.5, 0], [-0.5, 0.5, 0]],
    triangles: [[0, 1, 2], [0, 2, 3]] };
const mesh = { ...terrainMesh, vertices: terrainMesh.vertices.map(([x, y]) => [x, y, -0.25]) };
const material = { cohesion: 15, frictionDegrees: 20, janosi: 0.03, areaRatio: 0.25 };
const dt = 0.01;

function missing() {
    assert.throws(() => world.scmSoil(0, 0), RangeError);
    assert.throws(() => world.setScmSoilMap(soilMap), RangeError);
    assert.throws(() => world.setScmSoilMap(null), RangeError);
}
missing();
world.setScm(flat);
assert.deepEqual(world.scmSoil(1, 2), base);
const plain = world.checkpoint();
// Each palette entry defaults independently of the grid's base soil.
const partial = { kPhi: 4242, elastic: 1 };
const ids = Uint8Array.from(indices);
world.setScmSoilMap({ soils: [{}, partial], indices: ids });
ids.fill(1);
partial.elastic = 2;
assert.deepEqual(world.scmSoil(0, 0), defaults);
assert.deepEqual(world.scmSoil(0, 1), { ...defaults, kPhi: 4242, elastic: 1 });
world.setScmSoilMap(null);
assert.deepEqual(world.checkpoint(), plain);

// One patch spans all nine nodes. Its perimeter is 2 and its area is
// 0.25, giving pressures (kPhi + 4 kC) / 8 for a penetration of 1/8 m.
for (const source of [
    grid,
    { ...elevated, heights: new Float64Array(9).fill(0.125), bodies: [{ body: plate, mesh, material }] },
    { ...elevated, heightMap: { width: 2, height: 2, pixels: [255, 255, 255, 255], min: 0, max: 0.125 } },
    { terrainMesh },
]) {
    world.setScm({ ...config, ...source, soilMap });
    world.step(dt);
    assert.deepEqual(contactCounts(world.scmStats()), { hits: 9, patches: 1, active: 9 });
    let total = 0, tx = 0, ty = 0;
    indices.forEach((id, i) => {
        const x = i % 3, y = Math.floor(i / 3);
        assert.deepEqual(world.scmSoil(x, y), soils[id]);
        const cell = world.scmNode(x, y);
        const pressure = id ? 256 : 128;
        assert.equal(cell.pressure, pressure);
        assert.equal(cell.plasticSinkage, 3 / 32);
        total += pressure / 16;
        tx += (y - 1) * pressure / 64;
        ty -= (x - 1) * pressure / 64;
    });
    assert.deepEqual(world.scmLoad(plate), { force: [0, 0, total], torque: [tx, ty, 0] });
    const replay = await createSystem(module);
    const saved = world.checkpoint();
    replay.restore(saved);
    assert.deepEqual(replay.checkpoint(), saved);
    assert.deepEqual(replay.scmSoil(2, 0), hard);
    assert.deepEqual(replay.scmSoil(0, 0), soft);
    assert.equal(replay.scmNode(2, 0).plasticSinkage, 3 / 32);
    assert.equal(replay.scmNode(2, 0).pressure, 0);
}

const saved = world.checkpoint(), cell = world.scmNode(2, 0), reaction = world.scmLoad(plate);
for (const args of [[-1, 1], [1, 3], [0.5, 0], [2 ** 32, 0], ["0", 0]]) {
    assert.throws(() => world.scmSoil(...args), RangeError);
}
for (const bad of [
    1, [], {}, { soils }, { indices },
    ...[[], [null], [false], [[]], [new Uint8Array(8)], Array(2), Array(2 ** 18 + 1),
        ...[{ kPhi: -1 }, { n: 0 }, { damping: Infinity }, { cohesion: "1" },
            { frictionDegrees: 90 }, { janosi: 0 }].map(unused => [...soils, unused]),
    ].map(soils => ({ soils, indices })),
    ...[[], Array(9), new Uint8Array(8), new Uint16Array(10), new Uint32Array(2 ** 18 + 1), "001101110",
        ...[-1, 2, 0.5, NaN, null, "0", 2 ** 32].map(value => indices.with(4, value)),
    ].map(indices => ({ soils, indices })),
]) {
    assert.throws(() => world.setScmSoilMap(bad), RangeError);
    assert.throws(() => world.setScm({ ...config, terrainMesh, soilMap: bad }), RangeError);
}
assert.throws(() => world.setScmSoilMap(), RangeError);
assert.throws(() => world.setScm({ ...flat, soilMap: null }), RangeError);
assert.deepEqual(world.checkpoint(), saved);

// A live change preserves the last step's readings and the old yield
// pressure. After clearing, the base soil uses max(elastic,kPhi) = 512.
world.setScmSoilMap({ soils: [hard, soft], indices: Uint32Array.from(indices) });
assert.deepEqual(world.scmSoil(2, 0), soft);
assert.deepEqual(world.scmNode(2, 0), cell);
assert.deepEqual(world.scmLoad(plate), reaction);
const replay = await createSystem(module);
replay.restore(world.checkpoint());
for (const sim of [world, replay]) {
    sim.step(dt);
    assert.equal(sim.scmNode(2, 0).pressure, 128);
    assert.equal(sim.scmNode(2, 0).yieldPressure, 256);
    assert.equal(sim.scmNode(0, 0).pressure, 256);
    sim.setScmSoilMap(null);
    assert.deepEqual(sim.scmSoil(2, 0), base);
    assert.equal(sim.scmNode(2, 0).pressure, 128);
    sim.step(dt);
    assert.equal(sim.scmNode(2, 0).pressure, 16);
}
assert.deepEqual(world.checkpoint(), replay.checkpoint());
world.setScm(null);
missing();
