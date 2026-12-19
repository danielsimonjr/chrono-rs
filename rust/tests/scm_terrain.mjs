// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, parseObj } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-10, a + " != " + b);
const world = await createSystem(module);
const plate = world.addBody({ fixed: true, position: [2, -1, 5 + 1 / 16], box: [0.2, 0.2, 0.25] });
const config = { spacing: 1, bodies: [plate], soil: { kPhi: 1000, elastic: 10000, n: 1 } };
assert.throws(() => world.scmGrid(), RangeError);

// Explicit grids report their requested origin and dimensions in all modes.
const grid = { origin: [-1, 2, 3], columns: 2, rows: 2, spacing: 0.25 };
for (const source of [{}, { heights: [1, 2, 3, 4] },
    { heightMap: { width: 2, height: 2, min: 0, max: 1, pixels: [0, 1, 2, 3] } }]) {
    world.setScm({ ...config, ...grid, ...source });
    assert.deepEqual(world.scmGrid(), grid);
}

// Chrono's irregular OBJ uses v// references. At the center, face 69
// (vertices 50, 3, 100) interpolates to 0.36186303835 above minZ.
const fixture = new URL("../../data/vehicle/terrain/meshes/test_terrain_irregular.obj", import.meta.url);
const irregular = await parseObj(module, await readFile(fixture, "utf8"));
assert.equal(irregular.positions.length, 300);
assert.equal(irregular.indices.length, 561);
world.setScm({ ...config, spacing: 0.1, terrainMesh: irregular });
assert.equal(world.scmGrid().columns, 19);
assert.equal(world.scmGrid().rows, 57);
near(world.scmGrid().spacing, 1.783001 / 18);
near(world.scmSample(0, 0).level, 0.007744 + 0.3618630383515623);

// Two coincident XY projections cover the bottom-left half of the grid.
// The final face wins even if it is lower. Gaps use minZ + baseHeight.
const overlap = [1, 3].flatMap(z => [[0, 0, z], [4, 0, z], [0, 4, z]]);
const faces = [[0, 1, 2], [5, 4, 3]];
world.setScm({ ...config, terrainMesh: { vertices: overlap, triangles: faces } });
assert.deepEqual(world.scmGrid(), { origin: [-1, -1, 0], columns: 3, rows: 3, spacing: 1 });
near(world.scmSurface(1, 1).level, 4);
near(world.scmSurface(2, 2).level, -999);
world.setScm({ ...config, terrainMesh: { vertices: overlap, triangles: [...faces].reverse(),
    center: [0, 0, 0.5], baseHeight: -4 } });
near(world.scmSurface(1, 1).level, 2.5);
near(world.scmSurface(2, 2).level, -2.5);

// A 5 × 4 patch loses a requested interval at each edge. The remaining
// width spans four intervals, so both axes use 0.75 m square cells.
const vertices = [[10, -12, 2], [15, -12, 3.25], [15, -8, 3.75], [10, -8, 2.5]];
const triangles = [[0, 1, 2], [2, 3, 0]];
const center = [2, -1, 0.125];
const terrainMesh = { positions: vertices.flat(), indices: triangles.flat(), center };
const expected = { origin: [0.5, -1.75, 0.125], columns: 5, rows: 3, spacing: 0.75 };
const typed = { ...terrainMesh, positions: Float32Array.from(terrainMesh.positions),
    indices: Uint16Array.from(terrainMesh.indices) };
for (const source of [terrainMesh, { center, vertices, triangles }, typed]) {
    world.setScm({ ...config, terrainMesh: source });
    assert.deepEqual(world.scmGrid(), expected);
    for (let x = 0; x < 5; x++) for (let y = 0; y < 3; y++) {
        // 5 m = center.z + minZ + mesh elevation at the XY midpoint.
        near(world.scmSurface(x, y).level, 5 + 0.75 * ((x - 2) / 4 + (y - 1) / 8));
    }
}
typed.positions.fill(0);
typed.indices.fill(0);
world.step(0.01);
const cell = world.scmNode(2, 1), load = world.scmLoad(plate);
assert.equal(cell.body, plate);
near(cell.level, 5 - 1 / 16);
const nz = 1 / Math.hypot(0.25, 0.125, 1);
near(cell.pressure, 1000 * nz / 16);
near(load.force[2], cell.pressure * nz * 0.75 ** 2);
near(load.force[0], -load.force[2] / 4);
near(load.force[1], -load.force[2] / 8);

// Invalid replacements leave the projected levels, history and loads intact.
const saved = world.checkpoint();
const reject = fields => assert.throws(() => world.setScm({ ...config, terrainMesh, ...fields }), RangeError);
for (const bad of [
    { origin: [0, 0, 0] }, { columns: 5 }, { rows: 3 }, { heights: [] }, { heightMap: {} },
    { spacing: 0 }, { spacing: 2 }, { spacing: 0.001 }, { terrainMesh: null }, { terrainMesh: {} },
    { bodies: [{ body: plate, mesh: { vertices, triangles: [[0, 1, 1]] } }] },
]) reject(bad);
for (const bad of [
    { baseHeight: NaN }, { baseHeight: null }, { center: null }, { center: [1, 2] }, { center: [0, 0, Infinity] },
    { vertices }, { triangles }, { positions: undefined }, { indices: undefined },
    { positions: vertices }, { positions: [10, NaN, ...terrainMesh.positions.slice(2)] },
    { positions: new Float32Array(3 * (2 ** 18 + 1)) }, { indices: new Uint32Array(3 * (2 ** 18 + 1)) },
    ...[[], [0, 1], [0, 1, 1], [0, 1, 4], [0, 1.5, 2], [0, -1, 2], [0, "1", 2],
        [0, 1, 2 ** 32 + 2]].map(indices => ({ indices })),
]) reject({ terrainMesh: { ...terrainMesh, ...bad } });
for (const bad of [{ vertices: [[0, 0], ...vertices.slice(1)] }, { triangles: [[0, 1, 4]] },
    { triangles: [[0, 1]] }, { triangles: [] }]) {
    reject({ terrainMesh: { vertices, triangles, ...bad } });
}
assert.deepEqual(world.scmGrid(), expected);
assert.deepEqual(world.scmNode(2, 1), cell);
assert.deepEqual(world.scmLoad(plate), load);
assert.deepEqual(world.checkpoint(), saved);

const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.scmGrid(), expected);
assert.deepEqual(replay.scmSample(2, -1), world.scmSample(2, -1));
for (const sim of [world, replay]) sim.step(0.01);
assert.deepEqual(replay.scmLoad(plate), world.scmLoad(plate));
assert.deepEqual(replay.checkpoint(), world.checkpoint());
world.setScm(null);
assert.throws(() => world.scmGrid(), RangeError);
