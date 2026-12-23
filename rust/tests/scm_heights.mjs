// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
// The ray-cast and recorded-node counters are checked by terrain_scm.mjs.
const contactCounts = ({ hits, patches, active }) => ({ hits, patches, active });

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-10, x + " != " + y);
const unit = (x, y) => [x, y, 1].map(v => v / Math.hypot(x, y, 1));
function near3(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((value, i) => near(actual[i], value));
}

const world = await createSystem(module);
const plate = world.addBody({ fixed: true, position: [2.5, -0.5, 13 / 16], box: [0.2, 0.2, 0.25] });
const config = { columns: 3, rows: 3, spacing: 0.5, origin: [2, -1, 0.75],
    soil: { kPhi: 1000, n: 1, elastic: 10000 }, bodies: [plate] };
const heights = [-3, -1, 1, -2, 0, 2, -1, 1, 3].map(n => n / 16);
const pixels = [64, 192, 0, 128];
const heightMap = { width: 2, height: 2, pixels, min: -3 / 16, max: -3 / 16 + 255 / 512 };
const missing = () => {
    assert.throws(() => world.scmSurface(0, 0), RangeError);
    assert.throws(() => world.scmSample(2, -1), RangeError);
};
missing();

// Bilinear interpolation of a top-left-first image generates the same
// incline as a bottom-left-first array of offsets. All queries use world Z.
const normal = unit(-0.25, -0.125);
for (const elevation of [
    { heights }, { heights: new Float32Array(heights) }, { heightMap },
    { heightMap: { ...heightMap, pixels: new Uint8Array(pixels) } },
    { heightMap: { ...heightMap, pixels: new Uint8ClampedArray(pixels) } },
]) {
    world.setScm({ ...config, ...elevation });
    for (let row = 0; row < 3; row++) for (let column = 0; column < 3; column++) {
        const surface = world.scmSurface(column, row);
        assert.equal(surface.column, column);
        assert.equal(surface.row, row);
        near(surface.initialLevel, 0.75 + heights[3 * row + column]);
        assert.equal(surface.initialLevel, surface.level);
        assert.equal(surface.level, world.scmNode(column, row).level);
        assert.deepEqual(surface.initialNormal, surface.normal);
        assert.deepEqual(world.scmSample(2 + 0.5 * column, -1 + 0.5 * row), surface);
    }
    near3(world.scmSurface(1, 1).normal, normal);
    near3(world.scmSurface(0, 0).normal, unit(-0.125, -0.0625));
    assert.deepEqual(world.scmSample(2.25, -0.75), world.scmSurface(1, 1));
    assert.deepEqual(world.scmSample(2.24, -0.76), world.scmSurface(0, 0));
}

// The plate penetrates one node by 1/16 m vertically. SCM projects
// sinkage onto the original normal and applies force at the old surface.
const dt = 0.01;
world.step(dt);
assert.deepEqual(contactCounts(world.scmStats()), { hits: 1, patches: 1, active: 1 });
const cell = world.scmNode(1, 1);
assert.equal(cell.body, plate);
near(cell.level, 11 / 16);
const pressure = 1000 * normal[2] / 16;
near(cell.pressure, pressure);
near(cell.plasticSinkage, 0.9 * normal[2] / 16);
const load = world.scmLoad(plate);
const force = normal.map(v => 0.25 * pressure * v);
near3(load.force, force);
near3(load.torque, [force[1] / 16, -force[0] / 16, 0]);
const center = world.scmSurface(1, 1), west = world.scmSurface(0, 1);
near(center.initialLevel, 0.75);
assert.equal(center.level, cell.level);
near3(west.initialNormal, unit(-0.125, -0.125));
near3(west.normal, unit(-0.0625, -0.125));
assert.deepEqual(world.scmSample(2.2, -0.5), west);

// Bad queries and malformed replacements preserve the live terrain,
// including diagnostics that are intentionally absent from checkpoints.
const saved = world.checkpoint();
for (const args of [[-1, 0], [0, 3], [1.5, 0], [2 ** 32, 1], [0, NaN]]) {
    assert.throws(() => world.scmSurface(...args), RangeError);
}
for (const args of [[1.99, -1], [3.01, 0], [2, -1.01], [2, 0.01], [NaN, 0], [2, Infinity], ["2", 0]]) {
    assert.throws(() => world.scmSample(...args), RangeError);
}
for (const bad of [
    { heights, heightMap }, { heightMap: null }, { rows: 1, heightMap }, { columns: 1, heightMap },
    { heights, bodies: [plate, plate] }, { heightMap, soil: { janosi: 0 } },
    { heights: Array(9).fill(Number.MAX_VALUE), origin: [0, 0, Number.MAX_VALUE] },
    ...[null, "012345678", [], new Float64Array(8), Array(9), [...heights, 1],
        heights.with(0, "0"), heights.with(8, Infinity), heights.with(4, NaN)].map(heights => ({ heights })),
    ...[{ width: 1 }, { height: 1 }, { height: 2.5 }, { width: 2 ** 32 + 2 },
        { min: NaN }, { min: undefined }, { max: -1 }, { max: Infinity },
        ...[null, [0, 1, 2], Array(4), new Float32Array(4), new Int8Array(4),
            ...[-1, 256, 2.5, "1", null, NaN].map(v => pixels.with(0, v))].map(pixels => ({ pixels })),
    ].map(fields => ({ heightMap: { ...heightMap, ...fields } })),
]) assert.throws(() => world.setScm({ ...config, ...bad }), RangeError);
assert.deepEqual(world.checkpoint(), saved);
assert.deepEqual(world.scmNode(1, 1), cell);
assert.deepEqual(world.scmLoad(plate), load);

const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.checkpoint(), saved);
assert.deepEqual(replay.scmSample(2.5, -0.5), center);
assert.deepEqual(replay.scmSurface(0, 1), west);
assert.equal(replay.scmNode(1, 1).body, null);
for (const sim of [world, replay]) sim.step(dt);
assert.deepEqual(replay.scmLoad(plate), world.scmLoad(plate));
assert.deepEqual(replay.checkpoint(), world.checkpoint());

// Variable-length mesh and material data precede the height offsets.
// At a deformed edge a missing neighbor uses the initial edge height.
const mesh = { vertices: [[-0.1, -0.1, -0.125], [0.1, -0.1, -0.125], [0, 0.1, -0.125]],
    triangles: [[0, 1, 2]] };
const material = { cohesion: 10, frictionDegrees: 22, janosi: 0.02, areaRatio: 0.25 };
world.setScm({ ...config, origin: [2.5, -1, 0.875], heights, bodies: [{ body: plate, mesh, material }] });
world.step(dt);
near(world.scmSurface(0, 1).level, 11 / 16);
near3(world.scmSurface(0, 1).normal, unit(-0.125, -0.125));
near3(world.scmSurface(1, 1).normal, unit(-0.3125, -0.125));
world.setScm({ ...config, heightMap: { ...heightMap, min: 0.25, max: 0.25 } });
near(world.scmSurface(1, 1).level, 1);
world.setScm({ ...config, columns: 1, rows: 1, heights: [0.25] });
near(world.scmSample(2, -1).initialLevel, 1);
world.setScm(config);
world.step(dt);
near3(world.scmSurface(0, 1).normal, [0, 0, 1]);
world.setScm(null);
missing();
