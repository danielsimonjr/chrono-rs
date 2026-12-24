// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const world = await createSystem(module);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-10, x + " != " + y);
const plate = world.addBody({ fixed: true, position: [1, 2.125, 3], box: [0.125, 0.5, 0.125] });
const free = world.addBody({ position: [10, 10, 10] });
const referenceFrame = { position: [1, 2, 3], rotation: [Math.SQRT1_2, -Math.SQRT1_2, 0, 0] };
const soil = { kPhi: 1024, n: 1, elastic: 4096 };
const config = { spacing: 0.25, bodies: [plate], referenceFrame, soil };
const grid = { columns: 3, rows: 3, origin: [-0.25, -0.25, 0] };
const flat = { ...config, ...grid };
const defaults = { erosionAngleDegrees: 40, flowFactor: 1.2, iterations: 3, propagations: 10 };
const bulldozing = { erosionAngleDegrees: 35, flowFactor: 2, iterations: 0, propagations: 0 };
const dt = 1 / 64;

assert.throws(() => world.scmBulldozing(), RangeError);
world.setScm(flat);
const legacy = world.checkpoint();
assert.equal(world.scmBulldozing(), null);
assert.throws(() => world.scmSoilMovement(1, 1), RangeError);
world.setScm({ ...flat, bulldozing: {} });
assert.deepEqual(world.scmBulldozing(), { ...defaults, erosionNodes: 0 });
world.setScm({ ...flat, bulldozing: { flowFactor: 0, iterations: 16, propagations: 2 ** 18 } });
assert.deepEqual(world.scmBulldozing(), { ...defaults, flowFactor: 0, iterations: 16, propagations: 2 ** 18, erosionNodes: 0 });

// The center of the plate sinks 1/8 m in local Z (+Y in world coordinates).
// Elastic compression is 128 / 4096 m. With no smoothing the displaced soil
// raises just the four axial neighbors, by (1/8 - 1/32) * 2 / 4 each.
const rise = 3 / 64;
const terrainMesh = { vertices: [[-0.5, -0.5, 0], [0.5, -0.5, 0], [0.5, 0.5, 0], [-0.5, 0.5, 0]],
    triangles: [[0, 1, 2], [0, 2, 3]] };
const soilMap = { soils: [{}, soil], indices: [0, 0, 0, 0, 1, 0, 0, 0, 0] };
const heightMap = { width: 2, height: 2, pixels: [0, 0, 0, 0], min: 0, max: 0 };
for (const elevation of [
    grid, { terrainMesh }, { ...grid, heightMap },
    { ...grid, origin: [-0.25, -0.25, 2], heights: new Float64Array(9).fill(-2) },
]) {
    world.setScm({ ...config, ...elevation, soil: {}, soilMap, bulldozing });
    assert.deepEqual(world.scmSoilMovement(0, 1), { referenceLevel: 0, remainder: 0 });
    world.step(dt);
    assert.deepEqual(world.scmBulldozing(), { ...bulldozing, erosionNodes: 4 });
    near(world.scmNode(1, 1).pressure, 128);
    near(world.scmNode(1, 1).plasticFlow * dt, 3 / 32);
    near(world.scmLoad(plate).force[1], 8);
    for (let y = 0; y < 3; ++y) for (let x = 0; x < 3; ++x) {
        const distance = Math.abs(x - 1) + Math.abs(y - 1);
        const surface = world.scmSurface(x, y);
        const movement = world.scmSoilMovement(x, y);
        near(surface.initialLevel, 0);
        near(surface.level, distance === 0 ? -0.125 : distance === 1 ? rise : 0);
        near(movement.referenceLevel, distance === 1 ? rise : 0);
        near(movement.remainder, 0);
    }
    near(world.scmWorldSurface(1, 0).position[1], 2 + rise);
}

const saved = world.checkpoint();
const movement = world.scmSoilMovement(0, 1);
for (const args of [[-1, 0], [0, 3], [1, 0.5], ["0", 0], [2 ** 32, 0]]) {
    assert.throws(() => world.scmSoilMovement(...args), RangeError);
}
for (const bad of [
    null, true, false, [], new Uint8Array(4), { erosionAngle: 20 },
    ...[-1, 90, NaN, "40"].map(erosionAngleDegrees => ({ erosionAngleDegrees })),
    ...[-0.01, Infinity, null].map(flowFactor => ({ flowFactor })),
    ...[-1, 0.5, 17, "2"].map(iterations => ({ iterations })),
    ...[-1, 1.5, 2 ** 18 + 1, false].map(propagations => ({ propagations })),
]) assert.throws(() => world.setScm({ ...flat, bulldozing: bad }), RangeError);
assert.deepEqual(world.checkpoint(), saved);
assert.deepEqual(world.scmSoilMovement(0, 1), movement);

// The erosion count is a step diagnostic. The raised levels and remainders
// are persistent, and a second step without additional sinkage adds no soil.
const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.checkpoint(), saved);
assert.deepEqual(replay.scmBulldozing(), { ...bulldozing, erosionNodes: 0 });
assert.deepEqual(replay.scmSoilMovement(0, 1), movement);
for (const s of [world, replay]) s.step(dt);
assert.deepEqual(world.checkpoint(), replay.checkpoint());
near(world.scmSoilMovement(0, 1).referenceLevel, rise);

// At a grid corner only two neighbors can receive the displaced soil.
// A failed rigid-body update must also discard this first trial mound.
world.setScm({ ...flat, origin: [0, 0, 0], bulldozing });
world.applyForce(free, [0, 0, Number.MAX_VALUE]);
const pending = world.checkpoint();
assert.throws(() => world.step(2), RangeError);
assert.deepEqual(world.checkpoint(), pending);
assert.equal(world.scmBulldozing().erosionNodes, 0);
near(world.scmSoilMovement(1, 0).referenceLevel, 0);
world.clearLoads(free);
world.step(dt);
near(world.scmSoilMovement(1, 0).referenceLevel, 2 * rise);
near(world.scmSoilMovement(0, 1).referenceLevel, 2 * rise);

// Heights are always a separate tail, even if they begin with the marker.
world.setScm({ ...grid, spacing: 0.25, bodies: [plate], heights: Array(9).fill(-2) });
assert.equal(world.scmBulldozing(), null);
assert.equal(world.scmSurface(0, 0).level, -2);
world.restore(legacy);
assert.deepEqual(world.checkpoint(), legacy);
assert.equal(world.scmBulldozing(), null);
world.setScm(null);
assert.throws(() => world.scmBulldozing(), RangeError);
// Direct ABI callers cannot bypass integer checks or write optional blocks
// in reverse order. Failed records leave the last accepted settings intact.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.ok(wasm.reset(0, 0, 0));
assert.equal(wasm.add_body(1, 0, 0, 0, true, 1), 0);
function setRaw(tail) {
    const data = [0, 0, 0, 1, 1024, 0, 1, 0, 20, 0.01, 4096, 0, 0, 0, 0, 0, 0, ...tail];
    const offset = wasm.mesh_values(data.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
    return wasm.scm_set(1, 1, 1);
}
const raw = [-2, 0, 1, 2, 3];
assert.ok(setRaw(raw));
for (const bad of [raw.slice(0, -1), [...raw, ...raw], [...raw, -1, 0, 0, 0, 1, 0, 0, 0],
    [-2, 90, 1, 0, 0], [-2, 40, -1, 0, 0], [-2, 40, 1, 1.5, 0], [-2, 40, 1, 0, -1]]) {
    assert.equal(setRaw(bad), 0);
    assert.equal(wasm.scm_bulldozing(), 5);
    const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 5);
    assert.deepEqual(Array.from(values), [0, 1, 2, 3, 0]);
}
console.log("SCM bulldozing passed.");
