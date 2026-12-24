// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
// The ray-cast and recorded-node counters are checked by terrain_scm.mjs.
const contactCounts = ({ hits, patches, active }) => ({ hits, patches, active });

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-10, x + " != " + y);
function near3(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((x, i) => near(actual[i], x));
}

const world = await createSystem(module);
const plate = world.addBody({ fixed: true, position: [3 + 1 / 16, 4.125, 5], box: [0.2, 0.5, 0.2] });
const grid = { columns: 3, rows: 3, origin: [-0.25, -0.25, 0] };
const base = { bodies: [plate], spacing: 0.25 };
const config = { ...base, ...grid };
const identity = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const yUp = { position: [3, 4, 5], rotation: [Math.SQRT1_2, -Math.SQRT1_2, 0, 0] };
function missing() {
    assert.throws(() => world.scmReferenceFrame(), RangeError);
    assert.throws(() => world.scmWorldSurface(0, 0), RangeError);
}
missing();
world.setScm(config);
const legacy = world.checkpoint();
assert.deepEqual(world.scmReferenceFrame(), identity);
world.setScm({ ...config, referenceFrame: {} });
assert.deepEqual(world.checkpoint(), legacy);
for (const key of ["position", "rotation"]) {
    world.setScm({ ...config, referenceFrame: { [key]: Float64Array.from(yUp[key]) } });
    assert.deepEqual(world.scmReferenceFrame(), { ...identity, [key]: yUp[key] });
}

// The local Z ray becomes world +Y. The plate penetrates just the center
// node by 1/8 m. 128 Pa on a 1/16 m² cell gives 8 N, offset by -1/16 m.
const soilMap = { soils: [{ kPhi: 1024, n: 1, elastic: 4096 }], indices: new Uint8Array(9) };
const terrainMesh = { vertices: [[-0.5, -0.5, 0], [0.5, -0.5, 0], [0.5, 0.5, 0], [-0.5, 0.5, 0]],
    triangles: [[0, 1, 2], [0, 2, 3]] };
const heightMap = { width: 2, height: 2, pixels: [0, 0, 0, 0], min: 0, max: 0 };
const mesh = { vertices: [[-0.16, -0.25, -0.125], [0.16, -0.25, -0.125], [0, -0.25, 0.125]],
    triangles: [[0, 1, 2]] };
const material = { cohesion: 12, frictionDegrees: 15, janosi: 0.02, areaRatio: 0.5 };
const dt = 0.01;
for (const source of [
    grid, { ...grid, heightMap }, { terrainMesh },
    // A -1 height is data, even when it immediately follows a variable-size collider.
    { ...grid, origin: [-0.25, -0.25, 1], heights: Array(9).fill(-1), bodies: [{ body: plate, mesh, material }] },
]) {
    world.setScm({ ...base, ...source, soilMap, referenceFrame: yUp });
    assert.deepEqual(world.scmReferenceFrame(), yUp);
    assert.deepEqual(world.scmGrid().origin, source.origin ?? grid.origin);
    near3(world.scmWorldSurface(2, 2).position, [3.25, 4, 4.75]);
    world.step(dt);
    assert.deepEqual(contactCounts(world.scmStats()), { hits: 1, patches: 1, active: 1 });
    const local = world.scmSurface(1, 1);
    assert.deepEqual(world.scmSample(0, 0), local);
    near(local.level, -0.125);
    near3(local.normal, [0, 0, 1]);
    const center = world.scmWorldSurface(1, 1);
    near3(center.initialPosition, [3, 4, 5]);
    near3(center.position, [3, 3.875, 5]);
    near3(center.normal, [0, 1, 0]);
    near3(center.initialNormal, [0, 1, 0]);
    near3(world.scmLoad(plate).force, [0, 8, 0]);
    near3(world.scmLoad(plate).torque, [0, 0, -0.5]);
}
const west = world.scmWorldSurface(0, 1);
near3(west.initialNormal, [0, 1, 0]);
near3(west.normal, [1, 4, 0].map(v => v / Math.sqrt(17)));

const saved = world.checkpoint(), load = world.scmLoad(plate);
for (const args of [[-1, 1], [3, 0], [0, 1.5], [2 ** 32, 0], [0, NaN]]) {
    assert.throws(() => world.scmWorldSurface(...args), RangeError);
}
for (const referenceFrame of [
    null, 42, "frame", [], new Date(0), new Float64Array(7), { orientation: identity.rotation },
    ...[null, [0, 0], [0, NaN, 1], [0, "1", 0]].map(position => ({ position })),
    ...[null, [1, 0, 0], [0, 0, 0, 0], [1, 0, 0, Infinity], [1.0001, 0, 0, 0],
        ["1", 0, 0, 0]].map(rotation => ({ rotation })),
]) {
    assert.throws(() => world.setScm({ ...config, referenceFrame }), RangeError);
}
assert.throws(() => world.setScm({ ...config, referenceFrame: yUp, soilMap: { soils: [{}], indices: [0] } }), RangeError);
assert.deepEqual(world.checkpoint(), saved);
assert.deepEqual(world.scmWorldSurface(0, 1), west);
assert.deepEqual(world.scmLoad(plate), load);
const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.scmReferenceFrame(), yUp);
assert.deepEqual(replay.scmWorldSurface(0, 1), west);
for (const system of [world, replay]) system.step(dt);
assert.deepEqual(replay.checkpoint(), world.checkpoint());
assert.deepEqual(replay.scmLoad(plate), world.scmLoad(plate));

// Independent rotation matrix for the unit quaternion (1, 2, 3, 4)/sqrt(30).
const frame = { position: [-3, 7, 4], rotation: [1, 2, 3, 4].map(v => v / Math.sqrt(30)) };
const rotate = ([x, y, z]) => [(-20 * x + 4 * y + 22 * z) / 30, (20 * x - 10 * y + 20 * z) / 30, (10 * x + 28 * y + 4 * z) / 30];
world.setScm({ ...config, referenceFrame: frame, heights: [-1, 0, 1, -1, 0, 1, -1, 0, 1] });
assert.deepEqual(world.scmReferenceFrame(), frame);
near3(world.scmWorldSurface(2, 1).position, rotate([0.25, 0, 1]).map((v, i) => v + frame.position[i]));
near3(world.scmWorldSurface(1, 1).normal, rotate([-4, 0, 1].map(v => v / Math.sqrt(17))));
world.setScm({ ...config, heights: Array(9).fill(-1) });
assert.deepEqual(world.scmReferenceFrame(), identity);
near3(world.scmWorldSurface(1, 1).position, [0, 0, -1]);
world.setScm(null);
missing();
// Check the wire format independently of the JS frame validator. Broken
// records must not replace the previous frame or get normalized on input.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.ok(wasm.reset(0, 0, 0));
assert.equal(wasm.add_body(1, 0, 0, 0, true, 1), 0);
function setRaw(tail) {
    const values = [0, 0, 0, 1, 1024, 0, 1, 0, 20, 0.01, 4096, 0, 0, 0, 0, 0, 0, ...tail];
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
    return wasm.scm_set(1, 1, 1);
}
const raw = [-1, ...frame.position, ...frame.rotation];
assert.ok(setRaw(raw));
for (const invalid of [raw.slice(0, -1), [...raw, ...raw], [-1, 1, 2, 3, 2, 0, 0, 0]]) {
    assert.equal(setRaw(invalid), 0);
    assert.equal(wasm.scm_reference_frame(), 7);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 7)), raw.slice(1));
}
console.log("SCM terrain reference frames passed.");
