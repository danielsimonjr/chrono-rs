// ChLoadBodyMesh, replayed from the CSV of body_mesh_load.rs. Tolerance: 1e-13 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("body-mesh-load.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
let worst = 0;
const vertices = [];
for (let i = 0; i < 8; ++i) vertices.push(...[1, 2, 4].map(bit => (i & bit ? .25 : -.25)));
const triangles = [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3];

async function setup() {
    const world = await createSystem(module, [0, -10, 0]);
    world.setNsc();
    world.addBody({ mass: 3, position: [.1, .2, -.3], inertia: [.5, .7, .9] });
    const n = Math.hypot(1, 2, 3), s = Math.sin(.2) / n;
    world.setOrientation(0, [Math.cos(.2), s, 2 * s, 3 * s]);
    world.setVelocity(0, [.3, -.2, .1]);
    world.setAngularVelocity(0, [.5, -.25, .75]);
    return { world, mesh: world.addBodyMesh(0, vertices, triangles) };
}

const indices = step => step <= 6 ? [0, 3, 5] : step <= 12 ? [1, 2] : step <= 15 ? [] : [7, 4, 6];
const { world, mesh } = await setup();
assert.deepEqual(world.bodyMeshTriangles(mesh), triangles);
const rest = world.bodyMeshState(mesh).positions;
assert.equal(rows.length, 24);
rows.forEach((row, n) => {
    const step = n + 1, which = indices(step);
    const { positions, velocities } = world.bodyMeshState(mesh);
    const forces = which.flatMap(i => [0, 1, 2].map(k =>
        -40 * (positions[3 * i + k] - rest[3 * i + k]) - 2 * velocities[3 * i + k] + (k === 2 ? 1.5 : 0)));
    world.setBodyMeshForces(mesh, forces, which);
    if (step === 3 || step === 17) world.restore(world.checkpoint());
    world.step(dt);
    const after = world.bodyMeshState(mesh);
    const { position, velocity, angularVelocity } = world.state(0);
    const values = [step, step * dt, which.length, ...position, ...velocity, ...angularVelocity,
        ...after.positions.slice(0, 3), ...after.positions.slice(18, 21), ...after.velocities.slice(21, 24)];
    assert.equal(values.length, row.length);
    values.forEach((value, i) => (worst = Math.max(worst, Math.abs(value - row[i])), assert.ok(Math.abs(value - row[i]) <= 1e-13,
        `step=${step} field=${i}: ${value} vs ${row[i]}`)));
});

{
    const { world: w, mesh: id } = await setup();
    w.setBodyMeshForces(id, [1, 0, 0, 0, 1, 0], [0, 1]);
    const saved = w.checkpoint();
    assert.throws(() => w.setBodyMeshForces(id, [1, 0, 0], [0, 1]), RangeError);
    assert.throws(() => w.setBodyMeshForces(id, [1, 0, 0], [8]), RangeError);
    assert.throws(() => w.setBodyMeshForces(id, [NaN, 0, 0], [0]), RangeError);
    assert.throws(() => w.setBodyMeshForces(id + 1, [], []), RangeError);
    assert.throws(() => w.addBodyMesh(3, [0, 0, 0], []), RangeError);
    assert.throws(() => w.addBodyMesh(0, [0, 0, 0], [0, 0, 1]), RangeError);
    assert.throws(() => w.bodyMeshState(id + 1), RangeError);
    assert.deepEqual(w.checkpoint(), saved);
    w.setBodyMeshForces(id, [], []);
    w.step(dt);
}

// The mesh reader takes the vertex and triangle counts from the shared buffer. In 32 bits
// 2 + 3 * 1 + 3 * 4294967295 is 2, the length of that buffer.
{
    const { exports: raw } = await WebAssembly.instantiate(module);
    assert.equal(raw.implicit_save_internal_state(1, 0xffffffff), 2);
    assert.equal(raw.body_mesh_add(0), -1);
}

if (process.env.REPORT_ERRORS) console.log("body_mesh_load wasm worst error", worst);
