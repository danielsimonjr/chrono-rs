// Original demo shape, renderer-independent world poses and visibility.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("asset-instances.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const model = await createVisualModel(module);
assert.deepEqual(model.snapshot(), { bounds: null, visibleBounds: null, instances: [] });
const orange = { diffuse: [0.9, 0.4, 0.2] };
const material = model.addMaterial(orange);
const positions = new Float64Array([0, 0, 0, 0, 1, 0, 1, 0, 0]);
const indices = new Uint32Array([0, 1, 2]);
const mesh = model.addMesh({ positions, indices }, material);
const geometry = model.mesh(mesh);
assert.deepEqual(geometry.positions, positions);
assert.deepEqual(geometry.indices, indices);
assert.equal(geometry.normals[2], -1);
positions.fill(2);
geometry.positions.fill(3);
assert.equal(model.mesh(mesh).positions[0], 0);
for (const position of [[2, 0, 2], [3, 0, 2], [2, 1, 2]]) model.addInstance(mesh, { position });

const box = b => b ? [...b.min, ...b.max] : Array(6).fill(0);
let parent;
let index = 0;
for (let stage = 0; stage < 5; ++stage) {
    if (stage === 1) {
        parent = { position: [0.25, -0.5, 1], rotation: [0.8, 0.6, 0, 0] };
        const extra = model.addMesh({ positions: [0, 0, 0, 1, 0, 0, 0, 0, 1], indices }, model.addMaterial(orange));
        model.addInstance(extra, { position: [-2, 1, -1], rotation: [0.8, 0, 0.6, 0], wireframe: true });
    }
    if (stage === 2) model.setMaterial(material, { diffuse: [0.125, 0.25, 0.5], opacity: 0.625 });
    if (stage === 3) model.setVisible(mesh, false);
    if (stage === 4) model.setVisible(1, false);
    const { bounds, visibleBounds, instances } = model.snapshot(parent);
    assert.equal(instances.length, stage ? 4 : 3);
    for (const [id, v] of instances.entries()) {
        const actual = [stage, id, v.mesh, v.material, +v.visible, +v.wireframe,
            ...v.diffuse, v.opacity, ...v.position, ...v.rotation, ...box(v.bounds),
            ...box(bounds), Number(visibleBounds !== null), ...box(visibleBounds)];
        const row = rows[index++];
        assert.equal(row.length, actual.length);
        actual.forEach((value, i) => assert.ok(Math.abs(value - row[i]) < 1e-13,
            `stage ${stage}, instance ${id}, column ${i}: ${value} vs ${row[i]}`));
    }
}
assert.equal(index, rows.length);
const before = model.snapshot();
for (const bad of [
    () => model.setMaterial(0, { opacity: 1 + Number.EPSILON }),
    () => model.addMaterial({ diffuse: [0, NaN, 1] }),
    () => model.addMesh({ positions, indices }, 0), // collinear
    () => model.addMesh({ positions: model.mesh(0).positions, indices: [0, 1, 3] }, 0),
    () => model.addInstance(2),
    () => model.addInstance(0, { wireframe: 1 }),
    () => model.setFrame(0, { rotation: [0, 0, 0, 0] }),
    () => model.setVisible(2 ** 32, true),
    () => model.snapshot({ position: [0, Infinity, 0] }),
]) assert.throws(bad, RangeError);
assert.deepEqual(model.snapshot(), before);
model.setVisible(mesh, true);
model.setFrame(1, { position: [-5, 0, 2] });
assert.deepEqual(model.snapshot().visibleBounds, { min: [-5, 0, 2], max: [3, 2, 2] });
assert.deepEqual(model.snapshot().instances[0].position, [2, 0, 2]);
assert.equal((await createVisualModel(module)).snapshot().bounds, null);
