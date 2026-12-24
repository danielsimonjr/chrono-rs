// CPU stages of demo_VSG_wave.cpp. No rendering context required.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const model = await createVisualModel(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vsg-wave.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));

const n = 51, length = 10, dx = length / (n - 1), tau = 2 * Math.PI;
const positions = [], indices = [];
for (let j = 0; j < n; ++j) {
    const y = j * dx - length / 2;
    for (let i = 0; i < n; ++i) {
        const x = i * dx - length / 2;
        positions.push(x, y, Math.sin(tau * x / length) * Math.sin(tau * y / length));
        if (i + 1 < n && j + 1 < n) {
            const v = j * n + i;
            indices.push(v, v + 1, v + n + 1, v, v + n + 1, v + n);
        }
    }
}
const mat = model.addMaterial({ opacity: 0.75 });
const mesh = model.addMesh({ positions, indices, colors: new Float32Array(positions.length).fill(1) }, mat);
model.addInstance(mesh);
model.addInstance(mesh, { position: [0, 0, 3], wireframe: true });
const initial = model.meshBuffers(mesh);
const bounds = model.snapshot();
let row = 0;
for (const [stage, time] of [-1, 0, 1.25, 2.5, 5, 7.5, 10.25, -1].entries()) {
    if (stage === 7) model.resetMesh(mesh);
    else if (stage) model.modulateHeights(mesh, Math.sin(tau * (time / 10)));
    const current = model.meshBuffers(mesh);
    const indexed = model.mesh(mesh);
    assert.equal(current.positions.length, 3 * 15000);
    assert.equal(current.normals.length, 3 * 15000);
    assert.equal(current.colors.length, 4 * 15000);
    assert.deepEqual(indexed.indices, Uint32Array.from(indices));
    if (stage === 2) {
        model.setVisible(mesh, false);
        assert.equal(model.snapshot().visibleBounds, null);
    }
    if (stage === 3) {
        assert.equal(model.snapshot().visibleBounds, null);
        model.setVisible(mesh, true);
    }
    if (stage === 1) {
        const { instances } = model.snapshot();
        assert.ok(instances[0].bounds.max[2] === 0);
        assert.equal(instances[1].bounds.min[2], 3);
    }
    const sums = [0, 0, 0, 0];
    for (let i = 0; i < indices.length; ++i) {
        const z = current.positions[3 * i + 2];
        assert.equal(z, Math.fround(indexed.positions[3 * indices[i] + 2]));
        sums[0] += z;
        for (let k = 0; k < 3; ++k) {
            const c = current.colors[4 * i + k];
            assert.equal(c, indexed.colors[3 * indices[i] + k]);
            sums[1 + k] += c;
        }
        assert.equal(current.colors[4 * i + 3], 1);
    }
    for (let i = 0; i < 14; ++i) {
        const expected = rows[row++];
        const k = expected[2];
        assert.deepEqual(expected.slice(0, 4), [stage, time, k, indices[k]]);
        const values = [...current.positions.subarray(3 * k, 3 * k + 3),
            ...current.normals.subarray(3 * k, 3 * k + 3),
            ...current.colors.subarray(4 * k, 4 * k + 4), ...sums];
        assert.equal(expected.length, 4 + values.length);
        values.forEach((value, j) => assert.ok(Math.abs(value - expected[4 + j]) < (j < 10 ? 1e-7 : 1e-6),
            `stage ${stage} corner ${k} field ${j}: ${value} vs ${expected[4 + j]}`));
    }
}
assert.equal(row, rows.length);
assert.deepEqual(model.meshBuffers(mesh), initial);
assert.deepEqual(model.snapshot(), bounds);

const triangle = model.addMesh({ positions: [0,0,0, 1,0,0, 0,0,1], indices: [0,1,2] }, mat);
const original = model.meshBuffers(triangle);
assert.equal(original.colors[3], 0.75);
model.updateMesh(triangle, { heights: [0, 0, -2], colors: new Float32Array(9) });
const edited = model.meshBuffers(triangle);
assert.equal(edited.normals[1], 1);
assert.deepEqual([...edited.colors.subarray(0, 4)], [0, 0, 0, 1]);
for (const options of [{}, { heights: [0, 0, 0], colors: [] }, { heights: [1] },
    { heights: [0, 0, NaN] }, { heights: [0, 0, 1e60] }, { colors: [0, 0, 0] }, { colors: Array(9).fill(1.1) }]) {
    assert.throws(() => model.updateMesh(triangle, options), RangeError);
}
assert.throws(() => model.modulateHeights(triangle, 1, { range: [1, 1] }), RangeError);
assert.deepEqual(model.meshBuffers(triangle), edited);
model.updateMesh(triangle, { colors: [] });
assert.equal(model.meshBuffers(triangle).colors[3], 0.75);
model.resetMesh(triangle);
assert.deepEqual(model.meshBuffers(triangle), original);

// The reference renderer sends the complete grid through vsg::VertexIndexDraw.
const preview = await createVisualModel(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const surface = preview.addMesh({positions, indices,
    colors: new Float32Array(positions.length).fill(1)}, preview.addMaterial());
preview.addInstance(surface);
preview.bindVsg([{dynamic:true}]);
const images = (await readFile(new URL("vsg-wave-pixels.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(images.length,8);
for (const [time,visible,...pixels] of images) {
    assert.equal(visible,1);
    if (time < 0) preview.resetMesh(surface);
    else preview.modulateHeights(surface,Math.sin(tau * (time / 10)));
    preview.updateVsg();
    const image = preview.renderVsg(32,16,5);
    assert.equal(image.length,pixels.length*4);
    for (let i = 0; i < image.length; ++i) {
        const expected = (pixels[i>>2] >>> (8*(i%4))) & 255;
        assert.ok(Math.abs(image[i]-expected) <= (i%4 === 3 ? 0 : 1), [time,i,image[i],expected]);
    }
}
