// Shared textured mesh instances under three moving ChBody frames.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("asset-tree.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const m = await createVisualModel(module);
const material = m.addMaterial({ diffuse: [0.9, 0.4, 0.2] });
const id = m.addMesh({ positions: [0,0,0, 1,0,0, 0,1,0, 0,0,1], indices: [0,1,2, 0,2,3] }, material);
const attrs = {
    uv: [0,0, 1,0, 0,1, 0.25,0.5, 1,1], uvIndices: [0,1,2, 3,2,4],
    normals: [0,0,1, 1,0,0], normalIndices: [0,0,0, 1,1,1],
};
m.setChannels(id, attrs);
for (let i = 0; i < 3; i++) {
    const node = m.addNode({ parent: i ? i - 1 : null });
    assert.equal(node, i);
    assert.equal(m.addInstance(id, { node, position: [0, +(i === 2), 0] }), i);
}
const rotation = (axis, t) => {
    const q = [Math.cos(t/2), 0, 0, 0];
    q[axis+1] = Math.sin(t/2);
    return q;
};
let cursor = 0;
for (let stage = 0; stage < 5; stage++) {
    const t = stage * 0.375;
    const root = { position: [0.25+t, -0.5, 1], rotation: rotation(2, t/2) };
    m.setNodeFrames([
        { id: 2, position: [-1, 0, 0], rotation: rotation(2, t/2) },
        { id: 0, position: [2, 0, 2], rotation: rotation(1, t) },
        { id: 1, position: [1, 0, 0], rotation: rotation(0, -t) },
    ]);
    if (stage === 0) m.setTexture(material, { filename: "textures/checker1.png", scale: [2, 0.5] });
    if (stage === 2) {
        m.setTexture(material, { filename: "textures/checker2.png", scale: [0.75, 3] });
        m.setMaterial(material, { diffuse: [0.125, 0.25, 0.5], opacity: 0.625 });
    }
    for (const [i, item] of m.snapshot(root).instances.entries()) {
        const tex = m.texture(item.material);
        const { positions, normals, uv } = m.instanceCorners(i, root);
        for (let k = 0; k < 6; ++k) {
            const [s, instance, corner, texture, ...expected] = rows[cursor++];
            assert.deepEqual([s, instance, corner], [stage, i, k]);
            assert.equal(tex.filename, `textures/checker${texture}.png`);
            const actual = [...tex.scale, ...item.diffuse, item.opacity, ...positions.subarray(3*k, 3*k+3),
                ...normals.subarray(3*k, 3*k+3), ...uv.subarray(2*k, 2*k+2), ...item.bounds.min, ...item.bounds.max];
            assert.equal(actual.length, expected.length);
            actual.forEach((x, j) => assert.ok(Math.abs(x - expected[j]) < 1e-13, `row ${cursor} field ${j}`));
        }
    }
}
assert.equal(cursor, 90);
assert.equal(cursor, rows.length);
const saved = m.snapshot();
const prior = m.instanceCorners(1);
const channels = m.channels(id);
for (const key of Object.keys(attrs)) assert.deepEqual(Array.from(channels[key]), attrs[key]);
channels.uv.fill(0);
assert.deepEqual(Array.from(m.channels(id).uv), attrs.uv);
const big = [Number.MAX_VALUE, 0, 0];
assert.throws(() => m.addNode({ parent: 3 }), RangeError);
assert.throws(() => m.addInstance(id, { node: 3 }), RangeError);
assert.throws(() => m.setNodeFrames([{ id: 0 }, { id: 0 }]), RangeError);
assert.throws(() => m.setNodeFrames([{ id: 0, position: big }, { id: 1, position: big }]), RangeError);
assert.throws(() => m.setChannels(id, { ...attrs, uvIndices: [0,1,2, 3,2,5] }), RangeError);
assert.throws(() => m.setChannels(id, { ...attrs, normals: [0,0,0, 1,0,0] }), RangeError);
assert.throws(() => m.setTexture(material, { filename: "invalid\0texture" }), RangeError);
assert.deepEqual(m.snapshot(), saved);
assert.deepEqual(m.instanceCorners(1), prior);
m.setTexture(material, { filename: "textures/é.png" });
assert.equal(m.texture(material).filename, "textures/é.png");
m.setTexture(material, null);
assert.equal(m.texture(material), null);
assert.equal(m.instanceCorners(0).uv[6], 0.25);
m.setChannels(id, {});
assert.equal(m.instanceCorners(0).uv.length, 0);
assert.deepEqual(m.nodeFrame(0).position, [2, 0, 2]);
