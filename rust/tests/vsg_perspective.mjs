// C++ output of vsg::Perspective with a D32_SFLOAT depth attachment.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const camera = { eye: [0,0,0], target: [0,0,-3], up: [0,1,0], fovYDeg: 90, near: 1, far: 9 };
const poses = [
    [-2,-1,-2, 4,-2,-4, 0,3,-4],
    [-3,-1.5,0, 3,-1.5,0, -3,1.5,0, 3,1.5,0],
    [-3,-1.25,-2, 2,-1.25,-2, .375,1,.25],
    [-12,.5,-4, 14,.5,-3, 0,11,-12],
];
async function setup(reverse) {
    const model = await createVisualModel(wasm);
    const colors = [[1,1,1],[1,.5,0],[0,1,1],[1,0,1]];
    for (const [i,positions] of poses.entries()) {
        const material = model.addMaterial({ diffuse: colors[i] });
        model.addMesh({ positions, colors: i ? [] : [1,0,0,0,1,0,0,0,1],
            indices: i === 1 ? [0,1,2,2,1,3] : [0,1,2] },material);
    }
    const ids = reverse ? [3,2,1,0] : [0,1,2,3];
    for (const i of ids) model.addInstance(i,{ position: [0,0,i === 1 ? -3.25 : 0] });
    model.bindVsg(ids.map(tag => ({tag})));
    return model;
}

const rows = (await readFile(new URL("vsg-perspective.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,9);
const model = await setup(false);
const reversed = await setup(true);
const frames = [];
for (const [i,row] of rows.entries()) {
    assert.equal(row.length,1029);
    assert.equal(row[0],i);
    const scene = i === 3 ? reversed : model;
    for (const [j,d] of scene.vsgDraws().entries()) scene.setVsgVisible(d.tag,Boolean(row[1+j]));
    const shift = i === 8 ? 1_000_000_001 : 0;
    scene.updateVsg({position: [shift,0,0]});
    const view = i === 7 ? { ...camera, eye: [.5,1,.75], fovYDeg: 72 }
        : { ...camera, eye: [shift,0,0], target: [shift,0,-3] };
    const image = scene.renderVsgPerspective(32,16,view);
    frames.push(image);
    assert.equal(image.rgba.length,2048);
    assert.equal(image.depth.length,512);
    for (let k = 0; k < 512; ++k) {
        for (let c = 0; c < 4; ++c) {
            const expected = (row[5+k] >>> (8*c)) & 255;
            assert.ok(Math.abs(image.rgba[4*k+c]-expected) <= (c === 3 ? 0 : 1), [i,k,c,image.rgba[4*k+c],expected]);
        }
        assert.ok(Math.abs(image.depth[k]-row[517+k]) < 5e-7, [i,k,image.depth[k],row[517+k]]);
    }
}
assert.deepEqual(frames[2],frames[3]);
assert.deepEqual(frames[6],frames[8]);
model.updateVsg();
for (let i = 0; i < 512; ++i) {
    assert.equal(frames[2].depth[i],Math.max(frames[0].depth[i],frames[1].depth[i]));
}
for (const invalid of [
    {target:[0,0,0]}, {up:[0,0,-1]}, {eye:[0,0,NaN]}, {fovYDeg:180},
    {fovYDeg:0}, {near:-1}, {far:1}, {near:1e-70}, {far:Infinity},
]) assert.throws(() => model.renderVsgPerspective(32,16,{...camera,...invalid}),RangeError);
assert.deepEqual(frames[6],model.renderVsgPerspective(32,16,camera));
