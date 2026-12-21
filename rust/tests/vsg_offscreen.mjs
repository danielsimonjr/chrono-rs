// vsg-offscreen.sh uses actual VSG indexed draws and Vulkan RGBA8 readback.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const csv = async file => (await readFile(new URL(file,import.meta.url),"utf8")).trim()
    .split("\n").map(row => row.split(",").map(Number));
const images = await csv("vsg-offscreen.csv");
const buffers = await csv("vsg-buffers.csv");
assert.equal(images.length, 6);
assert.equal(buffers.length, 72);

const model = await createVisualModel(source);
const colors = [1,0,0, 0,1,0, 0,0,1, 1,1,0];
const mesh = model.addMesh({
    positions: [-.25,-.5,-.25, .25,-.5,-.25, -.25,.5,.25, .25,.5,.25],
    indices: [0,1,2, 2,1,3], colors,
}, model.addMaterial());
model.setChannels(mesh,{ uv: [0,0, 1,0, 0,1, 1,1] });
model.addInstance(mesh,{ position: [-.625,0,0] });
model.addInstance(mesh);
model.addInstance(mesh,{ position: [.625,0,0], rotation: [.5,.5,.5,.5] });
const bindings = [{tag:10}, {tag:20,dynamic:true}, {tag:30,dynamic:true}];
assert.throws(() => model.renderVsg(32,16), RangeError);
model.bindVsg(bindings);

let initial;
for (let i = 0; i < images.length; ++i) {
    if (i === 1 || i === 4) model.updateMesh(mesh,{
        heights: [-.25,-.125,.125,.25], colors: [0,.5,1,...colors.slice(3)],
    });
    if (i === 2) model.setVsgVisible(20,false);
    if (i === 3) model.setVsgVisible(-1,false);
    if (i === 4) model.setVsgVisible(30,true);
    if (i === 5) {
        model.setVsgVisible(-1,true);
        model.resetMesh(mesh);
    }
    model.updateVsg();
    const [step, a, b, c, ...pixels] = images[i];
    assert.equal(step,i);
    const draws = model.vsgDraws();
    assert.deepEqual(draws.map(d => d.buffer),[0,1,1]);
    assert.deepEqual(draws.map(d => d.tag),[10,20,30]);
    assert.deepEqual(draws.map(d => Number(d.visible)),[a,b,c]);
    for (const id of [0,1]) {
        const data = model.vsgBuffer(id);
        assert.equal(data.positions.length,id ? 18 : 12);
        assert.equal(data.mesh,mesh);
        assert.equal(data.dynamic,Boolean(id));
        for (const [frame,slot,corner,k,...values] of buffers) {
            if (frame !== i || slot !== id) continue;
            assert.equal(data.indices[corner],k);
            const read = (v,n) => v.subarray(k*n,(k+1)*n);
            assert.deepEqual([...read(data.positions,3), ...read(data.normals,3),
                ...read(data.uv,2), ...read(data.colors,4)], values);
        }
    }
    const image = model.renderVsg(32,16);
    if (!i) initial = image;
    if (i === 5) assert.deepEqual(image,initial);
    assert.equal(image.length,pixels.length*4);
    for (let j = 0; j < image.length; ++j) {
        const ref = (pixels[j>>2] >>> ((j%4)*8)) & 255;
        assert.ok(Math.abs(ref-image[j]) <= (j%4 === 3 ? 0 : 1), [i,j,ref,image[j]]);
    }
}
for (const invalid of [[], [{tag:3.4},{},{}], [{dynamic:1},{},{}]]) {
    assert.throws(() => model.bindVsg(invalid), RangeError);
}
assert.throws(() => model.vsgBuffer(2), RangeError);
assert.throws(() => model.renderVsg(4000,4000), RangeError);
for (const x of [0, -1, 1e40, Infinity, NaN]) assert.throws(() => model.renderVsg(32,16,x), RangeError);
model.addInstance(mesh);
assert.throws(() => model.updateVsg(), RangeError);
assert.deepEqual(model.renderVsg(32,16),initial);
