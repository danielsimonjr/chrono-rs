// Optional argv[3] is OUT from src/tests/rust/blender-list.sh.
import assert from "node:assert/strict";
import { readFile, mkdir, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-list.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const model = await createVisualModel(source);
function shape(step) {
    return { mesh:1, positions:[-.375,-.5,0, .375,-.5,0, step/16,.5,0], indices:[0,1,2] };
}
for (const diffuse of [[1,.5,.125],[.125,.5,1]]) model.addMesh(shape(0),model.addMaterial({diffuse}));
for (const id of [0,0,1]) model.addInstance(id);
const owners = [0,1,2];
const frameBodies = [[0],[0,2,2],[1,2],[],[0,1,2],[0]];
const poses = frameBodies.map((_,step) => owners.map(i => ({position:[i-1,step/16,0]})));
const frameMeshes = frameBodies.map((_,step) => [shape(step)]);
const scene = {resolution:[128,96],cameras:[{position:[0,0,6],aim:[0,0,0],angleDeg:40}]};
const options = { owners, scene, frameMeshes, frameBodies, up:"Z" };
// Original ExportShapes ignores the visible flag. Opt in for the third run.
model.setVisible(0,false);
for (const [mode,folder] of ["plain","ranked","visible"].entries()) {
    const rank = mode ? 7 : -1;
    const visibleOnly = mode===2;
    const bodyTags = visibleOnly ? [101,102,103] : undefined;
    const files = model.exportBlender(poses,{...options,rank,visibleOnly,bodyTags});
    const prefix = mode ? "7_" : "";
    assert.equal(files.length,7);
    assert.ok(files[0].text.includes("'shape_"+prefix+"0'"));
    for (let step=0;step<6;++step) {
        const row = rows[Math.min(mode,1)*6+step];
        const script = files[step+1].text;
        assert.deepEqual(row.slice(0,2),[rank,step]);
        assert.equal(script.split("chrono_frame_assets.objects.link(").length-1,row[2]);
        if (row[2]) assert.ok(script.includes("("+row[3]+",0.5,0.0),"));
        const children = script.split("make_chrono_object_assetlist(").slice(1);
        for (const id of owners) {
            const [active,...pos] = row.slice(4+4*id,8+4*id);
            if (!active || visibleOnly && id!==2) continue;
            const name = bodyTags?.[id] ?? "body_"+id;
            const body = children.shift();
            assert.ok(body.startsWith("'"+name+"',("));
            assert.deepEqual(body.split("(")[1].split(")")[0].split(",").map(Number),pos);
            const asset = prefix+Number(id===2);
            assert.ok(body.includes("'shape_"+asset+"'") && body.includes("'material_"+asset+"'"));
        }
        assert.equal(children.length,0);
        if (step===3) assert.equal(script,"");
    }
    if (process.argv[3]) {
        const dir = resolve(process.argv[3],folder,"wasm");
        await mkdir(resolve(dir,"output"), {recursive:true});
        for (const {path,text} of files) await writeFile(resolve(dir,path),text);
    }
}
for (const bad of [{bodyTags:[1,2,2]},{bodyTags:[1,2]},{bodyTags:[-2147483649,1,2]},
    {frameBodies:[]},{frameBodies:[[3],[],[],[],[],[]]},{rank:-2},{rank:1.5},{visibleOnly:0}]) {
    assert.throws(()=>model.exportBlender(poses,{...options,...bad}));
}
const hidden = frameMeshes.slice();
hidden[0]=[{...shape(0),uv:{coords:[0,0]}}];
assert.throws(()=>model.exportBlender(poses,{...options,frameMeshes:hidden}));
const result = model.exportBlender([poses[0]],{owners,rank:5,frameBodies:[[0]],frameMaterials:[[{},{}]],
    frameContacts:[[{pointA:[1,2,3],force:[0,1,0],normal:[1,0,0]}]]});
assert.ok(result[1].text.includes("['frame_material_5_0']"));
assert.ok(result[1].text.includes("if chrono_view_contacts:"));

// Exercise lengths, signed tags and flags without the JS preflight.
const wasm = (await WebAssembly.instantiate(source)).exports;
function load(values) {
    const address = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer,address,values.length).set(values);
}
const identity = [0,0,0,1,0,0,0];
assert.equal(wasm.visual_material(-1,1,1,1,1),0);
load([...shape(0).positions,...shape(0).indices]);
assert.equal(wasm.visual_mesh_add(3,1,0),0);
load(identity);
assert.equal(wasm.visual_add_instance(0,false),0);
function submit(packet, size = packet.length) {
    load([...packet, 0,0,.001,0,0,0,0,0, 0,.04, ...identity,0,0]);
    wasm.input_buffer(0);
    return wasm.visual_blender_list(0,1,false,1,0,0,size);
}
const packet = [7,0,1,1,-123,1];
for (let i=0; i<packet.length; ++i) assert.equal(submit(packet.slice(0,i)),0);
for (const [i,bad] of [[0,-2],[1,2],[2,NaN],[3,-1],[4,2147483648],[5,.5]]) {
    const modified = packet.slice();
    modified[i] = bad;
    assert.equal(submit(modified),0);
}
assert.equal(submit([...packet,1]),0);
assert.equal(submit(packet,0xffffffff),0);
assert.ok(submit(packet)>0);
console.log("Chrono render list replay passed");
