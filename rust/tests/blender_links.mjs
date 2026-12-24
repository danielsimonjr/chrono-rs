// Optional argv[3] is OUT from src/tests/rust/blender-links.sh.
import assert from "node:assert/strict";
import { readFile, mkdir, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-links.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 8);
const model = await createVisualModel(source);
const shape = {positions:[-.375,-.25,0, .375,-.25,0, 0,.25,0], indices:[0,1,2]};
const mesh = model.addMesh(shape,model.addMaterial());
model.addInstance(mesh);
model.addInstance(mesh);
const link = {bodies:[0,1],anchors:[
    {position:[.25,.5,0],rotation:[.8,0,.6,0]},
    {position:[-.25,-.5,.125],rotation:[.8,.6,0,0]},
]};
const frameLinks = [[link],[link],[],[link]];
const frameBodies = [[0,1],[0,1],[0,1],[0]];
const frames = frameLinks.map((_,i)=>[
    {position:[-1+i/8,.125,0],rotation:i ? [.8,0,0,.6] : [1,0,0,0]},
    {position:[1,0,-i/16],rotation:i ? [.8,0,.6,0] : [1,0,0,0]},
]);
const owners = [0,1];
for (const [mode,folder] of ["standard","custom"].entries()) {
    const scene = {resolution:[128,96],cameras:[{position:[0,0,6],aim:[0,0,0],angleDeg:40}]};
    if (mode) scene.frame={position:[.5,.125,-.25],rotation:[.8,0,0,.6]};
    const files=model.exportBlender(frames,{scene,up:"Z",owners,frameBodies,frameLinks,linkSize:.625});
    assert.equal(files.length,5);
    for (let i=0;i<4;++i) {
        const row=rows[mode*4+i];
        const text=files[i+1].text;
        assert.equal(row.length,19);
        const axes=text.split("make_chrono_csys(").slice(1);
        assert.deepEqual(row.slice(0,5),[mode,i,.625,text.split("make_chrono_object_assetlist(").length-1,axes.length]);
        for (const [j,axis] of axes.entries()) {
            const nums=axis.split(",None,")[0].replace(/[()]/g,"").split(",").map(Number);
            assert.equal(nums.length,7);
            nums.forEach((x,k)=>assert.ok(Math.abs(x-row[5+j*7+k])<1e-12));
            assert.ok(axis.includes(",None,0.625)") && axis.includes("'link_0_frame_"+"AB"[j]+"'"));
        }
    }
    if (process.argv[3]) {
        const dir=resolve(process.argv[3],folder,"wasm");
        await mkdir(resolve(dir,"output"),{recursive:true});
        for(const {path,text} of files) await writeFile(resolve(dir,path),text);
    }
}
for (const opts of [{linkSize:.3},{frameLinks:[]},{frameLinks:[[link]],linkSize:-1},
    {frameLinks:[[{...link,bodies:[0,2]}]]},{frameLinks:[[{...link,anchors:[{}]}]]},
    {frameLinks:[[{...link,anchors:[{rotation:[0,0,0,0]},{}]}]]}]) {
    assert.throws(()=>model.exportBlender([frames[0]],{owners,...opts}));
}
const both=model.exportBlender([frames[0]],{owners,rank:2,frameBodies:[[]],frameLinks:[[link,link]],
    frameMeshes:[[{mesh,...shape}]],frameContacts:[[{pointA:[0,0,0],normal:[0,0,1],force:[1,0,0]}]]});
assert.ok(both[1].text.includes("'link_2_1_frame_B'") && both[1].text.includes("if chrono_view_contacts:"));
assert.equal(both[1].text.split("make_chrono_csys(").length-1,4);
assert.ok(!both[1].text.includes("make_chrono_object_assetlist("));

// Raw Wasm callers must provide a complete, bounded packet with valid anchors.
const wasm = (await WebAssembly.instantiate(source)).exports;
function load(values) {
    const address = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer,address,values.length).set(values);
}
const identity = [0,0,0,1,0,0,0];
assert.equal(wasm.visual_material(-1,1,1,1,1),0);
load([...shape.positions,...shape.indices]);
assert.equal(wasm.visual_mesh_add(3,1,0),0);
load(identity);
assert.equal(wasm.visual_add_instance(0,false),0);
assert.equal(wasm.visual_add_instance(0,false),1);
function submit(packet,size=packet.length) {
    load([...packet, 0,0,.001,0,0,0,0,0, 0,.04, 0,1, ...identity,...identity,0,0]);
    wasm.input_buffer(0);
    return wasm.visual_blender_links(2,2,false,1,0,0,0,size);
}
const packet = [.625,1,0,1,...identity,...identity];
for (let i=0; i<packet.length; ++i) assert.equal(submit(packet.slice(0,i)),0);
for (const [i,bad] of [[0,-1],[1,100001],[2,NaN],[3,2],[4,Infinity],[7,0],[14,0]]) {
    const modified = packet.slice();
    modified[i] = bad;
    assert.equal(submit(modified),0);
}
assert.equal(submit([...packet,1]),0);
assert.equal(submit(packet,0xffffffff),0);
assert.ok(submit(packet)>0);
console.log("Chrono Blender mate frames passed");
