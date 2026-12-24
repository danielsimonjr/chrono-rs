// Optional argv[3] is OUT from src/tests/rust/blender-deform.sh.
import assert from "node:assert/strict";
import { readFile, mkdir, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-deform.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 8);

function deform(step) {
    const positions = [-.625,-.625,0, .625,-.625,0, .625,.625,0, -.625,.625,0];
    const indices = [0,1,2, 2,3,0];
    const uv = { coords: [0,0, 1,0, 1,1, 0,1] };
    if (step === 1) {
        positions.splice(3, 3, .375,-.5,.75);
        positions.splice(9, 3, -.75,.75,-.5);
    } else if (step === 2) {
        positions.push(.125,-.25,.875);
        indices.splice(0, 6, 0,1,4, 1,2,4, 2,3,4, 3,0,4);
        uv.coords.push(.625,.25, .25,.75);
        uv.indices = [0,1,4, 1,2,4, 2,3,5, 3,0,5];
    } else if (step === 3) {
        positions.splice(6, 6, 0,.875,.25);
        indices.length = 3;
        uv.coords.length = 6;
    }
    const colors = Float32Array.from(positions, (_, i) => (Math.floor(i / 3) + step) % 3 === i % 3 ? 1 : .125);
    return { mesh: 0, positions, indices, uv, colors };
}

function values(text, name, index = 0) {
    return text.split(name + " = [\n")[index+1].split("]")[0].replace(/[()\s]/g, "")
        .split(",").filter(Boolean).map(Number);
}

const marker = { mesh: 1, positions: [-.25,-1.125,0, .25,-1.125,0, 0,-.875,0], indices: [0,1,2] };
const model = await createVisualModel(source);
const material = model.addMaterial({ diffuse: [.5,.25,.125] });
const left = model.addMesh(deform(0), material);
const hub = model.addMesh(marker, material);
for (const id of [left,left,hub]) model.addInstance(id);
const original = model.mesh(left);
const poses = [-1,1,0].map(x => ({ position: [x,0,0] }));
const settings = { owners: [0,1,2], up: "Z", scene: { resolution: [128,96],
    cameras: [{ position: [0,0,6], aim: [0,0,0], angleDeg: 40 }] } };
for (const [mode, folder] of ["mixed","all"].entries()) {
    const frameMeshes = [0,1,2,3].map(step => mode ? [deform(step), marker] : [deform(step)]);
    const files = model.exportBlender(frameMeshes.map(() => poses), { ...settings, frameMeshes });
    assert.equal(files.length, 5);
    for (let i = 0; i < 4; ++i) {
        const state = files[i+1].text;
        const assets = files[0].text;
        const hub = mode ? state : assets;
        const p = values(state,"verts"), t = values(state,"faces");
        const xyz = Array.from(state.matchAll(/make_chrono_object_assetlist\('body_\d+',\(([^)]+)\)/g),
            m => m[1].split(",").map(Number)).flat();
        assert.equal(state.split("['shape_0',").length, 3);
        assert.deepEqual([mode,i,assets.split("chrono_assets.objects.link(").length-1,
            state.split("chrono_frame_assets.objects.link(").length-1, ...xyz,
            ...values(hub,"verts",mode), ...values(hub,"faces",mode),
            p.length/3,t.length/3,...p,...t,...values(state,"uvs"),...values(state,"colors")], rows[4*mode+i]);
    }
    if (process.argv[3]) {
        const dir = resolve(process.argv[3],folder,"wasm");
        await mkdir(resolve(dir,"output"), {recursive:true});
        for (const {path,text} of files) await writeFile(resolve(dir,path),text);
    }
}

const first = deform(0);
for (const frameMeshes of [[], [[]], [[first,first]], [[{...first, colors: [.5]}]],
    [[{...first, indices: [0,1,9]}]], [[{...first, uv: {coords: [0,0]}}]],
    [[{...first, colors: Array(12).fill(1.5)}]], [[{...first,mesh:2}]], [[{...first,bad:true}]]]) {
    assert.throws(() => model.exportBlender([poses],{...settings,frameMeshes}));
}
assert.throws(() => model.exportBlender([poses,poses],{...settings,frameMeshes:[[first],[marker]]}));
assert.throws(() => model.exportBlender([poses],{...settings,frameMeshes:[[first]],uvMaps:[{...first.uv,mesh:0}]}));
const combined = model.exportBlender([poses],{...settings, frameMeshes:[[{...first,colors:[]}]],
    frameMaterials:[[{roughness:.25}]],frameContacts:[[{pointA:[0,0,0],force:[0,0,1],normal:[0,0,1]}]]});
assert.ok(combined[1].text.includes("['frame_material_0']") && combined[1].text.includes("if chrono_view_contacts:"));
assert.deepEqual(model.mesh(left), original);

// Raw caller packet lengths must isolate the dynamic data from the scene.
const wasm = (await WebAssembly.instantiate(source)).exports;
function load(values) {
    const address = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer,address,values.length).set(values);
}
const triangle = [0,0,0, 1,0,0, 0,1,0, 0,1,2];
const identity = [0,0,0,1,0,0,0];
assert.equal(wasm.visual_material(-1,1,1,1,1),0);
load(triangle);
assert.equal(wasm.visual_mesh_add(3,1,0),0);
load(identity);
assert.equal(wasm.visual_add_instance(0,false),0);
const packet = [1,0, 3,1,1,1, ...triangle, 1,0,0, 0,1,0, 0,0,1, 0,3,0, 0,0, 1,0, 0,1];
function submit(update, size = update.length) {
    load([...update, 0,0,.001,0,0,0,0,0, 0,.04, ...identity,0,0]);
    wasm.input_buffer(0);
    return wasm.visual_blender_dynamic(0,1,false,1,0,size);
}
for (let i=0; i<packet.length; ++i) assert.equal(submit(packet.slice(0,i)),0);
for (const [i,bad] of [[0,0],[1,1],[2,0xffffffff],[3,-1],[4,.5],[5,2],[6,Infinity],[18,NaN],[27,1]]) {
    const values = packet.slice();
    values[i] = bad;
    assert.equal(submit(values),0);
}
assert.equal(submit([...packet,1]),0);
assert.equal(submit(packet,0xffffffff),0);
assert.ok(submit(packet)>0);
console.log("Blender dynamic mesh export passed");
