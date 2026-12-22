import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIrrlichtMesh } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("irrlicht-mesh.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const patch = () => ({
    mesh:{vertices:[[0,0,0],[1,0,0],[0,1,0],[1,1,.75]],triangles:[[0,1,2],[1,3,2]]},
    normals:[0,0,1,0,0,1,0,0,1,1,0,0], colors:[1,0,0,0,1,0,0,0,1,.25,.5,.75],
    uv:[0,.125,1,.125,0,.75,1,.75],
});
const materials = [[1,.5,0,.75],[.25,0,1,1]];
const view = await createIrrlichtMesh(source);
let index = 0;
for (let mode=0; mode<3; mode++) {
    const a = patch();
    if (mode===2) Object.assign(a,{materialIndices:[1,0],uvIndices:[0,1,2,1,3,-1]});
    for (let k=0; k<3; k++) {
        if (k===1) {
            a.mesh.vertices[1][0]=3;
            a.mesh.vertices[3][2]=2;
            a.normals.splice(3,3,0,1,0);
            a.colors.splice(3,3,.25,.5,0);
            a.uv.splice(2,2,.25,.25);
            if (mode!==1) Object.assign(a,{normalIndices:[0,0,0,0,3,0],
                colorIndices:[2,1,0,1,0,3],uvIndices:[0,1,2,1,3,2]});
            if (mode===2) a.materialIndices=[0,0];
        }
        if (k===2 && mode===0) Object.assign(a,{colors:[],colorIndices:[],uv:[],uvIndices:[]});
        if (k===2 && mode===2) a.uvIndices[3]=2;
        const buffers = mode===1 && k>0 ? view.update(a,[2*k-1]) : view.load(a,{
            fixedConnectivity:mode===1, wireframe:k>0, backfaceCulling:k>0, materials:mode===2 ? materials : [],
        });
        for (const [b,s] of buffers.entries()) {
            assert.equal(s.fixedConnectivity,mode===1);
            const actual = [mode,k,b,+s.wireframe,+s.lighting,+s.backfaceCulling,s.argb.length,
                s.indices.length,...s.bounds.min,...s.bounds.max];
            for (let j=0;j<s.argb.length;j++)
                actual.push(...s.positions.subarray(3*j,3*j+3),...s.normals.subarray(3*j,3*j+3),
                    ...s.uv.subarray(2*j,2*j+2),s.argb[j]);
            assert.deepEqual([...actual,...s.indices],rows[index++]);
            if (mode===1 && k===2) assert.deepEqual(s.currentBounds.max,[3,1,2]);
        }
    }
}
assert.equal(index,rows.length);
const a = patch();
assert.throws(()=>view.update(a,[0]),RangeError);
const initial = view.load(a,{fixedConnectivity:true});
a.normals[0]=1;
assert.throws(()=>view.update(a,[0,4]),RangeError);
assert.throws(()=>view.load(a,{materials}),RangeError);
assert.deepEqual(view.update(a,[]),initial);
assert.notDeepEqual(view.update(a,[0]),initial);
