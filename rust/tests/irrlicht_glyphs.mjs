import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createGlyphs } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("irrlicht-glyphs.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const p = [.1,-.2,.4], q = [-.5,.75,.2], vector = [2,-3,.5], rotation = [.8,0,0,.6];
const a = {position:p,color:[.25,.5,.75]}, b = {position:q,color:[.125,.375,1]};
const cases = [
    {items:[a,b]},
    {mode:"vector",items:[{...a,vector},{...b,vector,rotation}],zbufferHide:false},
    {mode:"frame",items:[{position:q,rotation}],size:.75,zbufferHide:false},
    {mode:"tensor",items:[{position:p,rotation,eigenvalues:vector},{position:q,eigenvalues:[-1,0,2]}],size:.75},
    {items:[{position:q}],size:.75},
    {items:[],size:.75},
];
const batch = await createGlyphs(source);
assert.equal(rows.length,cases.length);
const snapshots = cases.map(c => batch.irrlicht(c));
for (const [k,s] of snapshots.entries()) {
    const {items,size=.002} = cases[k];
    const actual = [k,items.length,size,+s.wireframe,+s.lighting,+s.backfaceCulling,+s.zbufferHide,1,
        s.positions.length/3,s.indices.length,...s.bounds.min,...s.bounds.max];
    for (let j=0;j<s.argb.length;j++)
        actual.push(...s.positions.subarray(3*j,3*j+3),...s.normals.subarray(3*j,3*j+3),...s.uv.subarray(2*j,2*j+2),s.argb[j]);
    assert.deepEqual([...actual,...s.indices],rows[k]);
}
for (const invalid of [
    {items:[a],size:-1}, {items:new Array(3000).fill(a)}, {items:[{position:p,color:[1.1,0,0]}]},
    {mode:"vector",items:[{position:p,vector}],vectorScale:1e100}, {mode:"vector",items:[a]},
    {mode:"frame",items:[{position:q,rotation:[0,0,0,0]}]}, {mode:"tensor",items:[{position:q}]},
]) assert.throws(()=>batch.irrlicht(invalid),RangeError);
assert.deepEqual(batch.irrlicht(cases[0]),snapshots[0]);
