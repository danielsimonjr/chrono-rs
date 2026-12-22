import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBulletQueries } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const query = await createBulletQueries(source);
const rows = (await readFile(new URL("bullet-queries.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,72);
const half = [1,2,3];
for (const v of rows) {
    assert.equal(v.length,32);
    const xyz = i => v.slice(i,i+3);
    const [c,d,h,p,n,tol] = [xyz(0),xyz(3),v[6],xyz(7),xyz(10),v[13]];
    const projected = query.projectLine(c,d,p);
    assert.ok(projected.point.every((x,i) => x === v[14+i]));
    assert.equal(projected.distance,v[17]);
    const b = query.pointBox(half,c);
    assert.ok(b.point.every((x,i) => x === v[18+i]));
    assert.deepEqual([b.mask,b.inside,b.face],[v[21],Boolean(v[22]),v[23]]);
    assert.ok(query.linePlane(c,d,p,n,tol) === (v[24] ? v[25] : null));
    const interval = (hit,i) => {
        if (!v[i]) assert.equal(hit,null);
        else assert.ok(hit?.length === 2 && hit[0] === v[i+1] && hit[1] === v[i+2]);
    };
    interval(query.segmentBox(half,c,d,h,tol),26);
    interval(query.segmentCylinder(c,d,h,{center:p,axis:n,halfHeight:1,radius:0.5},tol),29);
}
const o = [0,0,0], x = [1,0,0], z = [0,0,1];
const cylinder = {center:o,axis:z,halfHeight:1,radius:0.5};
assert.equal(query.segmentCylinder([0,1,0],x,1,cylinder),null);
assert.deepEqual([...query.segmentCylinder(z,x,1,cylinder)],[-0.5,0.5]);
assert.equal(query.linePlane(o,x,o,z),null);
assert.throws(()=>query.pointBox(x,o));
assert.throws(()=>query.projectLine(o,o,x));
assert.throws(()=>query.linePlane(o,x,o,z,-1));
assert.throws(()=>query.segmentBox(half,o,x,-1));
assert.throws(()=>query.segmentCylinder(z,x,1,{...cylinder,radius:NaN}));
assert.throws(()=>query.segmentCylinder(z,x,1,{...cylinder,axis:half}));
console.log("72 Chrono scalar geometry query sets match.");
