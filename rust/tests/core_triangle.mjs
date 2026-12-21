// Compare ChTriangle geometry and a C++ scan using ClosestTrianglePointToPoint.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSurfaceIndex, triangleQuery } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-triangle.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 264);

const grid = warp => Array.from({length: 63}, (_, i) => {
    const x = i%9, y = Math.floor(i/9);
    return [x, y, warp ? (x*y%5)/8 : 0];
});
const triangles = [];
for (let j=0; j<6; ++j) for (let i=0; i<8; ++i) {
    const k = j*9+i;
    triangles.push([k,k+1,k+9], [k+10,k+9,k+1]);
}
let positions = grid(false);
const index = await createSurfaceIndex(source, {vertices: positions, triangles});
const near = (a,b) => assert.ok(Math.abs(a-b)<2e-14, `${a} vs ${b}`);
function equal(a,b) {
    assert.equal(a.length,b.length);
    a.forEach((x,i) => near(x,b[i]));
}
function witness(hit, vertices, row) {
    equal(hit.point, row.slice(36,39));
    near(hit.distance, row[39]);
    assert.ok(hit.weights.every(w => w>=0 && w<=1));
    near(hit.weights.reduce((a,b) => a+b), 1);
    equal(hit.point, [0,1,2].map(i => hit.weights.reduce((s,w,j) => s+w*vertices[j][i],0)));
}
let stage = -1;
for (const [line,row] of rows.entries()) {
    assert.equal(row.length,40);
    const xyz = i => row.slice(i,i+3);
    const vertices = [xyz(2),xyz(5),xyz(8)], p = xyz(11);
    const q = await triangleQuery(source, vertices, p);
    equal(q.bounds.min,xyz(14));
    equal(q.bounds.max,xyz(17));
    equal(q.barycenter,xyz(20));
    near(q.area,row[23]);
    assert.equal(q.degenerate,Boolean(row[24]));
    if (row[25]) {
        equal(q.normal,xyz(26));
        near(q.plane.height,row[29]);
        equal(q.plane.uv,row.slice(30,32));
        assert.equal(q.plane.inside,Boolean(row[32]));
        equal(q.plane.point,xyz(33));
    } else {
        assert.equal(q.normal,null);
        assert.equal(q.plane,null);
    }
    witness(q.closest,vertices,row);
    if (row[0]<0) continue;
    if (row[0]!==stage) {
        stage=row[0];
        positions=grid(stage===1);
        index.refit(positions.flat());
    }
    const hit=index.closest(p);
    if (line===150) {
        // Same witness on a reversed common edge. C++ differs by roundoff.
        assert.equal(row[1],27);
        assert.equal(hit.face,26);
        const t=85/129;
        equal(hit.closest.point,[5+t,2-t,t/8]);
        assert.equal(hit.closest.weights[0],0);
    } else {
        assert.equal(hit.face,row[1]);
    }
    witness(hit.closest,triangles[hit.face].map(i => positions[i]),row);
}
const point = [.5,.5,2], before = index.closest(point);
assert.equal(before.face,0);
equal(before.closest.weights,[0,.5,.5]);
for (const bad of [[], new Float64Array(189), new Float64Array(189).fill(NaN)]) {
    assert.throws(() => index.refit(bad));
    assert.deepEqual(index.closest(point),before);
}
assert.throws(() => index.closest([0,NaN,1]));
await assert.rejects(triangleQuery(source,[[1,0,0]],point));
const thin = await triangleQuery(source,[[0,0,0],[1,0,0],[1,1e-9,0]],[.75,.25e-9,1]);
equal(thin.plane.uv,[.5,.25]);
equal(thin.closest.point,thin.plane.point);
const long = await triangleQuery(source,[[-1e16,0,0],[0,0,0],[0,1,0]],[-1,.25,0]);
equal(long.closest.point,[-1,.25,0]);
assert.ok(Math.abs(long.closest.weights[0]-1e-16)<1e-30);
console.log("ChTriangle reference passed for 264 queries including 240 mesh scans");
