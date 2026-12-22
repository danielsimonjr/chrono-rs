import assert from "node:assert/strict";
import { join } from "node:path";
import { readFile, writeFile } from "node:fs/promises";
import { createLineBezier, parseLineBezier, readLineBezierArchive } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await file("line-bezier.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const knots = [
    [[0,0,0], [0,1,2], [0,0,5]],
    [[2,1,.25], [1,-3,-2], [4,4,0]],
    [[1,2,.5], [-2,2,.75], [1,2,3]],
];
const curves = [
    await createLineBezier(source, {knots}),
    await createLineBezier(source, {knots,closed:true}),
    await parseLineBezier(source, await file("line-bezier.txt")),
];
assert.equal(rows.length,27);
const maxTangent = [0,0,0];
for (const [k,line] of curves.entries()) {
    const json = await file(`line-bezier-${k}.json`);
    const copy = await readLineBezierArchive(source,json);
    if (process.argv[3]) await writeFile(join(process.argv[3],`line-bezier-${k}.json`),copy.archive());
    assert.deepEqual(JSON.parse(copy.archive()),JSON.parse(json));
    for (const row of rows.filter(row => row[0]===k)) {
        const [,u,n,closed,coarse,fine] = row;
        assert.equal(line.count,n);
        assert.equal(+line.isClosed(),closed);
        assert.ok(Math.abs(line.sampledLength()-coarse)<1e-14);
        assert.ok(Math.abs(line.sampledLength(8)-fine)<1e-13);
        assert.deepEqual([...line.knotBounds.min,...line.knotBounds.max],row.slice(6,12));
        for (const test of [line,copy]) {
            test.evaluate(u).forEach((x,i) => assert.ok(Math.abs(x-row[12+i])<2e-15));
            test.tangent(u).forEach((x,i) => {maxTangent[k]=Math.max(maxTangent[k],Math.abs(x-row[15+i]));});
            const best = test.nearest([u,.2,.1],2e-5);
            assert.equal(+best.converged,row[19]);
            assert.ok(Math.abs(best.parameter-row[18])<1e-14);
        }
    }
    const bad = JSON.parse(json);
    bad.line.complexityU++;
    await assert.rejects(readLineBezierArchive(source,JSON.stringify(bad)));
}
assert.deepEqual(maxTangent.slice(0,2),[0,0]);
assert.ok(maxTangent[2] < 3e-8);
assert.ok(curves[0].evaluate(.125)[2]>curves[0].knotBounds.max[2]);
assert.deepEqual(curves[1].evaluate(1),curves[1].evaluate(0));
assert.ok(curves[0].curveDistance(curves[2],8).mean>0);
await assert.rejects(createLineBezier(source,{knots:[]}));
await assert.rejects(parseLineBezier(source,"3 3\n0 0 0"));
