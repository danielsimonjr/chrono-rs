import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createLinePoly, readLinePolyArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const points = [[1,0,-1],[-2,.5,0],[-2,.5,0],[2,3,4],[.375,1,2]];
const rows = (await readFile(new URL("line-poly.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 88);
let curve;
for (const row of rows) {
    const [n, closed, t, degree, count, length] = row;
    if (curve?.count !== n || curve.isClosed() !== Boolean(closed))
        curve = await createLinePoly(source, { points: points.slice(0,n), closed: Boolean(closed) });
    assert.equal(curve.degree, degree);
    assert.equal(curve.count, count);
    const nearest = curve.nearest([t,.2,-.5], 2e-5);
    const values = [curve.sampledLength(7), ...curve.evaluate(t), ...curve.tangent(t),
        nearest.parameter, Number(nearest.converged)];
    assert.equal(values.length + 5, row.length);
    values.forEach((x,i) => assert.ok(Math.abs(x-row[i+5]) < 1e-12, String(row)));
    assert.equal(curve.sampledLength(1), length);
}
for (const closed of [false,true]) {
    const name = closed ? "line-poly-closed.json" : "line-poly-open.json";
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    const line = await readLinePolyArchive(source, text);
    assert.deepEqual(JSON.parse(line.archive()), JSON.parse(text));
    if (process.argv[3]) await writeFile(join(process.argv[3],name), line.archive());
    const copy = await readLinePolyArchive(source, line.archive());
    assert.throws(() => copy.setPoint(0,[NaN,0,0]));
    assert.throws(() => copy.point(-1));
    assert.throws(() => copy.setClosed(0));
    assert.throws(() => copy.evaluate(Infinity));
    assert.throws(() => copy.setPoint(2**32, points[2]));
    assert.deepEqual(copy.point(0), points[0]);
    copy.setPoint(0, [0,1,0]);
    copy.setClosed(!closed);
    assert.deepEqual(copy.evaluate(2), closed ? points[4] : [0,1,0]);
    assert.deepEqual(line.point(0), points[0]);
    assert.ok(copy.curveDistance(line,12).maximum > .1);
    await assert.rejects(readLinePolyArchive(source, text.replace("LINE_POLY","LINE")));
}
await assert.rejects(createLinePoly(source, {points: []}));
