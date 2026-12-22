import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createNurbsSurface, readNurbsSurfaceArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("nurbs-archive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 75);
let edited;
for (let i = 0; i < 3; ++i) {
    const name = `nurbs-archive-${i}.json`;
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    const patch = await readNurbsSurfaceArchive(source, text);
    const definition = patch.definition();
    const copy = await createNurbsSurface(source, i ? definition : undefined);
    assert.deepEqual(copy.definition(), definition);
    if (i === 2) assert.deepEqual(edited.definition(), definition);
    const archive = (i === 2 ? edited : copy).archive();
    assert.deepEqual(JSON.parse(archive), JSON.parse(text));
    if (process.argv[3]) await writeFile(join(process.argv[3],name), archive);
    definition.points[0][0][0] = 999;
    assert.notEqual(patch.definition().points[0][0][0], 999);
    const samples = rows.filter(a => a[0] === i);
    assert.equal(samples.length, 25);
    for (const row of samples) {
        const [id,du,dv,nu,nv,wire,u,v,x,y] = row;
        assert.deepEqual([id,du,dv,nu,nv,wire], [i,patch.degreeU,patch.degreeV,...patch.size,+patch.isWireframe()]);
        assert.deepEqual([patch.toKnot("u",u),patch.toKnot("v",v)], [x,y]);
        assert.deepEqual([patch.fromKnot("u",x),patch.fromKnot("v",y)], row.slice(10,12));
        const values = [...patch.evaluate(u,v),...patch.displayNormal(u,v)];
        values.forEach((q,k) => assert.ok(Math.abs(q - row[12+k]) < 2e-15, String(row)));
    }
    if (i === 1) {
        edited = copy;
        edited.setControl(1,1,[.125,-.625,.875],4.25);
        assert.ok((await edited.elevateDegree("u")).isWireframe());
        assert.ok(!edited.irrlichtSurface().wireframe);
        patch.setWireframe(false);
        assert.ok(!patch.isWireframe());
    }
    assert.throws(() => patch.toKnot("z",0));
    assert.throws(() => patch.setWireframe(0));
    for (const change of [
        p => p.m_points.rows++,
        p => p.m_knots_u.data.pop(),
        p => p.m_weights.data[0] = 0,
        p => p.m_knots_v.columns++,
        p => p._version_ChSurfaceNurbs++,
    ]) {
        const bad = JSON.parse(archive);
        change(bad.patch);
        await assert.rejects(readNurbsSurfaceArchive(source, JSON.stringify(bad)));
    }
}
