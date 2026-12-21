// Compare generated add-on files to the C++ ChBlender fixture.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-export.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
const model = await createVisualModel(source);
const mat = model.addMaterial({ diffuse: [0.125, 0.25, 0.5], opacity: 0.625 });
const quad = model.addMesh({
    positions: [2,1,0, 3,1,0, 3,2,0, 2,2,0],
    indices: [0,1,2, 2,3,0],
}, mat);
model.addInstance(quad, { position: [1,1,0] });
model.addInstance(quad, { position: [0,-1,0], rotation: [0.8,0,0,0.6] });
model.addInstance(quad, { position: [0.5,0,0] });
const frames = [0, 3].map(i => [rows[i], rows[i + 2]].map(r => ({
    position: r.slice(3, 6), rotation: r.slice(6, 10),
})));
const files = model.exportBlender(frames, { owners: [0,0,1] });
assert.deepEqual(files.map(f => f.path),
    ["exported.assets.py", "output/state00000.py", "output/state00001.py"]);
assert.equal(files[0].text.match(/bpy\.data\.meshes\.new/g).length, 1);
assert.equal(files[0].text.match(/make_bsdf_material/g).length, 1);
assert.match(files[0].text, /'material_0',\(0\.125,0\.25,0\.5,1\),metallic=0,transmission=0\.375/);
assert.ok(files[0].text.includes("faces = [\n(0,1,2),\n(2,3,0),"));

function compare(line, expected) {
    const numbers = line.split(",").slice(1, 8).map(x => Number(x.replace(/[()]/g, "")));
    assert.equal(numbers.length, 7);
    numbers.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 5e-7));
}
for (const [step, { text }] of files.slice(1).entries()) {
    const lines = text.trim().split("\n");
    for (const [i, row] of rows.slice(step * 3, step * 3 + 3).entries()) {
        assert.equal(row[0], step);
        if (i !== 1) {
            const parent = lines.shift();
            assert.ok(parent.startsWith(`make_chrono_object_assetlist('body_${row[2]}',`));
            compare(parent, row.slice(10, 17));
        }
        const child = lines.shift();
        assert.ok(child.startsWith(` ['shape_${row[17]}',`));
        assert.ok(child.endsWith(`['material_${row[18]}']],`));
        compare(child, row.slice(19));
        if (i !== 0) assert.equal(lines.shift(), "])");
    }
    assert.equal(lines.length, 0);
}
const [, state] = model.exportBlender([[{}]], { up: "Z", startFrame: 27 });
assert.equal(state.path, "output/state00027.py");
assert.ok(state.text.includes("'body_0',(0.0,0.0,0.0),(1.0,0.0,0.0,0.0)"));
for (const owners of [[0,0], [0,0,2], [0,0,0], [0,1.5,0]]) {
    assert.throws(() => model.exportBlender(frames, { owners }));
}
assert.throws(() => model.exportBlender([]));
assert.throws(() => model.exportBlender([[{}]], { up: "X" }));
assert.throws(() => model.exportBlender([[{ rotation: [0,0,0,0] }]]));
assert.throws(() => model.exportBlender([[{ position: [0,Infinity,0] }]]));
model.addInstance(quad, { wireframe: true });
const [assets, mixed] = model.exportBlender([[{}]]);
assert.equal(assets.text.match(/bpy\.data\.meshes\.new/g).length, 1);
assert.equal(assets.text.match(/bpy\.data\.objects\.new/g).length, 2);
assert.equal(assets.text.match(/type='WIREFRAME'/g).length, 1);
assert.equal(mixed.text.match(/'shape_0_wire'/g).length, 1);
