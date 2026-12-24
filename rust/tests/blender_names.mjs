// ChBlender file names against the compiled class (blender-names.sh) through Wasm:
// postProcessNames for SetBasePath, SetOutputScriptFile, SetPictureFilebase and
// SetFramenumber, and the cogs option of exportBlender (SetShowCOGs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel, postProcessNames } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("blender-names.csv", import.meta.url), "utf8")).trimEnd().split("\n")
    .map(line => line.split(","));
const expected = scene => rows.filter(r => r[0] === scene).map(([, kind, hex]) => {
    const text = Buffer.from(hex, "hex").toString("utf8");
    return kind === "0" ? ["script", text] : kind === "1" ? ["render", text.split("'")[1]] : ["data", text];
});
const scene0 = "class,blender\nset,quirks,1\nset,base_path,base/dir\nset,script_file,scene\n" +
    "set,picture_file,shot\nset,frame,3\ndir,/work\nscript\ndata\ndata\nscript\ndata\n";
assert.deepEqual(await postProcessNames(source, scene0), expected("0"));
assert.deepEqual(await postProcessNames(source, "class,blender\nset,quirks,1\ndir,/work\nscript\ndata\n"), expected("1"));
const plain = await postProcessNames(source, scene0.replace("set,quirks,1", "set,quirks,0"));
assert.ok(plain.every(([, path]) => !path.includes("//")));
assert.deepEqual(await postProcessNames(source, "class,blender\nscript\n"),
    [["script", "exported.assets.py"], ["render", "anim/pic_######"], ["data", "output/state00000.py"]]);
for (const bad of ["bogus", "set,frame,-1", "script\nclass,blender", "x".repeat((1 << 20) + 1)]) {
    await assert.rejects(() => postProcessNames(source, bad));
}

// SetShowCOGs is stored, as in the compiled class, and changes no file.
const cogs = rows.filter(r => r[0] === "3").map(r => [r[1] === "1", Number(r[2])]);
assert.deepEqual(cogs, [[true, 0.1], [false, 0.1]]);
assert.equal(rows.find(r => r[0] === "4")[1], "1");
const model = await createVisualModel(source);
const mat = model.addMaterial();
const mesh = model.addMesh({ positions: [-1,-1,0, 1,-1,0, 1,1,0], indices: [0,1,2] }, mat);
model.addInstance(mesh, {});
const frames = [[{}]];
const camera = { position: [0, 0, 4], aim: [0, 0, 0], angleDeg: 50 };
const off = model.exportBlender(frames, { scene: { cameras: [camera] } });
const on = model.exportBlender(frames, { scene: { cameras: [camera], cogs: { show: true, size: 0.1 } } });
assert.deepEqual(on, off);
for (const bad of [{ show: true, size: -1 }, { show: 1, size: 0.1 }, { show: true, size: NaN }, { size: 0.1 }]) {
    assert.throws(() => model.exportBlender(frames, { scene: { cameras: [camera], cogs: bad } }));
}
console.log(`blender_names: ${rows.length} rows equal to C++`);
