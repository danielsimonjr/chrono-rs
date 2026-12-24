// Compare the Wasm ChPovRay files with the C++ files, from the same 17-digit scene program.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { writePovRay } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const program = await fixture("exchange-povray-program.csv");
const files = await writePovRay(module, program);
const expected = await fixture("exchange-povray-files.txt");
assert.equal(Object.entries(files).map(([name, text]) => `// file: ${name}\n${text}`).join(""), expected);
assert.deepEqual(Object.keys(files), ["render_frames.pov", "render_frames.pov.ini", "render_frames.pov.assets",
    "output/state00000.pov", "output/state00000.dat", "output/state00000.contacts",
    "output/state00001.pov", "output/state00001.dat", "output/state00001.contacts"]);
// Without the compiled quirks the template is copied as it is.
const plain = await writePovRay(module, program.replace("set,quirks,1", "set,quirks,0"));
assert.ok(plain["render_frames.pov"].startsWith("// Header comment\n#version 3.7;\n"));
for (const bad of ["bogus\n", "", "items\nitem,1,body,1,0,0\n"]) {
    await assert.rejects(() => writePovRay(module, bad));
}
// ChPovRay names, base path, start frame, wireframe meshes and settings (exchange-povray-names.sh).
const namesPrograms = (await fixture("exchange-povray-names-program.csv")).split("end\n");
const namesFiles = (await fixture("exchange-povray-names-files.txt")).split("// end\n");
for (const [i, p] of namesPrograms.entries()) {
    const out = await writePovRay(module, p);
    const [body, get] = namesFiles[i].split("// get\n");
    assert.equal(Object.entries(out).map(([name, text]) => `// file: ${name}\n${text}`).join(""), body);
    assert.ok(get.includes(`wireframe,${out.settings.wireframeThickness === 0.025 ? "0.025000000000000001" : "0.001"}\n`));
}
const named = await writePovRay(module, namesPrograms[0]);
assert.deepEqual(named.settings, { basePath: "base/dir", scriptFile: "scene.pov", pictureFile: "shot", dataFile: "data",
    wireframeThickness: 0.025, customScript: "// script text", customData: "// data text\n#declare q = 1;", frameNumber: 10 });
assert.ok(named["base/dir//scene.pov.assets"].includes(" cylinder {<2.5,0.5,1>,<2.5,0.5,1>,0.0125\n no_shadow }"));
assert.ok("base/dir/output/data00007.pov" in named && "base/dir//output/data00009.pov" in named);
const defaults = await writePovRay(module, namesPrograms[1]);
assert.equal(defaults.settings.pictureFile, "picture");
assert.equal((await writePovRay(module, "get")).settings.pictureFile, "pic");
assert.equal((await writePovRay(module, "set,frame,3\nget")).settings.frameNumber, 3);
assert.equal((await writePovRay(module, "set,wireframe,0.5\nget")).settings.wireframeThickness, 0.5);
const plainNames = await writePovRay(module, namesPrograms[0].replace("set,quirks,1", "set,quirks,0"));
assert.ok("base/dir/scene.pov" in plainNames && "base/dir/output/data00009.pov" in plainNames);
for (const bad of ["set,wireframe,nan", "set,frame,-1", "set,base_path,a\0b"]) {
    await assert.rejects(() => writePovRay(module, bad));
}
console.log(`exchange_povray: ${Object.keys(files).length} files equal to C++`);
