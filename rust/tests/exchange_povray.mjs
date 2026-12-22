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
console.log(`exchange_povray: ${Object.keys(files).length} files equal to C++`);
