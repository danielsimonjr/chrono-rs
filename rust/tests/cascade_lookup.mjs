// ChCascadeDoc::GetNamedShape and Dump from cascade-lookup.sh through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { dumpStep, findStepShapes, parseStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const files = await Promise.all([new URL("../../data/cascade/assembly.stp", import.meta.url),
    new URL("cascade-lookup-nested.stp", import.meta.url),
    new URL("../../data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp", import.meta.url)].map(u => readFile(u, "utf8")));
// The pattern list of cascade-lookup.sh, indexed by the second column.
const PATTERNS = ["Assem1", "Assem1/body1", "Assem1/body2", "Assem1/body*", "*/*", "Assem1/body#2", "Assem1/body?#1", "A*1/*2", "Assem1/S*/body2#1", "Assem1/S*#2/body2", "Assem1/S*#2/*", "Assem1/*/*", "*/*/body1", "Assem1/#", "Assem1/body1#0", "Assem1/body1#-1", "Assem1/body1#-2", "Assem1/body1/", "/Assem1", "", "Assem1/body1/x", "Assem1/body1#1/*", "*/body3", "Assem?", "Assem1/body2#2", "Assem1/*#3", "Assem10/Assem8", "Assem10/Assem4", "Assem10/Assem1", "Assem10/Assem5", "Assem10/Assem7", "Assem10/Assem6", "Assem10/Assem9", "Assem10/Assem3", "Assem10/Assem2", "Assem10/Assem8/marker#1", "Assem10/Assem4/marker#2", "Assem10/Assem1/marker#2", "Assem10/Assem5/marker#2", "Assem10/Assem7/marker#2", "Assem10/Assem6/marker#2", "Assem10/Assem4/marker#3", "Assem10/Assem3/marker#2", "Assem10/*/marker", "Assem10/Assem?/IRB*", "*/Assem1*/*-1?", "Assem10/*/marker#3", "Assem10/Assem4#1/marker#2", "Assem10/Assem1?"];
const rows = (await readFile(new URL("cascade-lookup.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(rows.length, 2 * files.length * PATTERNS.length);
// Composed placements round differently; the compound volume carries OCCT's
// default Gauss integration error (see cascade_lookup.rs).
const PLACEMENT = 1e-15, VOLUME = 1e-12;
// The robot hierarchy is read without solid measures.
const shapes = await Promise.all(files.map((f, i) => parseStep(wasm, f, { tree: i === 2 })));
assert.ok(shapes[2].every(s => Number.isNaN(s.volume)));
await assert.rejects(parseStep(wasm, files[2]));
await assert.rejects(parseStep(wasm, files[0], { tree: true, density: 1 }));
for (const line of rows) {
    const [file, index, ...rest] = line.split(",");
    const pattern = PATTERNS[index];
    const row = rest.map(Number);
    const found = await findStepShapes(wasm, files[file], pattern, { locationToRoot: row[0] === 1, compiledQuirks: true });
    assert.equal(found.length > 0, row[1] === 1, pattern);
    assert.equal(found.length, row[14], pattern);
    const volume = found.reduce((sum, m) => sum + shapes[file][m.index].volume, 0);
    assert.ok(file === "2" || Math.abs(volume - row[15]) <= VOLUME * row[15], pattern);
    if (!found.length) continue;
    const [w, x, y, z] = found[0].rotation;
    const [a, b, c] = found[0].position;
    [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y), a, 2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x), b,
     2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y), c].forEach((v, k) => assert.ok(Math.abs(v - row[2 + k]) < PLACEMENT, pattern));
}
// Documented relative placement: body2 inside the rotated second subassembly.
const [local] = await findStepShapes(wasm, files[1], "Assem1/S*#2/body2", { locationToRoot: false });
const [first] = await findStepShapes(wasm, files[1], "Assem1/S*#1/body2", { locationToRoot: false });
assert.deepEqual([local.index, first.index], [6, 3]);
assert.ok(local.position.every((v, k) => Math.abs(v - first.position[k]) < PLACEMENT));
assert.ok(Math.abs(local.position[0] - 0.020289) < 1e-6);
let dump = "";
for (const f of files) dump += await dumpStep(wasm, f) + "roots 10\n";
assert.equal((await findStepShapes(wasm, files[2], "Assem10/Assem4/marker#3"))[0].index, 8);
assert.equal(dump, await readFile(new URL("cascade-lookup-dump.txt", import.meta.url), "utf8"));
for (const bad of ["*".repeat(200), "a\0", "a#2147483648", 7]) {
    await assert.rejects(findStepShapes(wasm, files[0], bad));
}
await assert.rejects(findStepShapes(wasm, files[0], "*", { locationToRoot: 1 }));
await assert.rejects(dumpStep(wasm, "ISO-10303-21;"));
console.log("cascade lookup ok:", rows.length, "rows");
