import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createTriangleSoup } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const archive = await readFile(new URL("triangle-soup.json", import.meta.url), "utf8");
const rows = (await readFile(new URL("triangle-soup.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const obj = `v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
v .125 .25 .75
g panel
f 1 2 3 4
g side
f -1 -3 -2`;
const stl = new Uint8Array(184);
const data = new DataView(stl.buffer);
data.setUint32(80, 2, true);
for (const [i, corners] of [[0,0,0, 2,0,0, 0,1,0], [2,0,0, 0,1,0, 0,0,-0.5]].entries()) {
    [0,0,1, ...corners].forEach((x,j) => data.setFloat32(84 + 50*i + 4*j, x, true));
}
function check(step, soup) {
    const b = soup.bounds();
    const bounds = b ? [...b.min, ...b.max] : [];
    assert.deepEqual([step, soup.count, ...soup.triangles(), ...bounds], rows[step]);
    for (let i = 0; i < soup.count; i++) {
        assert.deepEqual([...soup.triangle(i)], rows[step].slice(2 + 9*i, 11 + 9*i));
    }
}
assert.equal(rows.length, 10);
const soup = await createTriangleSoup(source);
soup.loadObj(obj);
check(0, soup);
const other = await createTriangleSoup(source);
other.loadStl(stl);
check(1, other);
soup.addTriangle([3,0,0, 2,1,0, 1,0,1]);
soup.addTriangle(soup.triangle(0));
check(2, soup);
soup.loadStl(stl);
check(3, soup);
soup.loadObj(obj);
check(4, soup);
soup.transform([0.25,-0.5,1], [0,-2,0.5, 1,0,0, 0,0.25,-0.5]);
check(5, soup);
const copy = await soup.clone();
soup.clear();
check(6, soup);
assert.throws(() => soup.indexed());
soup.loadArchive(soup.toArchive());
check(7, copy);
const encoded = copy.toArchive();
assert.deepEqual(JSON.parse(encoded), JSON.parse(archive));
if (process.argv[3]) await writeFile(process.argv[3], encoded);
soup.loadArchive(archive);
check(8, soup);
const {positions, indices} = soup.indexed();
assert.equal(positions.length, 21);
assert.deepEqual([...indices].flatMap(i => [...positions.slice(i*3, i*3+3)]), [...soup.triangles()]);

assert.throws(() => soup.triangle(-1));
assert.throws(() => soup.triangle(soup.count));
assert.throws(() => soup.loadObj("f 1 2 3"));
assert.throws(() => soup.loadStl(stl.slice(0,-1)));
assert.throws(() => soup.loadArchive(archive.replace("TRIANGLEMESH_SOUP","SPHERE")));
assert.throws(() => soup.loadArchive(archive.replace("_version_ChTriangle\"", "wrong\"")));
assert.throws(() => soup.addTriangle(Array(9).fill(Infinity)));
assert.throws(() => soup.transform([0,0,0], Array(9).fill(Number.MAX_VALUE)));
check(8, soup);
const changed = soup.triangle(2);
changed.set([4,-3,1]);
assert.throws(() => soup.setTriangle(5, changed));
soup.setTriangle(2, changed);
check(9, soup);
soup.transform([0,0,0], Array(9).fill(0));
assert.deepEqual([...soup.triangles()], Array(45).fill(0));
assert.throws(() => soup.indexed());
stl.fill(0, 96, 132);
soup.loadStl(stl);
assert.deepEqual([...soup.triangle(0)], Array(9).fill(0));
assert.throws(() => soup.indexed());
await assert.rejects(createTriangleSoup(source, [1,2,3]));
console.log("Triangle soup matches ten Chrono states and version-0 JSON.");
