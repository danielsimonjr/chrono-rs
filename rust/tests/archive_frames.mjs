import assert from "node:assert/strict";
import {readFile, writeFile} from "node:fs/promises";
import {loadFrameArchive, writeFrameArchive} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const names = ["links","anchors"];
const text = await readFile(new URL("archive-frames.json",import.meta.url),"utf8");
const groups = await loadFrameArchive(source, text, names);
const json = await writeFrameArchive(source,groups);
if (process.argv[3]) await writeFile(process.argv[3], json);
assert.deepEqual(JSON.parse(json),JSON.parse(text));
const copy = await loadFrameArchive(source,json,names);
assert.deepEqual(copy,groups);
const [links,anchors] = copy.map(group => group.frames);
assert.equal(links[1],anchors[4]);
assert.equal(links[5],anchors[0]);
assert.notEqual(links[1],links[5]);
assert.deepEqual(links[1],links[5]);
const rows = (await readFile(new URL("archive-frames.csv",import.meta.url),"utf8")).trim().split("\n");
for (let i=0; i<2; i++) {
    if (i) {
        anchors[4].position = [8,9,10];
        links[2].velocity = [0.25,-0.25,0.75];
    }
    const ids = new Map();
    for (const [g, {frames}] of copy.entries()) {
        for (const [j, f] of frames.entries()) {
            if (f && !ids.has(f)) ids.set(f,ids.size+1);
            const fields = f ? [...f.position, ...f.rotation, ...f.velocity, ...f.rotationDt,
                ...f.acceleration,...f.rotationDt2] : Array(21).fill(0);
            assert.deepEqual([i,g,j,ids.get(f) ?? 0,...fields],rows.shift().split(",").map(Number));
        }
    }
}
assert.equal(rows.length,0);
const other = [{name:"空",frames:[]},{name:"nullable",frames:[null,null]}];
assert.deepEqual(await loadFrameArchive(source,await writeFrameArchive(source,other),
    other.map(o => o.name)),other);
for (const invalid of [["anchors","links"], ["links"], ["links","links"], []]) {
    await assert.rejects(loadFrameArchive(source,text,invalid), RangeError);
}
const corrupt = JSON.parse(json);
corrupt.links[3]._reference_ID = 999;
await assert.rejects(loadFrameArchive(source,JSON.stringify(corrupt),names),RangeError);
corrupt.links[3] = corrupt.links[1];
await assert.rejects(loadFrameArchive(source,JSON.stringify(corrupt),names),RangeError);
anchors[0].rotation = [0,0,0,0];
await assert.rejects(writeFrameArchive(source,copy),RangeError);
