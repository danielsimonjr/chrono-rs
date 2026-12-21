import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createProfiler} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let tick = 100;
const p = await createProfiler(source,() => tick);
const names = ["Root","Step","Contact","Solver","Jacobian","Export"];
const rows = [];
function snapshot(phase,t) {
    tick = t;
    const {elapsedMs,frames,entries} = p.snapshot();
    for (const {name,depth,calls,milliseconds} of entries) {
        rows.push([phase,depth,names.indexOf(name),calls,milliseconds,frames,elapsedMs]);
    }
}
function start(id,t) { tick = t; p.start(names[id]); }
function end(t) { tick = t; p.stop(); }
snapshot(0,100);
start(1,110); start(2,135); end(196);
start(3,200); start(3,220); start(4,230); end(245); end(250);
snapshot(1,255);
end(271); end(300); p.incrementFrame();
start(5,320); end(347);
snapshot(2,360);
start(1,400); start(3,425); end(500); start(4,510); end(515); end(550);
p.incrementFrame();
snapshot(3,590);
tick = 600;
p.reset();
snapshot(4,605);
start(1,611); start(2,634); end(103040); end(103550);
p.incrementFrame();
snapshot(5,103802);
p.clearNodes();
snapshot(6,103912);
const expected = (await readFile(new URL("profile.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.deepEqual(rows,expected);
assert.throws(() => p.stop());
assert.throws(() => p.start(""));
p.start("Piston α");
assert.throws(() => p.reset());
assert.throws(() => p.clearNodes());
assert.throws(() => end(1));
end(104912);
assert.equal(p.snapshot().entries[1].name,"Piston α");
assert.equal(p.snapshot().entries[1].milliseconds,1);
const isolated = await createProfiler(source);
assert.equal(isolated.snapshot().entries.length,1);
console.log("Matched 34 Chrono profile entries across seven snapshots");
