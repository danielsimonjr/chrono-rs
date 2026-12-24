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

tick = 104100;
const r = await createProfiler(source, () => tick);
assert.equal(r.dump(), "");
tick = 104120;
r.sample("Step", () => {
    tick = 104140;
    r.sample("Contact", () => { tick = 104210; });
    tick = 104270;
    r.sample("Solver", () => {
        tick = 104300;
        r.sample("Solver", () => {
            tick = 104320;
            r.sample("Jacobian", () => { tick = 104395; });
            tick = 104410;
        });
        tick = 104520;
    });
    tick = 104620;
});
tick = 104670;
assert.equal(r.sample("Export", () => { tick = 104810; return 42; }), 42);
r.incrementFrame();
r.incrementFrame();
tick = 105100;
const c = r.cursor(), independent = r.cursor();
const commands = [c.state, c.first, c.next, c.enterChild, c.enterParent];
const cursorRows = await readFile(new URL("profile-cursor.csv", import.meta.url), "utf8");
for (const line of cursorRows.trim().split("\n")) {
    const [op, arg, root, done, parentID, calls, ms, id, count, total] = line.split(",").map(Number);
    const {parent, current} = commands[op](arg);
    assert.equal(parent.depth === 0, Boolean(root));
    assert.equal(current === null, Boolean(done));
    assert.deepEqual([parent.name, parent.calls, parent.milliseconds], [names[parentID], calls, ms]);
    if (current) assert.deepEqual(current,
        {name: names[id], depth: parent.depth + 1, calls: count, milliseconds: total});
}
assert.equal(independent.state().current.name, "Export");
assert.throws(() => c.enterChild(-1));
assert.throws(() => c.dump(4097));
let report = r.dump() + c.dump(2);
tick = 105110;
r.reset();
tick = 105150;
r.sample("Export", () => { tick = 105210; });
report += r.dump();
assert.equal(report, await readFile(new URL("profile-report.txt", import.meta.url), "utf8"));
assert.throws(() => c.next());
assert.throws(() => r.sample("Trial", () => { throw new Error("early exit"); }), /early exit/);
r.clearNodes();
assert.equal(r.dump(), "");
