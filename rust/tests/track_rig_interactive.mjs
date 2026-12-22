// The track test rig interactive driver replayed through Wasm from the real Chrono class. The CSV is the file that
// the native test reads. Each step is one IEEE addition and one clamp, done in the same order as in C++, so the
// tolerance is zero.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-rig-interactive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

// One call to Wasm runs one driver over its whole script: the rows of a case are consecutive.
const cases = new Map();
for (const r of rows) {
    if (!cases.has(r[0])) cases.set(r[0], []);
    cases.get(r[0]).push(r);
}
let count = 0;
for (const [index, list] of cases) {
    const [first] = list;
    const script = list.map(r => ({ action: r[3], count: r[4], arg: r[5] }));
    const result = world.trackRigInteractive(first[1], first[2], script, { compiledQuirks: true });
    assert.equal(result.length, list.length);
    list.forEach((r, i) => {
        assert.deepEqual(result[i].numbers, r.slice(6), `case ${index} row ${i}`);
        count++;
    });
}
assert.equal(cases.size, 6);
assert.equal(count, 366);
console.log(`track rig interactive: ${count} rows, largest error 0`);

// By default the info message names the active post.
{
    const [, last] = world.trackRigInteractive(3, 0, [{ action: 1 }, { action: 2, count: 300 }]);
    assert.equal(last.post, 2);
    assert.equal(last.messagePost, 2);
    assert.equal(last.displacement[2], 1);
    const [quirk] = world.trackRigInteractive(3, 0, [{ action: 1 }], { compiledQuirks: true });
    assert.equal(quirk.messagePost, 0);
}

// Rejections: no posts, a non-finite delay, step or time, an unknown action, a fractional count.
assert.throws(() => world.trackRigInteractive(0, 0, []));
assert.throws(() => world.trackRigInteractive(1, NaN, [{ action: 0 }]));
assert.throws(() => world.trackRigInteractive(1, 0, [{ action: 7, arg: Infinity }]));
assert.throws(() => world.trackRigInteractive(1, 0, [{ action: 6, arg: NaN }]));
assert.throws(() => world.trackRigInteractive(1, 0, [{ action: 9 }]));
assert.throws(() => world.trackRigInteractive(1, 0, [{ action: 2, count: 1.5 }]));
console.log("track rig interactive rejections: ok");
