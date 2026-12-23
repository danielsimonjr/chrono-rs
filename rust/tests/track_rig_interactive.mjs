// The track test rig interactive driver replayed through Wasm from the real Chrono class. The CSV is the file that
// the native test reads. Each step is one IEEE addition and one clamp, done in the same order as in C++, so the
// tolerance is zero.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the instance, to call the raw export and read the memory size.
let instance;
const instantiate = WebAssembly.instantiate.bind(WebAssembly);
WebAssembly.instantiate = async (...a) => {
    const r = await instantiate(...a);
    instance = r instanceof WebAssembly.Instance ? r : r.instance;
    return r;
};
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

// Hostile sizes: the output of one call and the repeat count of a script are bounded, so a short input can neither
// fill the memory nor hang the call.
{
    const ex = instance.exports;
    const raw = numbers => {
        const offset = ex.mesh_values(numbers.length) >>> 0;
        new Float64Array(ex.memory.buffer, offset, numbers.length).set(numbers);
        const before = ex.memory.buffer.byteLength;
        const n = ex.track_rig_interactive();
        return { n, grown: ex.memory.buffer.byteLength - before };
    };
    const MiB = 2 ** 20;
    let r = raw([1e6, 0, 0, ...Array.from({ length: 12 }, () => [4, 1, 0]).flat()]);
    assert.ok(r.n === 0 && r.grown < 64 * MiB, `wide output: ${r.n} numbers, ${r.grown / MiB} MiB`);
    // The repeat counts of one call add up to at most 2^24: 16 runs of 10^6 and one of 777,216 are run (17 rows of
    // 9 numbers), one repeat more is refused, and so is a script of 2000 runs of 10^6.
    const script = last => [1, 0, 0, ...Array.from({ length: 16 }, () => [4, 1e6, 0]).flat(), 4, last, 0];
    assert.equal(16e6 + 777216, 2 ** 24);
    r = raw(script(777216));
    assert.equal(r.n, 17 * 9, "largest script");
    r = raw(script(777217));
    assert.equal(r.n, 0, "one repeat above the limit");
    r = raw([1, 0, 0, ...Array.from({ length: 2000 }, () => [4, 1e6, 0]).flat()]);
    assert.equal(r.n, 0, "long script");
    console.log("track rig interactive hostile sizes: ok");
}
