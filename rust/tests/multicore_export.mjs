// Replays src/tests/rust/multicore-export.sh through exportCurrentSystem and
// printMassInverse of createMulticoreSystem and report of
// createMulticoreTimers (the native replay is multicore_export.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem, createMulticoreTimers } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("multicore-export.csv", import.meta.url), "utf8")).trimEnd().split("\n");
assert.equal(lines.length, 147);
const rows = lines.map(l => l.split(",").map(Number));
const text = kind => rows.filter(r => r[0] === kind).map(r => `${String.fromCharCode(...r.slice(1))}\n`).join("");

const material = { friction: Math.fround(.4) };
const sim = await createMulticoreSystem(wasm, {
    envelope: .005, iterations: { sliding: 20 },
    bodies: [0, 1, 2].map(k => ({
        mass: .4, inertia: [.004, .005, .006], fixed: k === 0, position: k ? [.5 * k, .25, .1496] : [0, 0, 0],
        velocity: k ? [.5, -.25 * k, 0] : [0, 0, 0],
        shapes: [k ? { type: "sphere", size: [.15], material } : { type: "box", size: [2, 2, .1], position: [0, 0, -.1], material }],
    })),
});
assert.throws(() => sim.exportCurrentSystem(), RangeError);
assert.throws(() => sim.printMassInverse(), RangeError);
for (let k = 0; k < 3; ++k) sim.step(.002);
const out = sim.exportCurrentSystem();
assert.deepEqual([out.r, out.b, out.dT, out.mInv, sim.printMassInverse()], [0, 1, 2, 3, 4].map(text));
// The sliding friction of each contact, then -1 for its two sliding rows.
const number = v => `${v.toExponential(16).replace(/e([+-])(\d)$/, "e$10$2")}\n`;
assert.equal(out.friction, (number(material.friction) + number(-1) + number(-1)).repeat(2));
// With compiledQuirks ExportCurrentSystem is refused: the compiled call
// throws std::bad_alloc (ChDataManager.cpp:85). PrintMatrix still runs.
const compiled = await createMulticoreSystem(wasm, { compiledQuirks: true, bodies: [{ shapes: [{ type: "sphere", size: [.1] }] }] });
compiled.step(.002);
assert.throws(() => compiled.exportCurrentSystem(), RangeError);
compiled.printMassInverse();

let ns = 0n;
const timers = await createMulticoreTimers(wasm, { now: () => ns });
for (const name of ["step", "advance", "collision"]) timers.addTimer(name);
assert.equal(timers.report(), text(5));
ns = 1_000_000_000n;
timers.start("step");
ns = 1_250_000_000n;
assert.equal(timers.getTime("step"), .25);
timers.stop("step");
timers.start("step");
ns = 2_250_000_000n;
timers.stop("step");
assert.deepEqual([timers.getTime("step"), timers.getRuns("step"), timers.totalTimers()], [1.25, 2, 3]);
assert.ok(timers.report().includes("Name:\tstep\t1.25\n"));
// Unknown names throw for start and stop and read as zero.
for (const call of [timers.start, timers.stop]) assert.throws(() => call("none"), RangeError);
assert.deepEqual([timers.getTime("none"), timers.getRuns("none")], [0, 0]);
// A clock that runs back is refused with the timer kept.
timers.start("advance");
ns -= 1n;
for (const call of [() => timers.stop("advance"), () => timers.getTime("advance"), () => timers.report()]) assert.throws(call, RangeError);
ns += 1n;
timers.stop("advance");
timers.addTimer("step");
assert.deepEqual([timers.getRuns("step"), timers.totalTimers()], [0, 4]);
timers.reset();
assert.deepEqual([timers.getTime("advance"), timers.getRuns("advance")], [0, 0]);
// Names of 256 bytes and 4096 timers are the most.
timers.addTimer("n".repeat(256));
assert.throws(() => timers.addTimer("n".repeat(257)), RangeError);
for (let i = 0; i < 4092; ++i) timers.addTimer(`timer ${i}`);
assert.throws(() => timers.addTimer("one more"), RangeError);
timers.addTimer("step");
await assert.rejects(createMulticoreTimers(wasm, { now: 1 }), RangeError);
const { exports: raw } = await WebAssembly.instantiate(wasm);
for (const file of [0, 5, 6]) assert.equal(raw.multicore_nsc_export(file), -1);

// PrintMatrix takes 2^20 values: 170 bodies (1020 columns), not 171.
const row = n => Array.from({ length: n }, () => ({ collide: false }));
for (const [n, ok] of [[170, true], [171, false]]) {
    const many = await createMulticoreSystem(wasm, { bodies: row(n) });
    many.step(.001);
    if (ok) assert.equal(many.printMassInverse().split("\n").length, 6 * n + 2);
    else assert.throws(() => many.printMassInverse(), RangeError);
}
// The export at the contact limit of a step: 8192 contacts.
const boxes = Array.from({ length: 2048 }, (_, i) => ({
    inertia: [.01, .01, .01], position: [(i % 64) * .5 - 16, Math.floor(i / 64) * .5 - 16, .1], shapes: [{ type: "box", size: [.1, .1, .1] }],
}));
const big = await createMulticoreSystem(wasm, { envelope: .005, bins: [64, 64, 1], iterations: { sliding: 2 },
    bodies: [{ fixed: true, shapes: [{ type: "box", size: [60, 60, .1], position: [0, 0, -.1] }] }, ...boxes] });
assert.equal(big.step(.001).contacts, 8192);
assert.equal(big.exportCurrentSystem().friction.split("\n").length, 3 * 8192 + 1);
const mib = big.memory() / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
console.log(`multicore export: ${lines.length} lines; 8192 contacts in ${mib.toFixed(1)} MiB`);
