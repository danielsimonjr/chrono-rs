import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRobotActuation } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("robot-actuation.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const [START, CYCLE, STOP] = await Promise.all(["start", "cycle", "stop"].map(n => read(`robot-actuation-${n}.txt`)));
const names = ["pose", "hold", "start", "cycle", "stop"];
// start, newline, repeat, driven, offsets, steps, [forced step, forced phase]
const CASES = [
    [true, true, false, false, [0.5, 0.75], 160], [true, true, true, false, [0.5, 0.75], 192],
    [false, true, false, false, [0.25, 0.5], 128], [false, false, false, false, [0.25, 0.5], 128],
    [false, false, true, false, [0.25, 0.5], 160], [false, true, true, false, [0.25, 0.5], 160],
    [true, false, true, false, [0.5, 0.75], 192], [true, true, true, true, [0.5, 0.75], 128],
    [true, true, true, false, [0.5, 0.75], 160, [40, 3]], [true, true, true, false, [0.5, 0.75], 160, [60, 4]],
    [false, true, true, false, [0.25, 0.5], 160, [50, 1]], [false, true, true, false, [0.25, 0.5], 160, [70, 0]],
];
const text = (s, newline) => newline ? s : s.trimEnd();

assert.equal(rows.length, CASES.reduce((n, c) => n + c[5] + 1, 0));
let index = 0, worst = 0;
for (const [c, [start, newline, repeat, driven, offsets, steps, force]] of CASES.entries()) {
    const driver = await createRobotActuation(module, {
        motors: 3, start: start ? text(START, newline) : undefined, cycle: text(CYCLE, newline), stop: STOP,
        repeat, offsets,
    });
    driver.setDrivingMode(driven);
    for (let i = 0; i <= steps; ++i) {
        const row = rows[index++];
        assert.deepEqual(row.slice(0, 2), [c, i]);
        if (force && force[0] === i) driver.setPhase(names[force[1]]);
        if (driven) driver.setActuation(row.slice(5, 8));
        const result = driver.update(row[2]);
        assert.deepEqual(result.change, row[8] < 0 ? null : { from: names[row[8]], to: names[row[9]] },
            `case ${c} step ${i}`);
        assert.equal(result.phase, names[row[10]], `case ${c} step ${i}`);
        result.actuation.forEach((value, j) => {
            worst = Math.max(worst, Math.abs(value - row[11 + j]));
            assert.ok(Math.abs(value - row[11 + j]) < 1e-11, `case ${c} step ${i} motor ${j}: ${value} vs ${row[11 + j]}`);
        });
    }
}
console.log(`robot-actuation: ${rows.length} samples, largest error ${worst}`);

const ragged = "0 1 2\n1 2\n";
await assert.rejects(createRobotActuation(module, { motors: 3, cycle: ragged }), RangeError);
await assert.rejects(createRobotActuation(module, { motors: 3, cycle: CYCLE, start: ragged }), RangeError);
await assert.rejects(createRobotActuation(module, { motors: 0, cycle: CYCLE }), RangeError);
await assert.rejects(createRobotActuation(module, { motors: 3, cycle: CYCLE, offsets: [0, 1] }), RangeError);
await assert.rejects(createRobotActuation(module, { motors: 3, cycle: CYCLE, extra: 1 }), RangeError);
const driver = await createRobotActuation(module, { motors: 3, start: START, cycle: CYCLE, stop: STOP });
assert.throws(() => driver.update(Infinity), RangeError);
assert.throws(() => driver.setActuation([1, 2]), RangeError);
assert.throws(() => driver.setPhase("walk"), RangeError);
assert.equal(driver.update(0).phase, "pose");
