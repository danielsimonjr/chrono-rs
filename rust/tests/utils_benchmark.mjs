// ChBenchmark.h through Wasm, against src/tests/rust/utils-benchmark.sh: the sums of batches, the counters of Report and the
// two loops, equal to the bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBenchmark, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("utils-benchmark.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kind = k => rows.filter(r => r[0] === k);
const KEYS = ["step", "advance", "jacobian", "lsSetup", "lsSolve", "collision", "collisionBroad", "collisionNarrow", "setup",
    "update"];
const times = kind(0).map(r => Object.fromEntries(KEYS.map((k, i) => [k, r[2 + i]])));
const names = kind(1).map(r => String.fromCharCode(...r.slice(2)));
let made = 0;
function createTest() {
    made++;
    const model = {
        steps: 0,
        executeStep() {
            if (model.steps === times.length) throw new Error("end of the model");
            model.steps++;
        },
        getTimers: () => times[model.steps - 1]
    };
    return model;
}
let compared = 0;
for (const [, id, once, skip, steps, iterations, repetitions] of kind(2)) {
    const benchmark = await createBenchmark(module, { createTest, skip: once ? 0 : skip });
    made = once ? 0 : 1;
    const reports = once ? await benchmark.simulateOnce({ skip, steps, repetitions })
        : benchmark.simulateLoop({ steps, iterations, repetitions });
    const expected = kind(3).filter(r => r[1] === id);
    assert.deepEqual(reports.map(r => Object.keys(r)), expected.map(() => names));
    assert.deepEqual(reports.map(r => Object.values(r)), expected.map(r => r.slice(5)));
    assert.deepEqual([benchmark.test().steps, made], expected.at(-1).slice(3, 5));
    assert.deepEqual(benchmark.report(), reports.at(-1));
    compared += reports.length;
}
assert.equal(compared, 6);

const benchmark = await createBenchmark(module, { createTest });
const calls = [() => {}, () => benchmark.simulate(3), () => benchmark.simulate(2), () => benchmark.updateTimers(),
    () => benchmark.resetTimers()];
for (const r of kind(4)) {
    calls[r[1]]();
    assert.equal(benchmark.test().steps, r[2]);
    assert.deepEqual(Object.values(benchmark.timers()), r.slice(3));
    assert.deepEqual(Object.keys(benchmark.timers()), KEYS);
}
// Refused calls, and a step that fails.
benchmark.simulate(1);
const before = benchmark.timers();
for (const bad of [{ step: -1 }, { step: NaN }, { other: 1 }, { update: Infinity }]) {
    assert.throws(() => benchmark.updateTimers(bad), RangeError);
}
assert.throws(() => benchmark.simulate(2 ** 24 + 1), RangeError);
assert.throws(() => benchmark.simulateLoop({ steps: 2 ** 24, iterations: 2 }), RangeError);
assert.throws(() => benchmark.simulateLoop({ steps: 0, repetitions: 2 ** 12 + 1 }), RangeError);
await assert.rejects(benchmark.reset(0.5), RangeError);
assert.deepEqual(benchmark.timers(), before);
// The largest accepted number of repetitions, for batches without a step.
assert.equal(benchmark.simulateLoop({ steps: 0, repetitions: 2 ** 12 }).length, 2 ** 12);
assert.throws(() => benchmark.simulate(40), /end of the model/);
assert.equal(benchmark.test().steps, 40);
await assert.rejects(createBenchmark(module, { createTest: () => ({}) }), RangeError);

// The step of a rigid system, measured by the wrapper.
const falling = await createBenchmark(module, {
    skip: 5,
    async createTest() {
        const system = await createSystem(module, [0, 0, -9.81]);
        system.addBody();
        return { system, executeStep: () => system.step(0.01) };
    }
});
const [report] = await falling.simulateOnce({ skip: 2, steps: 10 });
assert.ok(report.Step_Total > 0 && report.LS_Solve === 0);
assert.ok(falling.test().system.state(0).position[2] < 0);
assert.ok(benchmark.memoryBytes() < 96 * 2 ** 20);
console.log(`utils_benchmark: ${compared} reports, largest error 0`);
