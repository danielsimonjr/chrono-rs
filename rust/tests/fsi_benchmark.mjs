// Run from the repository root after building the Wasm module. Replays fsi-benchmark.csv (the real ChFsiBenchmarkTest and
// ChFsiBenchmarkFixture on the real ChFsiSystem with a scripted clock) through the benchmark of createFsiSpringCoupling.
// Tolerance, declared before the comparison: 1e-12 s for a step and 1e-11 s for a sum. The module gets the clock in ms and
// keeps whole ns, so the clock here stays on whole ns with a rounding of its double far below that.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFsiSpringCoupling } from "../web/chrono.mjs";
import { rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const all = parse(await readFile(new URL("fsi-benchmark.csv", import.meta.url), "utf8"));
const of = (tag, id) => all.filter(r => r[0] === tag && r[1] === id).map(r => r.slice(2));
let worst = 0;
const near = (a, b, tolerance, what) => {
    worst = Math.max(worst, Math.abs(a - b));
    assert.ok(Math.abs(a - b) < tolerance, `${what}: ${a} ${b}`);
};
const model = () => createFsiSpringCoupling(module, { scheme: "sequential", stepCfd: 1e-3, k: 0, c: 0, ma: 0, kr: 0, mr: 0,
    axis: [1, 0, 0], bodies: [{ mass: 1, inertia: [1, 1, 1], pos: [0, 0, 0], rot: [1, 0, 0, 0], anchor: [0, 0, 0] }] });

for (const id of [0, 1, 2]) for (const compiledQuirks of [true, false]) {
    const steps = of(1, id), batches = of(2, id), run = await model();
    // The clock is read at the start of a step and after the states, the fluid, the forces and the multibody step.
    let ns = 1e6, calls = 0, pending = [];
    run.setClock(() => { const now = ns; if (pending.length) ns += pending.shift(); return now / 1e6; });
    const executeStep = () => {
        const r = steps[calls];
        pending = r.slice(1, 5);
        run.step(1e-3);
        const t = run.timers();
        [t.step, t.cfd, t.mbd, t.fsi].forEach((x, i) => near(x, r[5 + i], 1e-12, `case ${id} step ${calls}`));
        calls++;
    };
    const hot = batches.find(r => r[0] === -1)?.[1] ?? 0;
    const bench = run.benchmark({ executeStep, skipSteps: hot, compiledQuirks });
    for (const [batch, last, step, cfd, mbs] of batches.filter(r => r[0] >= 0)) {
        const first = calls, t = bench.simulate(last - first);
        assert.equal(calls, last);
        // Documented: the sum of GetTimerStep of the coupling over the batch.
        const sum = steps.slice(first, last).reduce((s, r) => s + r[5], 0);
        near(t.step, compiledQuirks ? step : sum, 1e-11, `case ${id} batch ${batch}`);
        near(t.cfd, cfd, 1e-11, `case ${id} batch ${batch}`);
        near(t.mbs, mbs, 1e-11, `case ${id} batch ${batch}`);
    }
    const [report] = of(3, id), got = bench.report();
    if (compiledQuirks) near(got.Step_Total, report[0], 1e-8, "Step_Total");
    near(got.CFD_Total, report[1], 1e-8, "CFD_Total");
    near(got.MBS_Total, report[2], 1e-8, "MBS_Total");
    for (const n of [-1, 0.5, 2 ** 20 + 1]) assert.throws(() => bench.simulate(n));
    assert.deepEqual(bench.report(), got);
}
const run = await model();
assert.throws(() => run.benchmark({ executeStep: () => run.step(1e-3) }), "without a clock");
run.setClock(() => performance.now());
assert.throws(() => run.benchmark({}));
assert.throws(() => run.benchmark({ executeStep: () => {}, skipSteps: -1 }));
// A failed step ends the batch.
assert.throws(() => run.benchmark({ executeStep: () => run.step(-1) }).simulate(1));
const live = run.benchmark({ executeStep: () => run.step(1e-3), skipSteps: 2 }).simulate(5);
assert.ok(live.step >= live.cfd && live.step >= live.mbs && Math.abs(run.state().time - 7e-3) < 1e-15);
console.log(`fsi_benchmark: 3 cases, largest difference ${worst}`);
