import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createFilter, createMotionFilter, createRunningAverage, createSeatLogger, createShockLogger,
    movingAverage, weightVertical,
} from "../web/chrono.mjs";

// Replay of the table that ChFilters.h produced. Tolerance: 1e-11 absolute.
const TOLERANCE = 1e-11;
const STEP = 0.002;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("control-filters.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 15094);

let worst = 0;
const compare = (kind, i, what, value, reference) => {
    const error = Math.abs(value - reference);
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `kind ${kind} index ${i} ${what}: ${value} vs ${reference}`);
};

const scalar = {
    1: ["integral", { step: STEP, ti: 1.7 }],
    2: ["derivative", { step: STEP, td: 0.3 }],
    3: ["pt1", { step: STEP, t1: 0.05, gain: 2 }],
    4: ["pd1", { step: STEP, td1: 0.2, gain: 1.5 }],
    5: ["pdt1", { step: STEP, td1: 0.3, t1: 0.15, kp: 0.4 }],
    30: ["transition", { step: STEP, f4: 2.0, q4: 0.63 }],
    31: ["transitionF3", { step: STEP, f3: 1.5, f4: 2.5, q4: 0.7 }],
    32: ["upwardStep", { step: STEP, f5: 2.37, f6: 3.35, q5: 0.91, q6: 0.91 }],
    33: ["wk", { step: STEP }],
    34: ["wd", { step: STEP }],
    35: ["wf", { step: STEP }],
    36: ["absorbedPower", { step: STEP }],
    37: ["shockHorizontal", {}],
};
for (let poles = 1; poles <= 6; ++poles) {
    scalar[10 + poles] = ["lowpass", { step: STEP, poles, fc: 12 }];
    scalar[20 + poles] = ["highpass", { step: STEP, poles, fc: 12 }];
}

let filter = null;
let average = await createRunningAverage(module, 5);
const second = await createMotionFilter(module, { order: 2, vmax: 2, amax: 4, step: STEP });
const third = await createMotionFilter(module, { order: 3, vmax: 2, amax: 4, jmax: 20, step: STEP });
const seat = await createSeatLogger(module, 0.001);
const shock = await createShockLogger(module, 0.002);
let series = [];
let references = [];
const counts = {};
for (const row of rows) {
    assert.equal(row.length, 12);
    const [kind, i] = row;
    const u = row.slice(2, 6);
    const y = row.slice(6, 12);
    counts[kind] = (counts[kind] ?? 0) + 1;
    if (scalar[kind]) {
        if (i === 0) filter = await createFilter(module, ...scalar[kind]);
        if (i === 150) filter.reset();
        compare(kind, i, "output", filter.filter(u[0]), y[0]);
    } else if (kind === 40) {
        if (i === 40) average.reset();
        const mean = average.add(u[0]);
        if (!(i >= 40 && i < 44)) {
            compare(kind, i, "mean", mean, y[0]);
            if (i >= 4) compare(kind, i, "std", average.stdDev(), y[1]);
        }
    } else if (kind === 41) {
        series.push(u[0]);
        references.push(y[0]);
        if (series.length === 50) {
            const out = await movingAverage(module, series, u[1]);
            out.forEach((value, k) => compare(kind, k, "average", value, references[k]));
            series = [];
            references = [];
        }
    } else if (kind === 50) {
        const s = second.filter(u[0], u[1]);
        [s.position, s.velocity, s.acceleration].forEach((v, k) => compare(kind, i, `state ${k}`, v, y[k]));
    } else if (kind === 51) {
        const s = third.filter(u[0], u[1], u[2]);
        [s.position, s.velocity, s.acceleration, s.jerk].forEach((v, k) => compare(kind, i, `state ${k}`, v, y[k]));
    } else if (kind === 60) {
        series.push(u[0]);
        references.push(y[0]);
        if (series.length === 300) {
            const out = await weightVertical(module, series);
            out.forEach((value, k) => compare(kind, k, "weighted", value, references[k]));
            series = [];
            references = [];
        }
    } else if (kind === 70) {
        seat.add(u[0], [u[1], u[2], u[3]]);
        if ((i + 1) % 100 === 0) {
            const m = seat.metrics();
            [...m.inputRms, ...m.weightedRms].forEach((v, k) => compare(kind, i, `metric ${k}`, v, y[k]));
        }
    } else if (kind === 71) {
        const m = seat.metrics();
        [m.combinedRms, m.crestFactor, m.vdv, m.meanSpeed, m.severity, m.absorbedPower]
            .forEach((v, k) => compare(kind, i, `metric ${k + 6}`, v, y[k]));
    } else if (kind === 80) {
        shock.add([u[0], u[1], u[2]]);
    } else if (kind === 81) {
        compare(kind, i, "Se", shock.se(), y[0]);
        compare(kind, i, "legacy Az", shock.legacyAz(), y[1]);
    } else {
        assert.fail(`unknown kind ${kind}`);
    }
}
console.log(`${rows.length} rows; largest error ${worst.toExponential(3)}`);

// Rejected input leaves the filters usable.
await assert.rejects(createFilter(module, "integral", { step: NaN, ti: 1 }), RangeError);
await assert.rejects(createFilter(module, "lowpass", { step: 0.001, poles: 2.5, fc: 5 }), RangeError);
await assert.rejects(createFilter(module, "unknown", { step: 0.001 }), RangeError);
await assert.rejects(createFilter(module, "pt1", { step: 0.001, extra: 1 }), RangeError);
await assert.rejects(createRunningAverage(module, 0), RangeError);
await assert.rejects(createMotionFilter(module, { order: 4, vmax: 1, amax: 1, step: 0.01 }), RangeError);
await assert.rejects(createMotionFilter(module, { order: 3, vmax: 1, amax: 1, jmax: 0, step: 0.01 }), RangeError);
await assert.rejects(createShockLogger(module, Infinity), RangeError);
await assert.rejects(weightVertical(module, []), RangeError);
const lowpass = await createFilter(module, "lowpass", { step: 0.001, poles: 3, fc: 5 });
const first = lowpass.filter(1);
assert.throws(() => lowpass.filter(Infinity), RangeError);
lowpass.reset();
assert.equal(lowpass.filter(1), first);
