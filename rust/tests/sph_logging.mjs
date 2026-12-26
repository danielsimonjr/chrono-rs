// Run from the repository root after building the Wasm module. Replays sph-logging.csv (the unchanged SphUtilsLogging.cuh)
// through createSphLogger, as sph_logging.rs: texts and numbers are equal bit for bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphLogger } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("sph-logging.csv", import.meta.url), "utf8")).trimEnd().split("\n").map(l => l.split(",").map(Number));
const text = codes => new TextDecoder().decode(Uint8Array.from(codes));
const names = rows.filter(r => r[0] === 0).map(r => text(r.slice(2)));
const compiled = await createSphLogger(source, { compiledQuirks: true });
const { counts, quantities } = compiled;
const loggers = [counts, quantities];
let step = "", extra = "", asked = [], checks = 0;
for (const [tag, ...v] of rows) {
    checks++;
    if (tag === 1) {
        const [id, what, name, value] = v;
        const log = loggers[id];
        [() => log.add(names[name], value), () => log.increment(names[name], value), () => log.set(names[name], value),
            () => log.increment(names[name]), () => log.enable(value !== 0), () => log.clear()][what]();
    } else if (tag === 2) {
        const [min, max, avg, total, callCount, lastValue] = v.slice(2);
        assert.deepEqual(loggers[v[0]].stats(names[v[1]]), { min, max, avg, total, callCount, ...(v[0] === 1 && { lastValue }) });
    } else if (tag === 3) assert.equal(v[0] === 2 ? compiled.allStatsText() : loggers[Math.min(v[0], 1)].statsText(), text(v.slice(1)));
    else if (tag === 4 || tag === 5) assert.equal(loggers[v[0]].statsJson(v[1] ? extra : "") + (tag === 4 ? "\n" : ""), text(v.slice(2)));
    else if (tag === 6) extra = text(v);
    else if (tag === 7) asked = v.map(i => names[i]);
    else if (tag === 8) assert.equal(quantities.valuesText(asked), text(v));
    else if (tag === 9) {
        assert.equal(quantities.valuesText(["time_step", "min_courant_viscous_time_step", "min_acceleration_time_step"]), text(v));
    } else if (tag === 10) {
        const end = v.indexOf(-1);
        assert.throws(() => quantities.valuesText(v.slice(0, end).map(i => names[i])), e => `${e.message}\n` === text(v.slice(end + 1)));
    } else if (tag === 12) {
        const a = v.slice(1), solve = i => ({ seconds: a[i], residual: a[i + 1], iterations: a[i + 2] });
        step = compiled.stepText({ portion: a.slice(0, 4), predictor: solve(4), pressure: solve(7), converged: a[10] === 1, meanRhs: a[11], meanAfter: a[12],
            meanPressure: a[13], updateSeconds: a[14], densityError: a[15], reynolds: a[16] });
    } else if (tag === 13) assert.equal(step, text(v.slice(1)));
    else if (tag === 11) assert.equal(loggers[v[0]].enabled(), v[1] === 1);
}
assert.equal(checks, 232);

// The documented behaviour: SetValue overwrites and a name is escaped.
const log = await createSphLogger(source);
log.quantities.set("a\"b", 4.5);
log.quantities.set("a\"b", 6.5);
assert.deepEqual(log.quantities.stats("a\"b"), { min: 6.5, max: 6.5, avg: 6.5, total: 6.5, callCount: 1, lastValue: 6.5 });
assert.deepEqual(JSON.parse(log.quantities.statsJson('"steps": 3')).quantities["a\"b"], { calls: 1, min: 6.5, max: 6.5, avg: 6.5, total: 6.5, last: 6.5 });

// Refusals leave the loggers unchanged.
log.counts.add("n", 2 ** 53 - 1);
const before = log.allStatsText();
for (const bad of [NaN, 0.5, Infinity, 2 ** 53, "1"]) assert.throws(() => log.counts.add("n", bad), RangeError);
for (const bad of [NaN, Infinity, "1"]) assert.throws(() => log.quantities.set("a\"b", bad), RangeError);
assert.throws(() => log.counts.add("n".repeat(257), 1), RangeError);
assert.throws(() => log.counts.statsJson("x".repeat(2 ** 20 + 1)), RangeError);
assert.throws(() => log.quantities.valuesText(Array(1025).fill("a\"b")), RangeError);
assert.equal(log.allStatsText(), before);

// The largest logs and the largest text keep the memory below 96 MiB.
log.quantities.clear();
log.counts.clear();
for (let i = 0; i < 2 ** 20; i++) { log.quantities.add("x", -1.23456e-105); log.counts.add("n", i); }
assert.throws(() => log.quantities.add("x", 1), RangeError);
assert.throws(() => log.counts.add("n", 1), RangeError);
assert.equal(log.quantities.stats("x").callCount, 2 ** 20);
assert.throws(() => log.quantities.valuesText(["x"]), /too large/);
const { memoryBytes } = log;
assert.ok(memoryBytes() < 96 * 2 ** 20, `${memoryBytes()} bytes`);
console.log(`${checks} rows, ${memoryBytes() / 2 ** 20} MiB`);
