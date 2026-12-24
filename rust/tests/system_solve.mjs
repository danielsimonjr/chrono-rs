import { setup } from "./common/free_bodies.mjs";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("system-solve.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 40);
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 2e-13, v + " vs " + expected[i]));
}
const sys = await createSystem(module);
for (const row of rows) {
    assert.equal(row.length, 119);
    const [model, stage, flag, time, dt, factor, postTime] = row;
    if (!stage) setup(sys, model);
    const scatter = Boolean(flag);
    const before = sys.checkpoint();
    const x = row.slice(7, 21), v = row.slice(21, 33), y = row.slice(7, 33);
    const a = sys.stateSolveA(x, v, time, dt, scatter);
    const dydt = sys.stateSolve(y, time, dt, scatter);
    const correction = sys.stateSolveCorrection(row.slice(33, 45), factor);
    near(correction, row.slice(45, 57));
    near(a, row.slice(57, 69));
    near(dydt, row.slice(69, 93));
    near(sys.stateGatherPacked().y, row.slice(93));
    assert.equal(sys.time, postTime);
    near(dydt.slice(0, 12), v);
    if (!scatter) assert.deepEqual(sys.checkpoint(), before);
    const zero = new Float64Array(12);
    near(sys.loadResidualF(sys.loadResidualMv(zero, a, 1), -1), zero);
    near(sys.loadResidualMv(zero, correction, factor), row.slice(33, 45));
}
setup(sys, 0, [Number.MAX_VALUE, 0, 0]);
const y = sys.stateGatherPacked().y;
y[0] = 7;
const before = sys.checkpoint();
assert.throws(() => sys.stateSolve(y, 1, .1, true), RangeError);
assert.deepEqual(sys.checkpoint(), before);
setup(sys, 0);
const clean = sys.checkpoint();
for (const invalid of [
    () => sys.stateSolve(y.slice(1), 1, .1, true),
    () => sys.stateSolve(y, 1, NaN, true),
    () => sys.stateSolve(y, 1, .1, 1),
    ...[0, -1, NaN, Number.MAX_VALUE].map(f => () => sys.stateSolveCorrection(new Float64Array(12), f)),
]) {
    assert.throws(invalid, RangeError);
    assert.deepEqual(sys.checkpoint(), clean);
}
sys.addDistance(0, 2, 2.5, "max");
assert.throws(() => sys.stateSolve(y, 1, .1, true), RangeError);
assert.equal(sys.time, 0);
sys.reset();
near(sys.stateSolve([], 1, .01, true), []);
assert.equal(sys.time, 1);
