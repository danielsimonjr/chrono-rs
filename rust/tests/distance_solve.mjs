import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { setup, near } from "./common/distance_constraints.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("distance-solve.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 72);
const names = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];
const sys = await createSystem(module);
const zero = new Float64Array(12), empty = new Float64Array(3);
function equilibrium(dv, multipliers, factor, rhs, qc) {
    const inertia = sys.loadResidualMv(zero, dv, factor);
    near(sys.loadResidualCqL(inertia, multipliers, -1), rhs, 2e-13);
    if (qc) near(sys.loadConstraintCqv(qc, dv, 1), empty, 5e-11);
}
let solves = 0, peak = 0;
for (const row of rows) {
    assert.equal(row.length, 135);
    const [model, method, stage, dt, t, factor] = row;
    if (!stage) {
        setup(sys, 0);
        sys.stateScatterPacked(row.slice(6, 32), t);
        sys.stateScatterAcceleration(row.slice(32, 44));
        near(sys.stateGatherReactions(), empty);
    }
    const { x, v, time } = sys.stateGather();
    assert.equal(time, t);
    if (!model) {
        const rhs = row.slice(44, 56), qc = row.slice(56, 59);
        const { correction, multipliers } = sys.stateSolveCorrectionWithReactions(rhs, qc, factor);
        near(correction, row.slice(59, 71), 2e-11);
        near(multipliers, row.slice(71, 74), 2e-11);
        equilibrium(correction, multipliers, factor, rhs, qc);
    }
    const penalty = model ? { stiffness: 20, damping: 3 } : null;
    const previous = sys.stateGatherReactions();
    const { acceleration, multipliers } = sys.stateSolveAWithReactions(x, v, t, dt, stage % 2 === 1, { penalty });
    peak = Math.max(peak, near(acceleration, row.slice(74, 86), 2e-10), near(multipliers, row.slice(86, 89), 2e-10));
    assert.deepEqual(previous, sys.stateGatherReactions());
    equilibrium(acceleration, multipliers, 1, sys.loadResidualF(zero, 1),
        model ? null : sys.loadConstraintBias(empty, 1, dt / 100));
    const { solveCalls } = sys.stepExplicit(dt, names[method], { penalty });
    solves += solveCalls;
    assert.equal(solveCalls, row[89]);
    assert.equal(sys.time, row[90]);
    near(sys.stateGatherPacked().y, row.slice(91, 117), 2e-10);
    peak = Math.max(peak, near(sys.stateGatherAcceleration(), row.slice(117, 129), 2e-10),
        near(sys.stateGatherReactions(), row.slice(129, 132), 2e-10),
        near([0, 1, 2].map(i => sys.distanceReaction(i)), row.slice(132), 2e-10));
}
assert.equal(solves, 120);

setup(sys, 1);
sys.stateScatterReactions([1, 2, -3]);
near([0, 1, 2].map(i => sys.distanceReaction(i)), [1, -2, 3]);
assert.throws(() => sys.stateScatterReactions([NaN, 1, 2]), RangeError);
assert.throws(() => sys.stateScatterReactions([1]), RangeError);
near(sys.stateGatherReactions(), [1, 2, -3]);

setup(sys, 0);
sys.addDistance(2, 1, 2.25);
sys.stateScatterReactions([1, 1, 1, 1]);
const { x, v } = sys.stateGather();
x[0] = 1;
const before = sys.checkpoint();
for (const invalid of [
    () => sys.stateSolveAWithReactions(x, v, 1, .01, true),
    () => sys.stateSolveAWithReactions(x, v, 1, .01, true, { penalty: { stiffness: -1 } }),
    () => sys.stateSolveCorrectionWithReactions(zero, empty, 1),
    () => sys.stepExplicit(.01),
]) {
    assert.throws(invalid, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
    near(sys.stateGatherReactions(), [1, 1, 1, 1]);
}
console.log("Three rods, 120 stage solves, peak difference", peak);
setup(sys, 0);
const { y } = sys.stateGatherPacked();
y[0] = -.75;
y[7] = 2.5;
y[18] = 1;
y[19] = 2;
const dydt = sys.stateSolve(y, .75, .01, false);
near(dydt.slice(0, 12), y.slice(14));
assert.equal(sys.time, .75);
near(sys.stateGatherPacked().y, y);
const bias = sys.loadConstraintBias(empty, 1, .0001);
const corrected = sys.stateSolveCorrectionWithReactions(zero, bias, 1);
near(dydt.slice(12), corrected.correction, 1e-13);
equilibrium(corrected.correction, corrected.multipliers, 1, zero, bias);
