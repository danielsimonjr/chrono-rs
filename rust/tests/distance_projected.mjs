import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { setup, near } from "./common/distance_constraints.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("distance-projected.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 180);
const names = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];
const sys = await createSystem(module);
let solves = 0, iterations = 0, peak = 0;
for (const row of rows) {
    assert.equal(row.length, 58);
    const [model, method, spring, stage, dt, stabilization, maxRecoverySpeed, maxIterations,
        tolerance, warm, calls, sweeps, violation, t] = row;
    if (!stage) {
        setup(sys, model);
        sys.stateScatterPacked(row.slice(14, 40), t);
        sys.stateScatterAcceleration(row.slice(40, 52));
        continue;
    }
    const report = sys.stepProjected(dt, names[method], {
        penalty: spring ? { stiffness: 20, damping: 3 } : null, stabilization, maxRecoverySpeed,
        solver: { maxIterations, tolerance, omega: .95, sharpness: .9, warmStart: !!warm },
    });
    assert.equal(report.timestepperType, "CUSTOM");
    assert.equal(report.solveCalls, calls);
    assert.equal(report.iterations, sweeps);
    near([report.maxViolation], [violation], 2e-12);
    solves += report.solveCalls;
    iterations += report.iterations;
    assert.equal(sys.time, t);
    near(sys.stateGatherPacked().y, row.slice(14, 40), 2e-12);
    peak = Math.max(peak, near(sys.stateGatherAcceleration(), row.slice(40, 52), 2e-10),
        near(sys.stateGatherReactions(), row.slice(52, 55), 2e-10),
        near([0, 1, 2].map(i => sys.distanceReaction(i)), row.slice(55), 2e-10));
}
assert.equal(solves, 384);
assert.equal(iterations, 2311);

setup(sys, 1);
sys.stateScatterReactions([1, -1, 0]);
const before = sys.checkpoint();
for (const invalid of [
    () => sys.stepProjected(1e-310),
    () => sys.stepProjected(.001, "unknown"),
    () => sys.stepProjected(.001, "HEUN", { stabilization: 1.1 }),
    () => sys.stepProjected(.001, "HEUN", { maxRecoverySpeed: -1 }),
    () => sys.stepProjected(.001, "HEUN", { solver: { maxIterations: 100001 } }),
    () => sys.stepProjected(.001, "HEUN", { solver: { warmStart: 1 } }),
    () => sys.stepProjected(.001, "HEUN", { unused: true }),
]) {
    assert.throws(invalid, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
    near(sys.stateGatherReactions(), [1, -1, 0]);
}
console.log("Projected distance steps", solves, "solves", iterations, "sweeps, peak difference", peak);
