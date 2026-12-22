import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { setup } from "./common/free_bodies.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("system-explicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 216);
const names = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];
const sys = await createSystem(module);
let solves = 0, worst = 0, slot;
for (const row of rows) {
    assert.equal(row.length, 45);
    const [model, method, stage, dt, time, solveCalls, lumpingError] = row;
    if (!stage) {
        setup(sys, model);
        slot = sys.addAccumulator(0);
        sys.stateScatterPacked(row.slice(7, 33), 0);
        sys.stateScatterAcceleration(row.slice(33));
    } else {
        if (stage === 3) sys.accumulateTorque(0, slot, [1.25, -.25, .75], true);
        if (stage === 6) sys.emptyAccumulator(0, slot);
        const penalty = model & 4 ? { stiffness: 500, damping: 0 } : null;
        const report = sys.stepExplicit(dt, names[method], { penalty });
        assert.deepEqual(report, { solveCalls, lumpingError });
        solves += report.solveCalls;
    }
    const state = sys.stateGatherPacked();
    assert.equal(state.time, time);
    const result = [...state.y, ...sys.stateGatherAcceleration()];
    assert.equal(result.length, row.length - 7);
    result.forEach((v, i) => {
        worst = Math.max(worst, Math.abs(v - row[7 + i]));
        assert.ok(Math.abs(v - row[7 + i]) < 2e-13, v + " vs " + row[7 + i]);
    });
    if (stage === 4) sys.restore(sys.checkpoint());
}
assert.equal(solves, 320);
sys.reset();
sys.addBody();
sys.applyForce(0, [1, 0, 0]);
const before = sys.checkpoint();
for (const invalid of [
    () => sys.stepExplicit(0),
    () => sys.stepExplicit(-1),
    () => sys.stepExplicit(NaN),
    () => sys.stepExplicit(1e155, "RUNGE_KUTTA"),
    () => sys.stepExplicit(0.125, "unknown"),
    () => sys.stepExplicit(0.125, "HEUN", { penalty: { damping: -1 } }),
]) {
    assert.throws(invalid, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
}
for (const expected of [1, 0]) {
    sys.stepExplicit(0.125, "RUNGE_KUTTA");
    assert.deepEqual(sys.state(0).velocity, [0.125, 0, 0]);
    assert.deepEqual(sys.appliedLoad(0).force, [expected, 0, 0]);
}
sys.addBody({ position: [0, 1, 0] });
sys.addDistance(0, 1, 1, "max");
assert.throws(() => sys.stepExplicit(0.125), RangeError);
console.log("Explicit 3D, 320 stage solves, peak component difference", worst);
