import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { setup, near } from "./common/distance_constraints.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("distance-constraints.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 24);
const sys = await createSystem(module);
let worst = 0;
for (const row of rows) {
    assert.equal(row.length, 128);
    const [model, , scale, clamp, h, time] = row;
    setup(sys, model);
    sys.stateScatter(row.slice(6, 20), row.slice(20, 32), time);
    const before = sys.checkpoint();
    const constraints = sys.loadConstraintJacobians();
    assert.equal(constraints.length, 3);
    const columns = new Float64Array(36);
    const modes = ["rod", "max", "min"];
    constraints.forEach(({ mode, distance, gap, jacobian }, i) => {
        assert.equal(mode, [modes[model], modes[(3 - model) % 3], "rod"][i]);
        const sign = mode === "max" ? -1 : 1;
        near([gap, distance], [row[62 + i], [1.5, 2.125, 2.25][i] + sign * row[62 + i]]);
        for (const [j, v] of jacobian) columns[j * 3 + i] = v;
    });
    near(columns, row.slice(92));
    const w = row.slice(32, 44), lambda = row.slice(44, 47), qc = row.slice(47, 50);
    const r = row.slice(50, 62);
    near(sys.loadConstraintC(qc, scale, clamp < 0 ? null : clamp), row.slice(65, 68));
    near(sys.loadConstraintCt(qc, scale), row.slice(68, 71));
    const q = sys.loadConstraintCqv(qc, w, scale);
    const product = sys.loadResidualCqL(r, lambda, scale);
    near(q, row.slice(71, 74));
    near(product, row.slice(74, 86));
    const lhs = lambda.reduce((sum, l, i) => sum + l * (q[i] - qc[i]), 0);
    const rhs = w.reduce((sum, u, i) => sum + u * (product[i] - r[i]), 0);
    near([lhs], [rhs]);
    worst = Math.max(worst,
        near(sys.loadConstraintBias(qc, scale, h), row.slice(86, 89), 5e-9),
        near(sys.loadConstraintBias(qc, scale, h, true), row.slice(89, 92), 5e-9));
    assert.deepEqual(sys.checkpoint(), before);
}
const q = new Float64Array(3).fill(1);
const r = new Float64Array(12).fill(1);
for (const invalid of [
    () => sys.loadConstraintC(q, 1, -1),
    () => sys.loadConstraintCt(q.slice(1), 1),
    () => sys.loadConstraintCqv(q, r.slice(1), 1),
    () => sys.loadConstraintBias(q, 1, NaN),
    () => sys.loadConstraintBias(q, 1, 0, 3),
    () => sys.loadResidualCqL(r, q, Infinity),
]) assert.throws(invalid, RangeError);
sys.setFixed(0, true);
assert.throws(() => sys.loadConstraintJacobians(), RangeError);
assert.throws(() => sys.loadConstraintC(q, 1), RangeError);
near(q, [1, 1, 1]);
near(r, Array(12).fill(1));
sys.reset();
assert.deepEqual(sys.loadConstraintJacobians(), []);
near(sys.loadConstraintBias([], 1), []);
console.log("Distance constraint bias, peak error", worst);
