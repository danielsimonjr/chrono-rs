import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("system-residuals.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 2e-13, v + " vs " + expected[i]));
}
const sys = await createSystem(module);
for (let model = 0; model < 4; ++model) {
    sys.reset([0.125, -3.5, 0.75]);
    for (let id = 0; id < 3; ++id) {
        sys.addBody({ mass: 1.25 + id, fixed: id === 1, inertia: [0.75 + id, 1.5 + id, 2.25 + id] });
        sys.setUseGyroTorque(id, Boolean(model & 1));
        sys.addAccumulator(id);
        sys.addAccumulator(id);
    }
    sys.stateScatterPacked(rows[0].slice(5, 31), 0);
    if (model & 2) sys.addSpringAt(0, 2, [.25, .125, 0], [0, -.125, .25], 1.375, 12, 2);
    for (let update = 0; update < 3; ++update) {
        for (let id = 0; id < 3; ++id) {
            if (update === 1) {
                sys.accumulateForce(id, 0, [2.5, -.25, .75], [0, 1, -.25], id === 0);
                sys.accumulateTorque(id, 1, [1, -1.25, .5], id !== 0);
            } else if (update === 2) {
                sys.emptyAccumulator(id, 0);
                sys.accumulateTorque(id, 1, [.25, -.5, .125], true);
            }
        }
        const before = sys.checkpoint();
        for (const scale of [1, -0.375, 0, 2.5]) {
            const row = rows.shift();
            assert.equal(row.length, 103);
            near(row.slice(0, 3), [model, update, scale]);
            const r = new Float64Array(row.slice(31, 43));
            near(sys.loadResidualF(r, scale), row.slice(55, 67));
            near(sys.loadResidualFApplied(r, scale), row.slice(67, 79));
            near(sys.loadResidualMv(r, row.slice(43, 55), scale), row.slice(79, 91));
            const result = sys.loadLumpedMassMd(r, row[3], scale);
            near(result.diagonal, row.slice(91));
            assert.equal(result.error, row[4]);
            near(r, row.slice(31, 43));
        }
        assert.deepEqual(sys.checkpoint(), before);
    }
}
sys.reset();
near(sys.loadResidualF([], 1), []);
near(sys.loadResidualMv([], [], 1), []);
assert.equal(sys.loadLumpedMassMd([], 2, 1).error, 2);
sys.addBody();
sys.addBody({ mass: 3 });
sys.applyForce(1, [0, 2, 0]);
const r = new Float64Array(12).fill(1);
const before = sys.checkpoint();
for (const bad of [
    () => sys.loadResidualF(r.slice(1), 1),
    () => sys.loadResidualF(r, Number.MAX_VALUE),
    () => sys.loadResidualFApplied(r, Number.MAX_VALUE),
    () => sys.loadResidualMv(r, r.slice(1), 1),
    () => sys.loadResidualMv(r, Array(12).fill(NaN), 1),
    () => sys.loadResidualMv(r, r, Number.MAX_VALUE),
    () => sys.loadLumpedMassMd(r, 0, Number.MAX_VALUE),
    () => sys.loadLumpedMassMd(r, NaN, 1),
]) {
    assert.throws(bad, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
}
assert.equal(sys.loadResidualFApplied(r, 1)[7], 3);
assert.equal(sys.loadResidualF(r, 0.5)[7], 2);
