import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { setup, near } from "./common/distance_constraints.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("distance-descriptor.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const sys = await createSystem(module);
const d = sys.descriptor();
let peak = 0, distinct = 0;
for (const row of rows) {
    assert.equal(row.length, 162);
    const [model, stage, ov, ol, scale, clamp, factor] = row;
    if (!stage) setup(sys, model);
    sys.stateScatter(row.slice(7, 21), new Float64Array(12), 0);
    d.intToDescriptor(ov, row.slice(21, 38), row.slice(38, 55), ol, row.slice(55, 62), row.slice(62, 69));
    assert.equal(d.activeDofs, 12);
    assert.equal(d.activeConstraints, 3);
    assert.equal(d.variables()[1].disabled, true);
    assert.equal(d.offsets[2], 6);
    assert.equal(d.constraints().length, 3);
    assert.ok(d.constraints()[0].jacobian[1].some(v => v !== 0));
    const input = d.unknowns();
    near(input, row.slice(69, 84));
    near(d.rhs(), row.slice(84, 99));
    peak = Math.max(peak, near(d.product(input), row.slice(99, 114)));
    const limit = clamp < 0 ? null : clamp;
    const modern = sys.loadConstraintC(d.biases(), scale, limit);
    const edit = d.beginEdit();
    d.constraintsBiLoadC(scale, limit);
    assert.throws(() => edit.endInsertion(), RangeError);
    const legacy = d.biases();
    peak = Math.max(peak, near(legacy, row.slice(114, 117)));
    if (modern.some((value, i) => value !== legacy[i])) {
        distinct++;
        assert.notEqual(model, 0);
    }
    d.constraintsBiReset();
    near(d.biases(), row.slice(117, 120));
    near(d.unknowns(), input);
    d.setUnknowns(row.slice(120, 135));
    const v = Array(17).fill(-9), l = Array(7).fill(-8);
    const result = d.intFromDescriptor(ov, v, ol, l);
    near(result.v, row.slice(135, 152));
    near(result.multipliers, row.slice(152, 159));
    assert.ok(v.every(x => x === -9) && l.every(x => x === -8));
    d.constraintsFetchReactions(factor);
    near(sys.stateGatherReactions(), row.slice(159));
}
assert.equal(distinct, 3);
assert.equal(sys.descriptor(), d);
const saved = d.unknowns();
for (const invalid of [
    () => d.intToDescriptor(1, new Float64Array(12), new Float64Array(12), 0, [1, 2, 3], [0, 1, 2]),
    () => d.intFromDescriptor(0, new Float64Array(12), 1, [0, 0, 0]),
    () => d.constraintsBiLoadC(1, -1),
    () => d.constraintsFetchReactions(Infinity),
]) {
    assert.throws(invalid, RangeError);
    near(d.unknowns(), saved);
}
sys.setDistanceEndpoint(0, 0, [0, 1, 0], true);
assert.throws(() => d.constraintsBiReset(), RangeError);
assert.throws(() => d.constraintsFetchReactions(), RangeError);
assert.throws(() => sys.distanceReaction(0), RangeError);
console.log("12 descriptor transfers,", distinct, "legacy clamp differences, peak error", peak);
