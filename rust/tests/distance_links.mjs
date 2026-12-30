import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { near } from "./common/distance_constraints.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("distance-links.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 36);
const sys = await createSystem(module);
function pair() {
    sys.reset();
    sys.addBody();
    sys.addBody();
}
const modes = ["rod", "max", "min"];
let id, peak = 0;
for (const row of rows) {
    assert.equal(row.length, 51);
    const [model, stage, relative, automatic] = row;
    if (stage === 0) pair();
    if (stage === 0 || stage === 2) sys.stateScatter(row.slice(4, 18), new Float64Array(12), 0);
    if (stage === 0) {
        id = sys.addDistanceLink(0, 1, [.125, -.25, .5], [.125, 1.25, .5],
            { relative: !!relative, length: automatic ? null : 2.75, mode: modes[model % 3] });
    } else if (stage === 1) {
        sys.setDistanceEndpoint(id, 0, [.25, .125, -.25], true);
        sys.setDistanceEndpoint(id, 1, [-.5, .375, 1.25]);
    } else if (stage === 3) {
        sys.setDistanceEndpoint(id, 0, [.25, -1.5, .75]);
        sys.setDistanceEndpoint(id, 1, [.125, .25, -.625], true);
        sys.setDistanceMode(id, modes[(model + 1) % 3]);
        sys.setImposedDistance(id, 1.75);
    } else if (stage === 4) {
        id = sys.cloneDistanceLink(id);
        assert.equal(id, 1);
    } else if (stage === 5) {
        sys.setDistanceMode(id, modes[(model + 2) % 3]);
        sys.setImposedDistance(id, 3.125);
        sys.setDistanceEndpoint(id, 0, [-.375, .625, .5], true);
    }
    const link = sys.distanceLink(id);
    assert.deepEqual(link.bodies, [0, 1]);
    assert.equal(link.mode, modes[row[18]]);
    assert.equal(link.bilateralCount, row[19]);
    assert.equal(link.unilateralCount, row[20]);
    const values = [link.imposedDistance, link.currentDistance, link.gap,
        ...link.local.flat(), ...link.absolute.flat(),
        ...link.frames.flatMap(frame => [...frame.position, ...frame.rotation]),
        sys.distanceLink(0).imposedDistance];
    peak = Math.max(peak, near(values, row.slice(21)));
    const constraint = sys.loadConstraintJacobians()[id];
    assert.equal(link.mode, constraint.mode);
    assert.equal(link.gap, constraint.gap);
}
pair();
const zero = [0, 0, 0], y = [0, 1, 0];
assert.throws(() => sys.addDistanceLink(0, 1, zero, zero), RangeError);
assert.throws(() => sys.addDistanceLink(0, 0, zero, y), RangeError);
assert.throws(() => sys.addDistanceLink(0, 1, zero, y, { relative: 1 }), RangeError);
assert.throws(() => sys.addDistanceLink(0, 1, zero, y, { other: true }), RangeError);
assert.equal(sys.addDistance(0, 1, 1), 0);
assert.deepEqual(sys.distanceLink(0).local, [zero, zero]);
sys.stateScatterReactions([-1]);
const before = sys.checkpoint();
for (const invalid of [
    () => sys.setImposedDistance(0, 0),
    () => sys.setDistanceMode(0, "unknown"),
    () => sys.setDistanceEndpoint(0, 2, y),
    () => sys.setDistanceEndpoint(0, 0, [Infinity, 0, 0]),
    () => sys.cloneDistanceLink(1),
    () => sys.distanceLink(-1),
]) {
    assert.throws(invalid, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
    assert.equal(sys.distanceReaction(0), 1);
}
sys.setDistanceEndpoint(0, 1, y, true);
assert.throws(() => sys.distanceReaction(0), RangeError);
const saved = sys.checkpoint(), info = sys.distanceLink(0);
sys.setImposedDistance(0, 3);
sys.restore(saved);
assert.deepEqual(sys.distanceLink(0), info);

// Check both gaps before a step or update can reconstruct the cached C++ value.
for (const mode of modes) {
    for (const length of [1.25, 0.75, 1]) {
        sys.reset();
        const a = sys.addBody(), b = sys.addBody({ position: [length, 0, 0] });
        const zero = [0, 0, 0];
        const source = sys.addDistanceLink(a, b, zero, zero, { relative: true, length: 1, mode });
        const copy = sys.cloneDistanceLink(source);
        const gap = (mode === "max" ? -1 : 1) * (length - 1);
        for (const id of [source, copy]) assert.equal(sys.distanceLink(id).gap, gap);
        sys.openOutput({ format: "ascii" });
        assert.equal(sys.writeOutput(0), true);
        const gaps = sys.finishOutput().split("\n")
            .filter(line => line.trim().startsWith("VIOLATIONS:"))
            .map(line => Number(line.split(":")[1].trim()));
        assert.deepEqual(gaps, [gap, gap]);
        sys.setImposedDistance(copy, 2);
        assert.equal(sys.distanceLink(source).gap, gap);
    }
}
console.log("36 ChLinkDistance frames and 9 pre-update clone pairs, peak difference", peak);
