// The exact dyadic values in system-output-connectors.csv fit ASCII's six significant digits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const s = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
s.addBody({});
s.addBody({});
const x = [-0.5, 0.25, 0, 0.5, 0.5, 0.5, 0.5, 1, -0.25, 0.5, 0.5, -0.5, -0.5, -0.5];
const v = Array(12).fill(0);
s.stateScatter(x, v, 0);
const pivot = [0.25, -0.5, 0.125], axis = [1, 0, 0];
const slide = s.addRevoluteTranslational(0, 1, {
    pivot, axis, point: [0.25, 0.5, 0.625], directionX: [0, 1, 0], directionY: [0, 0, 1],
});
const ball = s.addRevoluteSpherical(0, 1, pivot, axis, [0.25, 0.5, 0.125]);
s.setItemName({ kind: "joint", index: slide }, "slide");
s.setItemName({ kind: "joint", index: ball }, "ball");

const csv = await readFile(new URL("system-output-connectors.csv", import.meta.url), "utf8");
const trace = csv.trimEnd().split("\n");
assert.equal(trace.length, 8);
for (const [sample, line] of trace.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 37);
    assert.equal(row[0], sample);
    if (sample === 1) {
        x[8] += 0.125;
        s.stateScatter(x, v, 0);
    }
    s.stateScatterReactions(row.slice(1, 7));
    // Link loads use world axes, while the two output records use link axes.
    const world = i => [row[i + 2], row[i], row[i + 1]];
    const loads = s.linkReactions(slide);
    assert.equal(loads.length, 2);
    loads.forEach(({ force, torque }, k) => {
        for (const [load, i] of [[force, 7], [torque, 13]]) {
            const expected = world(i + 3 * k);
            assert.ok(load.every((v, j) => v === expected[j]));
        }
    });
    s.openOutput({ format: "ascii" });
    assert.equal(s.writeOutput(sample), true);
    const text = s.finishOutput();
    for (const [name, expected] of [["slide", row.slice(7, 23)], ["ball", row.slice(23)]]) {
        const joint = text.split(`'${name}'`)[1];
        const actual = [];
        for (const label of ["REACTION FORCE 1/2:", "REACTION TORQUE 1/2:", "VIOLATIONS:"]) {
            const values = joint.split(label)[1].split("\n")[0];
            actual.push(...values.trim().split(/\s+/).filter(v => v !== "|").map(Number));
        }
        assert.equal(actual.length, expected.length);
        for (const [i, value] of actual.entries())
            assert.ok(value === expected[i], `sample ${sample} ${name} field ${i}: ${value} vs ${expected[i]}`);
    }
}
