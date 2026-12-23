// Replays field-links.csv (ChLinkField and ChLinkFieldField on the
// temperature field of a ChFEModelThermal built by ChBuilderVolumeBox, six
// EULER_IMPLICIT steps) through WebAssembly, with the tolerances of
// field_links.rs: 1e-11 of the largest change from 300 K for temperatures,
// 1e-12 of the largest reaction for reactions, 1e-11 K for violations.
const TEMPERATURE = 1e-11;
const REACTION = 1e-12;
const VIOLATION = 1e-11;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { volumeBox, model } = await createFieldHeat(await readFile(path));
const rows = (await readFile(new URL("field-links.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const box = volumeBox("hexahedra", [2, 1, 1], [0.4, 0.2, 0.2]);
const elementLoads = box.faces[1].map(([element, face]) => ({ element, face, load: { flux: 1500 }, order: 2 }));
const links = [{ node: 0, offset: 320, rate: 0.5 }, { node: 11, offset: 290 }, { a: 5, b: 6, offset: 4 }];
const options = { temperatures: box.nodes.map(() => 300), elementLoads, links, steps: 6, dt: 10, maxIterations: 10, tolerance: 1e-6 };
const material = { conductivity: 45, specificHeat: 480, density: 7800 };
const states = model(material, box.nodes, box.elements, options);
assert.equal(states.length, rows.length);
const scale = Math.max(...rows.flatMap(r => r.slice(4, 16).map(t => Math.abs(t - 300))));
const force = Math.max(...rows.flatMap(r => r.slice(16, 19).map(Math.abs)));
let compared = 0, worst = 0;
const near = (value, expected, tolerance, what) => {
    const e = Math.abs(value - expected) / tolerance;
    assert.ok(e <= 1, `${what}: ${value} vs ${expected}`);
    worst = Math.max(worst, e);
    compared += 1;
};
states.forEach((s, k) => {
    const r = rows[k];
    if (k > 0) {
        assert.equal(s.iterations, r[2]);
        assert.equal(s.converged, r[3] === 1);
    }
    near(s.time, r[1], 1e-12, `time ${k}`);
    s.temperatures.forEach((t, i) => near(t, r[4 + i], TEMPERATURE * scale, `step ${k} node ${i}`));
    const react = s.links.map(l => l.reaction);
    [react[0], react[1], react[2], -react[0], react[2], -react[2]]
        .forEach((f, i) => near(f, r[16 + i], REACTION * force, `step ${k} reaction ${i}`));
    s.links.forEach((l, i) => {
        near(l.compiledViolation, r[22 + i], VIOLATION, `step ${k} violation ${i}`);
        if (k > 0) assert.ok(Math.abs(l.violation) <= VIOLATION);
    });
});
// Rejections: a node out of range, the same node twice, a fixed node, a
// nonfinite offset; a model without links keeps the older output.
assert.throws(() => model(material, box.nodes, box.elements, { ...options, links: [{ node: 12 }] }));
assert.throws(() => model(material, box.nodes, box.elements, { ...options, links: [{ a: 2, b: 2 }] }));
assert.throws(() => model(material, box.nodes, box.elements, { ...options, fixed: [3], links: [{ node: 3 }] }));
assert.throws(() => model(material, box.nodes, box.elements, { ...options, links: [{ node: 1, offset: NaN }] }));
// Zero iterations are refused even without a step.
assert.throws(() => model(material, box.nodes, box.elements, { ...options, maxIterations: 0 }));
assert.throws(() => model(material, box.nodes, box.elements, { ...options, steps: 0, maxIterations: 0 }));
assert.equal(model(material, box.nodes, box.elements, { ...options, links: [] })[0].links, undefined);
console.log(`field-links: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
