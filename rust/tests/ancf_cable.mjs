// ChElementCableANCF with the first slope clamped and a ChLinkNodeFrame
// anchoring the first position. Reactions in the CSV act on the cable.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createAncfCable} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("ancf-cable.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 50);
const section = {diameter: .08, density: 1000, young: 100000};
const nodes = Array.from({length: 4}, (_, i) => ({
    position: [.25*i, 0, 0], slope: [1, 0, 0], fixed: i === 0,
}));
const dt = 1/512, gravity = [0, 0, -9.81], zero = [0, 0, 0];
for (const trial of [0, 1]) {
    const cable = await createAncfCable(source, {...section, nodes, damping: trial ? .005 : 0});
    const max = [0, 0, 0, 0, 0];
    for (let step = 1; step <= 96; ++step) {
        const forces = trial ? [zero, zero, zero, step <= 48 ? [1, 2, -1] : [0, -1, 0]] : [];
        const state = cable.step(dt, gravity, forces);
        if (step !== 1 && step % 4) continue;
        const row = rows.shift();
        assert.equal(row.length, 54);
        assert.deepEqual(row.slice(0, 3), [trial, step, state.time]);
        const vectors = [state.nodes[0].reaction];
        for (const n of state.nodes) vectors.push(n.position, n.slope, n.velocity, n.slopeRate);
        for (const [i, vector] of vectors.entries()) {
            const field = i === 0 ? 0 : 1 + (i - 1) % 4;
            for (let j = 0; j < 3; ++j) {
                max[field] = Math.max(max[field], Math.abs(vector[j] - row[3 + 3*i + j]));
            }
        }
    }
    const limits = trial ? [4e-5, 2e-9, 3e-8, 2e-7, 4e-6] : [1e-6, 1e-10, 1e-9, 1e-8, 1e-7];
    assert.ok(max.every((error, i) => error < limits[i]), "trial " + trial + " peak errors " + max);

    const before = cable.state();
    for (const invalid of [
        () => cable.step(0),
        () => cable.step(Number.MAX_VALUE),
        () => cable.step(dt, [0, NaN, 0]),
        () => cable.step(dt, gravity, [zero]),
        () => cable.step(dt, gravity, [zero, zero, zero, [0, 0]]),
    ]) assert.throws(invalid, RangeError);
    assert.deepEqual(cable.state(), before);
}
assert.equal(rows.length, 0);

const fixed = await createAncfCable(source, {
    ...section, nodes: nodes.map(n => ({...n, fixed: true})),
});
const state = fixed.step(dt);
const mass = section.density * .75 * Math.PI * (section.diameter / 2)**2;
assert.ok(Math.abs(state.nodes.reduce((total, n) => total + n.reaction[2], 0) - mass * 9.81) < 1e-12);
assert.ok(Math.abs(state.nodes[0].slopeReaction[2] - mass / 3 * .25 / 12 * 9.81) < 1e-12);
for (const invalid of [
    {nodes: [nodes[0]]}, {nodes: [nodes[0], nodes[0]]}, {nodes: Array(513).fill(nodes[0])},
    {nodes: [nodes[0], {...nodes[1], slope: zero}]},
    {nodes: [nodes[0], {...nodes[1], fixed: 1}]},
    {young: 0}, {density: NaN}, {diameter: -1}, {damping: -1}, {unknown: 1},
]) await assert.rejects(createAncfCable(source, {...section, nodes, ...invalid}), RangeError);
