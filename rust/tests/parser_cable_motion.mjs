// Replay ChParserMbsYAML with moving NODE_FRAME and NODESLOPE_FRAME links.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createCableYamlMotion, parseCableYaml} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const yaml = file => read("../../data/yaml/fea/" + file);
const model = "model_cables.yaml", solver = "solver.yaml";
const catalog = {[model]: await yaml(model), [solver]: await yaml(solver)};
const scene = await yaml("mbs.yaml");
const sim = await createCableYamlMotion(source, scene, catalog);
assert.deepEqual(sim.model, await parseCableYaml(source, scene, catalog));
assert.equal(sim.model.timeStep, .001);
const rows = (await read("parser-cable-motion.csv")).trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 20);
const peak = Array(10).fill(0);
for (let step = 0; step <= 128; ++step) {
    const forces = Array.from({length: 10}, () => [0, 0, 0]);
    if (step >= 65 && step <= 96) forces[9] = [.5, 0, 2];
    const state = step ? sim.step(forces) : sim.state();
    if (step % 8 && ![1, 65, 97].includes(step)) continue;
    const row = rows.shift();
    assert.equal(row.length, 117);
    assert.equal(row[0], step);
    assert.ok(Math.abs(row[1] - state.time) < 1e-14);
    assert.deepEqual(row.slice(2, 4), [forces[9][0], forces[9][2]]);
    let column = 4;
    function compare(field, value) {
        peak[field] = Math.max(peak[field], Math.abs(value - row[column++]));
    }
    function xz(field, vector) {
        compare(field, vector[0]);
        compare(field, vector[2]);
    }
    for (const n of state.nodes) {
        xz(0, n.position);
        xz(1, n.slope);
        xz(2, n.velocity);
        xz(3, n.slopeRate);
    }
    for (const b of state.bodies) {
        xz(4, b.position);
        compare(5, b.rotation[0]);
        compare(5, b.rotation[2]);
        xz(6, b.velocity);
        compare(7, b.omegaY);
    }
    for (const i of [0, 5, 6, 9]) {
        xz(8, state.nodes[i].localForce);
        compare(9, state.nodes[i].torqueY);
    }
    assert.equal(column, row.length);
}
const limits = [5e-11, 5e-10, 2e-8, 5e-7, 2e-11, 1e-10, 1e-8, 3e-8, 2e-6, 2e-9];
assert.ok(peak.every((value, i) => value < limits[i]), "peak errors " + peak);
const previous = sim.state();
for (const load of [[0, 1, 0], [1, 0], [0, 0, Infinity], [Number.MAX_VALUE, 0, 0]]) {
    assert.throws(() => sim.step(Array(10).fill(load)), RangeError);
}
assert.throws(() => sim.step([[0, 0, 0]]), RangeError);
assert.deepEqual(sim.state(), previous);
assert.ok(sim.step().time > previous.time);

for (const [from, to] of [
    ["NODE_FRAME", "NODE_NODE"], ["NODESLOPE_FRAME", "NODE_FACE"],
    ["body_direction: [1, 0, 0]", "body_direction: [0, 0, 1]"],
    ["Rayleigh_damping: 0", "Rayleigh_damping: 0.1"],
    ["end_point: [0.5, 0, 0]", "end_point: [0.5, 0, 1]"],
]) {
    await assert.rejects(createCableYamlMotion(source, scene, {
        ...catalog, [model]: catalog[model].replace(from, to),
    }), RangeError);
}
await assert.rejects(createCableYamlMotion(source, scene, {
    ...catalog, [solver]: catalog[solver].replace("MINRES", "PSOR"),
}), RangeError);
