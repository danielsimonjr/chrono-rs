// Replay the spatial ChParserMbsYAML case with translated centers of mass.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSpatialCableYamlMotion, createCableYamlMotion} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const scene = (await read("../../data/yaml/fea/mbs.yaml"))
    .replace("end_time: 100", "end_time: 100\n  gravity: [0.125, -0.25, -9.8]");
const solver = (await read("../../data/yaml/fea/solver.yaml"))
    .replace("max_iterations: 200", "max_iterations: 2000")
    .replace("tolerance: 1e-10", "tolerance: 1e-13");
const model = await read("parser-cable-spatial.yaml");
const catalog = {"model_cables.yaml": model, "solver.yaml": solver};
await assert.rejects(createCableYamlMotion(source, scene, catalog), RangeError);
const sim = await createSpatialCableYamlMotion(source, scene, catalog);
assert.deepEqual(sim.model.gravity, [.125, -.25, -9.8]);
assert.deepEqual(sim.model.bodies[1].inertia, [.0001, .001, .001]);
assert.deepEqual(sim.model.nodes.map(n => n.slope), sim.state().nodes.map(n => n.slope));

const rows = (await read("parser-cable-spatial.csv")).trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 16);
const peak = Array(10).fill(0);
for (let step = 0; step <= 96; ++step) {
    const forces = Array.from({length: 10}, () => [0, 0, 0]);
    if (step >= 33 && step <= 64) forces[9] = [.5, -1.5, 2];
    const state = step ? sim.step(forces) : sim.state();
    if (step % 8 && ![1, 33, 65].includes(step)) continue;
    const row = rows.shift();
    assert.equal(row.length, 188);
    assert.equal(row[0], step);
    assert.ok(Math.abs(row[1] - state.time) < 1e-14);
    assert.deepEqual(row.slice(2, 5), forces[9]);
    let column = 5;
    function compare(field, vector) {
        for (const value of vector)
            peak[field] = Math.max(peak[field], Math.abs(value - row[column++]));
    }
    for (const n of state.nodes) {
        compare(0, n.position);
        compare(1, n.slope);
        compare(2, n.velocity);
        compare(3, n.slopeRate);
    }
    for (const b of state.bodies) {
        compare(4, b.position);
        compare(5, b.rotation);
        compare(6, b.velocity);
        compare(7, b.angularVelocity);
    }
    for (const i of [0, 5, 6, 9]) {
        compare(8, state.nodes[i].localForce);
        compare(9, state.nodes[i].localTorque);
    }
    assert.equal(column, row.length);
}
const limits = [5e-11, 5e-10, 2e-8, 5e-7, 2e-11, 2e-10, 1e-8, 2e-7, 2e-6, 3e-9];
assert.ok(peak.every((value, i) => value < limits[i]), "peak errors " + peak);
const previous = sim.state();
for (const load of [[1, 0], [0, 0, Infinity], [0, Number.MAX_VALUE, 0]]) {
    assert.throws(() => sim.step(Array(10).fill(load)), RangeError);
}
assert.throws(() => sim.step([[0, 0, 0]]), RangeError);
assert.deepEqual(sim.state(), previous);
assert.ok(sim.step().time > previous.time);
for (const [from, to] of [
    ["orientation: [0, 0, 0]", "orientation: [5, 0, 0]"],
    ["body_direction: [4, 3, 0]", "body_direction: [1, 0, 0]"],
]) {
    await assert.rejects(createSpatialCableYamlMotion(source, scene, {
        ...catalog, "model_cables.yaml": model.replace(from, to),
    }), RangeError);
}
