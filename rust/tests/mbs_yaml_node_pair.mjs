// ChParserMbsYAML and ChLinkNodeNode through the Wasm parser and cable profiles.
// The generator fixes tolerances, placements, solver, step size and column order.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createMbsYamlParser, createCableYamlMotion, createSpatialCableYamlMotion} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const cables = await read("mbs-yaml-node-pair.yaml");
const simulation = "simulation:\n  end_time: 1\n  gravity: [0, 0, -9.81]\n";
const solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n" +
    "  time_step: 1e-3\nsolver:\n  type: SPARSE_LU\n";
const load = (model, compiledQuirks = false) => createMbsYamlParser(source, {simulation, solver, model}, {compiledQuirks});
const rows = (await read("mbs-yaml-node-pair.csv")).trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 34);
function compare(row, a, b, violation, forces, peak) {
    assert.equal(row.length, 23);
    const values = [a.position, b.position, a.velocity, b.velocity, violation, ...forces];
    assert.equal(values.length, 7);
    values.forEach((vector, i) => {
        const group = [0, 0, 1, 1, 0, 2, 2][i];
        assert.equal(vector.length, 3);
        vector.forEach((v, j) => {
            const expected = row[2 + 3 * i + j];
            const error = Math.abs(v - expected);
            assert.ok(error <= [1e-10, 1e-8, 1e-6][group],
                `step ${row[0]} instance ${row[1]} vector ${i}[${j}] got ${v} expected ${expected}`);
            peak[group] = Math.max(peak[group], error);
        });
    });
}

const p = await load(cables);
const tilted = {position: [2, 3, 4], rotation: [.8, 0, .36, .48]};
assert.equal(p.populate({}, "a_"), 0);
assert.equal(p.populate(tilted, "b_"), 1);
assert.throws(() => p.nodePair("anchor"), RangeError);
assert.throws(() => p.nodePair("join", 2), RangeError);
const peak = [0, 0, 0];
for (let step = 0; step <= 16; ++step) {
    if (step) p.step();
    for (const i of [0, 1]) {
        const row = rows[2 * step + i];
        assert.deepEqual(row.slice(0, 2), [step, i]);
        const pair = p.nodePair("join", i);
        assert.deepEqual(pair.nodes, [p.findNodeXYZ("cable", 4, i), p.findNodeXYZ("tail", 0, i)]);
        const [a, b] = pair.nodes.map(({mesh, node}) => p.meshNodes(mesh)[node]);
        assert.deepEqual(pair.forces[0], pair.forces[1].map(x => -x));
        compare(row, a, b, pair.violation, pair.forces, peak);
    }
}
console.log("NODE_NODE, two assemblies, peak errors (m, m/s, N)", peak);
const keep = p.nodePair("join"), gone = p.nodePair("join", 0);
p.depopulate(0);
assert.deepEqual(p.nodePair("join", 0), keep);
for (const {mesh} of gone.nodes) assert.throws(() => p.meshNodes(mesh), RangeError);
assert.equal(p.populate({}, "c_"), 1);
const rebuilt = p.nodePair("join");
assert.deepEqual(rebuilt.nodes, [p.findNodeXYZ("cable", 4), p.findNodeXYZ("tail", 0)]);
for (const {mesh} of rebuilt.nodes) assert.ok(![...keep.nodes, ...gone.nodes].some(n => n.mesh === mesh));
p.step();
p.depopulate(1);
p.depopulate(0);
assert.throws(() => p.nodePair("join"), RangeError);
assert.deepEqual(p.findMeshesByName("tail"), []);

for (const invalid of [
    cables.replace("mesh: cable", "mesh: missing"),
    cables.replace("mesh: tail", "mesh: missing"),
    cables.replace("index: 5", "index: -2147483648"),
    cables.replace("index: 1", "index: 0"),
    cables.replace("index: 1", "index: 6"),
    cables.replace("mesh: tail\n        index: 1", "mesh: cable\n        index: 5"),
]) {
    const bad = await load(invalid);
    const before = bad.info();
    assert.throws(() => bad.populate({}), RangeError);
    assert.deepEqual(bad.info(), before);
    assert.deepEqual(bad.findMeshesByName("cable"), []);
}
const old = await load(cables, true);
assert.throws(() => old.populate({}), RangeError);

// The cable profile defaults to -9.8 m/s². Use the oracle's explicit -9.81.
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model_cables.yaml\nsolver: solver.yaml\n" + simulation;
const catalog = {"model_cables.yaml": cables, "solver.yaml": await read("../../data/yaml/fea/solver.yaml")};
for (const create of [createCableYamlMotion, createSpatialCableYamlMotion]) {
    const sim = await create(source, scene, catalog);
    const errors = [0, 0, 0];
    for (let step = 1; step <= 16; ++step) {
        const {nodes} = sim.step();
        const a = nodes[4], b = nodes[5];
        const gap = a.position.map((v, i) => v - b.position[i]);
        compare(rows[2 * step], a, b, gap, [a.reaction, b.reaction], errors);
        if (step === 1 && create === createCableYamlMotion) {
            for (const i of [4, 5]) assert.ok(Math.abs(sim.model.nodes[i].velocityZ - a.velocity[2]) < 1e-8);
        }
    }
    const {nodes} = sim.state();
    assert.notDeepEqual(nodes[4].slope, nodes[5].slope);
    console.log(create.name, "NODE_NODE peak errors (m, m/s, N)", errors);
}

// A nonzero initial residual exercises all three signs, within one recovery step.
const shifted = await load(cables.replace("start_point: [0.5, 0, 0]", "start_point: [0.500125, -0.00025, 0.000375]"));
shifted.populate({});
const delta = [-0.000125, 0.00025, -0.000375];
shifted.nodePair("join").violation.forEach((v, i) => assert.ok(Math.abs(v - delta[i]) < 1e-15));
shifted.step();
assert.ok(shifted.nodePair("join").violation.every(v => Math.abs(v) < 1e-12));
