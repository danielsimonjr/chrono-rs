// Same free-body histories, contact counts and bounds as mbs_yaml_compound.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbsYamlParser, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = await read("mbs-yaml-compound.yaml");
const solver = await read("../../data/yaml/mbs/solver_nonstiff.yaml");
const block = await read("mbs-build-compound-model.yaml");
const [head, ...probes] = (await read("mbs-yaml-compound-probes.yaml")).split("# probe\n");
assert.equal(probes.length, 3);
const rows = (await read("mbs-yaml-compound.csv")).trim().split("\n");
assert.equal(rows.length, 2020);
const nscBlock = block.split("          - type: cylinder")[0];
const nscSolver = solver.replace("SMC", "NSC");
const load = (model, settings) => parseMbsYaml(source, scene, { "model.yaml": model, "solver.yaml": settings });
const apgd = nscSolver.replace("Barzilai_Borwein", "APGD");
await assert.rejects(load(nscBlock, nscSolver.replace("Barzilai_Borwein", "SPARSE_LU")), /SPARSE_LU/);
await assert.rejects(load(nscBlock, nscSolver.replace("Euler_implicit_linearized", "HHT")), /HHT/);

function nscBound(probe, step, column) {
    if (step === 0 || column === 0) return 1e-12;
    if (step === 1) return probe === 1 && column > 7 ? 6e-9 : 1e-12;
    if (column <= 7) return probe === 4 ? 5e-9 : 1e-10;
    return probe === 4 ? 4e-6 : 4e-8;
}

let index = 0;
for (let i = 0; i < 20; ++i) {
    const nsc = i >= 5, probe = i % 5;
    let body = nsc ? nscBlock : block;
    if (nsc && probe >= 3) body = body.replace("mass: 2", "initial_linear_velocity: [2, 0, 0]\n      mass: 2");
    if (probe === 4) body = body.replace("material: steel", "material: rubber");
    const model = nsc
        ? body + head.replace("friction: 0.5", "friction: 0.9") +
            (probe === 1 ? probes[1] : probe === 2 ? probes[0] + probes[1] : probes[0])
        : body + head + (i >= 3 ? probes.join("") : probes[i]);
    const settings = !nsc ? solver : i < 10 ? nscSolver.replace("Barzilai_Borwein", "PSOR")
        : i < 15 ? nscSolver : apgd;
    const sim = await load(model, settings);
    assert.deepEqual(sim.bodies.map(b => b.name), ["block", "probe"]);
    for (let step = 0; step <= 100; ++step) {
        const state = step ? sim.step() : sim.state();
        const row = rows[index++].split(",").map(Number);
        assert.equal(row.length, 17);
        assert.deepEqual(row.slice(0, 2), [i, step]);
        assert.equal(sim.contactCount(), row[2], `case ${i}, step ${step}`);
        const b = state.bodies[0];
        const actual = [state.time, ...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
        actual.forEach((value, column) => {
            const poseBound = i < 2 ? 3e-10 : 4e-9;
            const velocityBound = i < 2 ? 4e-8 : 1.5e-6;
            const bound = nsc ? nscBound(probe, step, column) : step <= 1 || column === 0 ? 1e-12 : column < 8 ? poseBound : velocityBound;
            const expected = row[column + 3];
            assert.ok(Math.abs(value - expected) <= bound,
                `case ${i}, step ${step}, column ${column}: ${value} vs ${expected}`);
        });
    }
}
console.log(`mbs_yaml_compound: ${index} samples`);

// Independent and simultaneous contacts under all three solvers, swapped
// declaration order under PSOR, then one sweep with two active contacts.
const binding = (await read("mbs-yaml-binding.csv")).trim().split("\n");
assert.equal(binding.length, 1414);
function bindingInput(i) {
    const solver = [2, 3, 12].includes(i) ? "Barzilai_Borwein" : [4, 5, 10, 13].includes(i) ? "APGD" : "PSOR";
    let settings = nscSolver.replace("Barzilai_Borwein", solver);
    let model = block + head + (i % 2 ? probes.join("") : probes[2]);
    if (i >= 11) {
        model = block.slice(0, block.indexOf("          - type: box"))
            + block.slice(block.indexOf("          - type: cylinder")).replace("location: [-1, 0, 0]", "location: [0, 0, 0]")
            + head.replace("location: [0, 0, 0]", "location: [0, 0, -0.297]")
            + probes[2].replace("location: [-1, 0, -0.297]", "location: [0, 0, 0]");
    } else if (i >= 8) {
        settings = settings.replace("max_iterations: 100", "max_iterations: 1");
        model = nscBlock + head.replace("friction: 0.5", "friction: 0.9")
            + (i === 9 ? probes[1] + probes[0] : probes[0] + probes[1]);
    }
    const reversed = i === 6 || i === 7;
    if (reversed) {
        const a = model.indexOf("    - name: block"), b = model.indexOf("    - name: probe");
        model = model.slice(0, a) + model.slice(b) + model.slice(a, b);
    }
    return { model, settings, reversed };
}

const isolated = bindingInput(0);
const extra = head.replace("name: probe", "name: other") + probes[1];
await assert.rejects(load(isolated.model + extra, isolated.settings),
    { name: "RangeError", message: "contact 'block': NSC cylinder contact requires at most two bodies per model" });

for (let i = 0; i < 14; ++i) {
    const { model, settings, reversed } = bindingInput(i);
    const sim = await load(model, settings);
    assert.deepEqual(sim.bodies.map(b => b.name), reversed ? ["probe", "block"] : ["block", "probe"]);
    for (let step = 0; step <= 100; ++step) {
        const state = step ? sim.step() : sim.state();
        const row = binding[i * 101 + step].split(",").map(Number);
        assert.equal(row.length, 17);
        assert.deepEqual(row.slice(0, 4), [i, step, sim.contactCount(), state.time]);
        const b = state.bodies[Number(reversed)];
        const values = [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
        values.forEach((x, j) => assert.ok(Math.abs(x - row[j + 4]) <= 1e-12,
            `binding ${i}, step ${step}, field ${j}: ${x} vs ${row[j + 4]}`));
    }
}
// Removed instances retain their body slots. A new pair uses its own proxy IDs.
const { model, settings } = bindingInput(8);
const parser = await createMbsYamlParser(source, { simulation: scene, solver: settings, model });
parser.populate();
parser.step();
const expectedSpin = parser.state().bodies[0].angularVelocity;
parser.depopulate(0);
parser.populate({}, "again_");
assert.deepEqual(parser.findBodiesByName("block"), [2]);
assert.deepEqual(parser.findBodiesByName("probe"), [3]);
parser.step();
assert.deepEqual(parser.state().bodies[2].angularVelocity, expectedSpin);
console.log(`mbs_yaml_binding: ${binding.length} samples`);
