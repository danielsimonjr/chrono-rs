// Same Wavefront collision scenarios and bounds as mbs_yaml_obj.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbsYamlParser, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = await read("mbs-yaml-compound.yaml");
const model = await read("mbs-yaml-obj-model.yaml");
const solver = await read("../../data/yaml/mbs/solver_nonstiff.yaml");
const assets = { "./shapes/slab.obj": await read("mbs-yaml-slab.obj"), "./shapes/groups.obj": await read("mbs-yaml-hulls.obj") };
const rows = (await read("mbs-yaml-obj.csv")).trim().split("\n");
const geometry = [
    model,
    model.replace("type: MESH", "type: HULL"),
    model.replace("filename: slab.obj", `filename: slab.obj
            scale: 0.5
            location: [0.05, 0.03, 0.049]
            orientation: [0.7071067811865476, 0, 0, 0.7071067811865476]
            contact_radius: 0.001`),
    model.replace("type: MESH", "type: HULL").replace("slab.obj", "groups.obj"),
];
let index = 0;
for (let i = 0; i < 16; ++i) {
    let settings = i >= 4 ? solver.replace("SMC", "NSC") : solver;
    if (i >= 12) settings = settings.replace("Barzilai_Borwein", "APGD");
    else if (i >= 8) settings = settings.replace("Barzilai_Borwein", "PSOR");
    const sim = await parseMbsYaml(source, scene, { "model.yaml": geometry[i % 4], "solver.yaml": settings, ...assets });
    for (let step = 0; step <= 100; ++step) {
        const state = step ? sim.step() : sim.state();
        const row = rows[index++].split(",").map(Number);
        assert.equal(row.length, 17);
        assert.deepEqual(row.slice(0, 4), [i, step, sim.contactCount(), state.time]);
        const b = state.bodies[0];
        [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity].forEach((x, j) => {
            const eps = i % 4 !== 1 || step === 0 ? 1e-12 : j < 7 ? 1e-9 : 6e-7;
            assert.ok(Math.abs(x - row[j + 4]) <= eps,
                `case ${i}, step ${step}, component ${j}: ${x} vs ${row[j + 4]}`);
        });
    }
}
assert.equal(index, rows.length);
for (const text of geometry.slice(0, 2)) {
    const files = { "model.yaml": text, "solver.yaml": solver };
    for (const bad of [{}, { "./shapes/slab.obj": "invalid OBJ" }, { "./shapes/slab.obj": "v 0 0 0\nf 1 2 99\n" }]) {
        await assert.rejects(parseMbsYaml(source, scene, { ...files, ...bad }), RangeError);
        const parser = await createMbsYamlParser(source, { simulation: scene, solver, model: text, assets: bad });
        const before = [parser.info(), parser.state()];
        assert.throws(() => parser.populate(), /contact 'floor'/);
        assert.deepEqual([parser.info(), parser.state()], before);
    }
}
const parser = await createMbsYamlParser(source, { simulation: scene, solver, model, assets });
parser.populate({}, "a_");
parser.populate({ position: [2, 0, 0] }, "b_");
assert.equal(parser.info().numInstances, 2);
assert.deepEqual(parser.findBodiesByName("floor"), [1, 3]);
const state = parser.step();
assert.ok(state.bodies[0].velocity[2] > 0 && state.bodies[2].velocity[2] > 0);
console.log(`mbs_yaml_obj: ${index} samples`);
