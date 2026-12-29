// Same free-body histories and bounds as mbs_yaml_compound.rs. The native
// test additionally checks per-step contact counts, absent from the JS snapshot.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = await read("mbs-yaml-compound.yaml");
const solver = await read("../../data/yaml/mbs/solver_nonstiff.yaml");
const block = await read("mbs-build-compound-model.yaml");
const [head, ...probes] = (await read("mbs-yaml-compound-probes.yaml")).split("# probe\n");
assert.equal(probes.length, 3);
const rows = (await read("mbs-yaml-compound.csv")).trim().split("\n");
assert.equal(rows.length, 505);
let index = 0;
for (let i = 0; i < 5; ++i) {
    const body = i === 4 ? block.replace("material: steel", "material: rubber") : block;
    const model = body + head + (i >= 3 ? probes.join("") : probes[i]);
    const sim = await parseMbsYaml(source, scene, { "model.yaml": model, "solver.yaml": solver });
    assert.deepEqual(sim.bodies.map(b => b.name), ["block", "probe"]);
    for (let step = 0; step <= 100; ++step) {
        const state = step ? sim.step() : sim.state();
        const row = rows[index++].split(",").map(Number);
        assert.equal(row.length, 17);
        assert.deepEqual(row.slice(0, 2), [i, step]);
        const b = state.bodies[0];
        const actual = [state.time, ...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
        actual.forEach((value, column) => {
            const poseBound = i < 2 ? 3e-10 : 4e-9;
            const velocityBound = i < 2 ? 4e-8 : 1.5e-6;
            const bound = step <= 1 || column === 0 ? 1e-12 : column < 8 ? poseBound : velocityBound;
            const expected = row[column + 3];
            assert.ok(Math.abs(value - expected) <= bound,
                `case ${i}, step ${step}, column ${column}: ${value} vs ${expected}`);
        });
    }
}
console.log(`mbs_yaml_compound: ${index} samples`);
