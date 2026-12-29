// Same free-body histories, contact counts and bounds as mbs_yaml_compound.rs.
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
assert.equal(rows.length, 2020);
const nscBlock = block.split("          - type: cylinder")[0];
const nscSolver = solver.replace("SMC", "NSC");
const load = (model, settings) => parseMbsYaml(source, scene, { "model.yaml": model, "solver.yaml": settings });
await assert.rejects(load(block, nscSolver), /NSC contact does not support cylinders/);
const apgd = nscSolver.replace("Barzilai_Borwein", "APGD");
await assert.rejects(load(block, apgd), /NSC contact does not support cylinders/);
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
