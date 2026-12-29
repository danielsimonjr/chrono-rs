// Same ChLinkRSDA trial-state and termination checks as mbs_yaml_rsda.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbsYamlParser, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const simulation = "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" + simulation;
const [head, ...parts] = (await read("mbs-yaml-kinds-models.yaml")).split(/^# case /m);
const settings = await read("mbs-yaml-bushing-solver.yaml");
const rows = (await read("mbs-yaml-rsda.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const methods = ["EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "HHT", "HHT", "EULER_IMPLICIT"];
const cases = ["rsda_nonlinear_spring", "rsda_nonlinear_damper", "rsda_nonlinear_spring_damper"];
const section = name => parts.find(part => part.startsWith(name + "\n")).slice(name.length + 1);
let index = 0, failed = 0;
for (const s of [0, 1]) for (const [m, method] of methods.entries())
    for (const [c, name] of cases.entries()) for (const r of [0, 1]) {
        const solver = settings.replace("HHT", method).replaceAll("false", String(m === 3))
            .replace("iterations: 16", m === 4 ? "iterations: 1" : "iterations: 16")
            .replace("1e-3", r ? "5e-4" : "1e-3").replace("SPARSE_LU", s ? "PSOR" : "SPARSE_LU");
        const model = head + section(name);
        const options = { compiledQuirks: true };
        const sim = await parseMbsYaml(source, scene, { model, solver }, options);
        const parser = await createMbsYamlParser(source, { simulation, model, solver }, options);
        parser.populate();
        for (let step = 1; step <= (4 << r); ++step) {
            const row = rows[index++];
            assert.equal(row.length, 48);
            assert.deepEqual(row.slice(0, 4), [s, m, c, r]);
            if (row[4] < 0) {
                assert.deepEqual([m, row[4]], [4, -2]);
                const before = sim.state(), reactions = sim.constraintState(), output = parser.outputComponents();
                assert.throws(() => sim.step(), new RegExp(method));
                assert.throws(() => parser.step(), RangeError);
                assert.deepEqual(sim.state(), before);
                assert.deepEqual(sim.constraintState(), reactions);
                assert.deepEqual(parser.outputComponents(), output);
                ++failed;
                break;
            }
            const state = sim.step();
            parser.step();
            assert.deepEqual(row.slice(4, 6), [step, state.time]);
            assert.deepEqual(sim.integrator().counts, { iterations: row[6], setups: row[7], solves: row[8] });
            const check = (i, v, tol) => assert.ok(Math.abs(v - row[i]) <= tol,
                `row ${index}, field ${i}: ${v} vs ${row[i]}`);
            for (const [b, body] of state.bodies.slice(1).entries()) {
                const values = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity];
                values.forEach((x, k) => check(9 + 13 * b + k, x, k > 6 ? 2e-9 : 2e-12));
            }
            const { gaps, reactions } = sim.constraintState();
            assert.deepEqual([gaps.length, reactions.length], [5, 5]);
            gaps.forEach((x, i) => check(35 + i, x, 3e-13));
            reactions.forEach((x, i) => check(40 + i, x, 2e-6));
            const [angle, rate, torque] = parser.outputComponents().rsdas[0].values;
            check(45, torque, 2e-9);
            check(46, angle, 2e-12);
            check(47, rate, 2e-9);
        }
    }
assert.deepEqual([index, failed], [300, 12]);
console.log("mbs_yaml_rsda:", index, "C++ rows, including", failed, "rollbacks");

// Compare two freely tilting copies in default mode, including the
// constitutive law before the first scatter and after a curve breakpoint.
const free = head + "  rsdas:" + section(cases[2]).split("  rsdas:")[1];
const pair = await createMbsYamlParser(source, { simulation, model: free, solver: settings });
pair.populate({}, "a_");
pair.populate({ position: [3, 0, 0], rotation: [0.8, 0, 0, 0.6] }, "b_");
for (let i = 0; i <= 4; ++i) {
    if (i) pair.step();
    const { rsdas } = pair.outputComponents();
    assert.equal(rsdas.length, 2);
    const [angle, rate, torque] = rsdas[0].values;
    rsdas[1].values.forEach((v, k) => assert.ok(Math.abs(v - rsdas[0].values[k]) < (k ? 2e-9 : 2e-12)));
    const x = angle - 0.1 * Math.PI / 180;
    assert.ok(Math.abs(x) < 0.5 && Math.abs(rate) < 2);
    const spring = x * (x < 0 ? 30 : 50);
    const damping = rate * (rate < 0 ? 0.75 : 0.5);
    assert.ok(Math.abs(torque - (0.4 - spring - damping)) < 1e-12);
}
pair.depopulate(0);
pair.step();
assert.deepEqual(pair.outputComponents().rsdas.map(r => r.name), ["b_r"]);
