// Same controls, C++ histories and error bounds as mbs_yaml_integrators.rs (#554).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" +
    "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const [head, ...parts] = (await read("mbs-yaml-kinds-models.yaml")).split(/^# case /m);
const cases = ["joint_lock", "motor_rotation_force_constant", "motor_rotation_force_sine", "motor_linear_force_sine"];
const methods = ["EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "HHT", "HHT", "EULER_IMPLICIT"];
const settings = (s, m, r) => `chrono-version: 11.0
contact_method: NSC
integrator:
  type: ${methods[m]}
  time_step: ${r ? "5e-4" : "1e-3"}
  max_iterations: ${m === 5 ? 1 : 16}
  rel_tolerance: 1e-6
  abs_tolerance_states: 1e-9
  abs_tolerance_multipliers: 1e-7
  use_stepsize_control: ${m === 4}
  use_modified_newton: ${m === 4}
solver:
  type: ${s ? "PSOR" : "SPARSE_LU"}
  max_iterations: ${[100, 100, 15, 5][s]}${s >= 2 ? "\n  warm_start: true" : ""}
`;
function load(solver, name, compiledQuirks = true) {
    const model = head + parts.find(p => p.startsWith(`${name}\n`)).slice(name.length + 1);
    return parseMbsYaml(source, scene, { model, solver }, { compiledQuirks });
}

function checkMethod(sim, m) {
    const actual = sim.integrator();
    assert.equal(actual.type, methods[m]);
    if (m === 0 || m === 2) return;
    assert.equal(actual.maxIterations, m === 5 ? 1 : 16);
    assert.equal(actual.relativeTolerance, 1e-6);
    assert.equal(actual.stateTolerance, 1e-9);
    assert.equal(actual.multiplierTolerance, 1e-7);
    if (m === 3 || m === 4) {
        assert.equal(actual.alpha, -0.2);
        assert.equal(actual.modifiedNewton, m === 4);
        assert.equal(actual.stepControl, m === 4);
    }
}

const rows = (await read("mbs-yaml-integrators.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const bounds = [2e-12, 2e-9, 3e-13, 2e-6];
const worst = [0, 0, 0, 0];
await replay(rows, false);
await replay((await read("mbs-yaml-integrators-archive.csv")).trim().split("\n").map(line => line.split(",").map(Number)), true);
async function replay(rows, legacy) {
    let index = 0, failures = 0;
    for (const s of legacy ? [0, 1] : [0, 1, 2, 3]) for (const [m, method] of methods.entries())
        for (const [c, name] of (legacy ? cases.slice(0, 2) : cases).entries()) for (const r of [0, 1]) {
            if ((s === 2 && m !== 1 && m !== 2) || (s === 3 && m !== 1)) continue;
            const sim = await load(settings(s, m, r), name);
            if (legacy) sim.setLegacyPsorMassFactor(true);
            checkMethod(sim, m);
            for (let step = 1; step <= (4 << r); ++step) {
                const row = rows[index++];
                assert.equal(row.length, 48);
                assert.deepEqual(row.slice(0, 4), [s, m, c, r]);
                if (row[4] < 0) {
                    assert.ok(s === 3 || m === 5 || (legacy && s === 1 && (m === 3 || m === 4)));
                    assert.equal(row[4], m === 4 ? -1 : -2);
                    const state = sim.state(), constraints = sim.constraintState();
                    assert.throws(() => sim.step(), new RegExp(method));
                    assert.deepEqual(sim.state(), state);
                    assert.deepEqual(sim.constraintState(), constraints);
                    ++failures;
                    break;
                }
                assert.equal(row[4], step);
                const state = sim.step();
                assert.equal(state.time, row[5]);
                if (m) assert.deepEqual(sim.integrator().counts, { iterations: row[6], setups: row[7], solves: row[8] });
                const check = (group, value, col) => {
                    const err = Math.abs(value - row[col]);
                    worst[group] = Math.max(worst[group], err);
                    assert.ok(err <= bounds[group], [index, method, name, col, value, row[col]].join(","));
                };
                for (const [b, body] of state.bodies.slice(1).entries())
                    [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity]
                        .forEach((x, k) => check(+(k > 6), x, 9 + 13 * b + k));
                const { gaps, reactions } = sim.constraintState();
                assert.equal(gaps.length, row[35]);
                assert.equal(reactions.length, row[35]);
                gaps.forEach((x, i) => check(2, x, 36 + i));
                reactions.forEach((x, i) => check(3, x, 42 + i));
            }
        }
    assert.deepEqual([index, failures], legacy ? [208, 16] : [600, 24]);
    assert.equal(rows.length, index);
}

// A substituted linearized step must fail each nonlinear method's position bound.
const firstY = async solver => (await load(solver, cases[0])).step().bodies[1].position[1];
const linear = await firstY(settings(0, 0, 0));
for (const m of [1, 2, 3, 4]) {
    const expected = rows.find(row => row[0] === 0 && row[1] === m)[10];
    assert.ok(Math.abs(linear - expected) > 1e-9);
    assert.ok(Math.abs(await firstY(settings(0, m, 0)) - expected) < bounds[0]);
}
assert.ok(Number.isFinite(await firstY(settings(3, 1, 0).replace("warm_start: true", "warm_start: false"))));
const psor = settings(1, 2, 0);
assert.ok(Math.abs(await firstY(psor) - await firstY(psor.replace("iterations: 100", "iterations: 1"))) > 1e-9);
for (const name of cases) {
    const solve = async s => (await load(settings(s, 3, 0), name, false)).step().bodies.flatMap(b => [...b.velocity, ...b.angularVelocity]);
    const direct = await solve(0);
    (await solve(1)).forEach((v, i) => assert.ok(Math.abs(v - direct[i]) < bounds[1]));
}
for (const m of [1, 3]) for (const [from, to] of [
    ["1e-3", "0"], ["states: 1e-9", "states: 0"], ["multipliers: 1e-7", "multipliers: -1"],
    ["rel_tolerance: 1e-6", "rel_tolerance: -1"], ["iterations: 16", "iterations: 0"],
    ["iterations: 16", "iterations: 100001"], ["PSOR", "APGD"], ["PSOR", "APGD\n  warm_start: true"],
]) await assert.rejects(load(settings(1, m, 0).replace(from, to), cases[0], false), new RegExp(methods[m]));
await assert.rejects(load(settings(2, 3, 0), cases[0], false), /HHT/);
for (const name of ["bushing_lock", "motor_rotation_speed_revolute", "motor_rotation_force_polynomial"])
    await assert.rejects(load(settings(0, 3, 0), name, false), /HHT/);
console.log("MBS YAML integrators, pose, velocity, gap, multiplier errors", worst);
