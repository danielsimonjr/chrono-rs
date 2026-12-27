// The solver blocks and the ChParserMbsYAML trace of mbs_yaml_solvers.rs, through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const SCENE = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" +
    "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
// The solver blocks with the bounds of positions and velocities of mbs_yaml_solvers.rs, which holds the measured errors.
const solvers = [
    ["  type: PSOR\n", 3e-15, 3e-12],
    ["  type: PSOR\n  max_iterations: 7\n  overrelaxation_factor: 0.8\n  sharpness_factor: 0.9\n", 3e-15, 3e-12],
    ["  type: APGD\n", 5e-9, 1.2e-5],
    ["  type: APGD\n  max_iterations: 6\n", 4e-13, 6e-10],
    ["  type: BARZILAI_BORWEIN\n  max_iterations: 9\n", 3e-15, 3e-12],
    ["  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  enable_diagonal_preconditioner: false\n", 3e-12, 6e-9],
    ["  type: PSOR\n  max_iterations: 7\n  warm_start: true\n", 3e-15, 3e-12],
    ["  type: APGD\n  max_iterations: 6\n  warm_start: true\n", 4e-13, 6e-10],
    ["  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  warm_start: true\n", 3e-15, 3e-12],
];
const cases = ["joint_lock", "joint_revolute", "joint_spherical", "distance", "motor_rotation_speed_revolute",
    "tsda_linear_spring", "bushing_lock"];
const [head, ...parts] = (await read("mbs-yaml-kinds-models.yaml")).split(/^# case /m);
const text = name => head + parts.find(p => p.startsWith(`${name}\n`)).slice(name.length + 1);
const load = (solver, name) => parseMbsYaml(source, SCENE, { model: text(name), solver:
    "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  time_step: 1e-3\n" +
    `solver:\n${solver}` }, { compiledQuirks: true });
const rows = (await read("mbs-yaml-solvers.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const largest = [0, 0];
for (const [s, [solver, ...defaults]] of solvers.entries())
    for (const [c, name] of cases.entries()) {
        const bounds = s === 7 && name === "motor_rotation_speed_revolute" ? [2e-12, 6e-9] : defaults;
        const want = rows.filter(r => r[0] === s && r[1] === c);
        if (want.at(-1)[2] < 0) {
            assert.equal(name, "bushing_lock");
            await assert.rejects(load(solver, name), /stiffness and damping blocks/);
            continue;
        }
        const sim = await load(solver, name);
        assert.equal(sim.settings.maxIterations, [100, 7, 100, 6, 9, 9, 7, 6, 9][s]);
        assert.equal(want.length, 42);
        let state = sim.state();
        for (const [i, row] of want.entries()) {
            if (i && i % 2 === 0) state = sim.step();
            const b = state.bodies[1 + i % 2];
            [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity].forEach((value, k) => {
                const error = Math.abs(value - row[5 + k]);
                largest[+(k > 6)] = Math.max(largest[+(k > 6)], error);
                assert.ok(error <= bounds[+(k > 6)], [solver, name, i, k, value, row[5 + k]].join(","));
            });
        }
    }
for (const [solver, reason] of [
    ["  type: APGD\n  max_iterations: 100001\n", /APGD/],
    ["  type: BARZILAI_BORWEIN\n  max_iterations: 4097\n", /BARZILAI_BORWEIN/],
    ["  type: PSOR\n  overrelaxation_factor: 2\n", /PSOR/],
    ["  type: MUMPS\n", /MUMPS/],
]) await assert.rejects(load(solver, "joint_lock"), reason);
console.log(`${solvers.length} solvers, largest error of positions ${largest[0]}, of velocities ${largest[1]}`);

for (const [solver] of solvers.slice(6)) {
    const cold = await load(solver.replace("warm_start: true", "warm_start: false"), "joint_lock");
    const warm = await load(solver, "joint_lock");
    const step = sim => sim.step().bodies[2].velocity;
    assert.deepEqual(step(cold), step(warm));
    const a = step(cold), b = step(warm);
    assert.ok(Math.hypot(...a.map((v, i) => v - b[i])) > 1e-8, solver);
}
