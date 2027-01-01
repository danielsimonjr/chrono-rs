// Same controls, C++ histories and error bounds as mbs_yaml_integrators.rs (#554).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbsYamlParser, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" +
    "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const [head, ...parts] = (await read("mbs-yaml-kinds-models.yaml")).split(/^# case /m);
const cases = ["joint_lock", "motor_rotation_force_constant", "motor_rotation_force_sine", "motor_linear_force_sine",
    "motor_rotation_force_controller", "motor_linear_force_controller",
    "controller_force_true", "controller_force_false", "controller_torque_true", "controller_torque_false",
    "joint_point_line", "joint_point_plane", "joint_cylindrical", "joint_prismatic", "joint_universal",
    "motor_rotation_force_polynomial", "motor_linear_force_polynomial",
    "motor_rotation_force_data", "motor_linear_force_data",
    "motor_rotation_force_repeat", "motor_linear_force_repeat",
    "motor_rotation_force_ramp", "motor_linear_force_ramp",
    "motor_linear_position_constant", "motor_rotation_position_constant", "motor_linear_position_sine",
    "motor_linear_speed_constant", "motor_rotation_speed_constant", "motor_linear_speed_sine", "motor_rotation_speed_sine",
    "motor_rotation_position_sine",
    "motor_linear_speed_controller", "motor_rotation_speed_controller",
    "motor_linear_speed_polynomial", "motor_rotation_speed_polynomial",
    "motor_linear_speed_data", "motor_rotation_speed_data",
    "motor_linear_speed_repeat", "motor_rotation_speed_repeat",
    "motor_linear_speed_ramp", "motor_rotation_speed_ramp",
    "motor_linear_position_polynomial", "motor_rotation_position_polynomial",
    "motor_linear_position_data", "motor_rotation_position_data",
    "motor_linear_position_repeat", "motor_rotation_position_repeat",
    "motor_linear_position_prismatic", "motor_rotation_position_revolute",
    "motor_linear_position_controller", "motor_rotation_position_controller"];
const methods = ["EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "HHT", "HHT", "EULER_IMPLICIT"];
const settings = (s, m, r) => {
    const [solver, sweeps, warm, diagonal = true] = [
        ["SPARSE_LU", 100, false], ["PSOR", 100, false], ["PSOR", 15, true], ["PSOR", 5, true],
        ["SPARSE_QR", 100, false], ["APGD", 100, false], ["APGD", 100, true],
        ["APGD", 15, false], ["APGD", 15, true],
        ["BARZILAI_BORWEIN", 100, false], ["BARZILAI_BORWEIN", 15, false],
        ["BARZILAI_BORWEIN", 15, true], ["BARZILAI_BORWEIN", 15, true, false],
        ["MINRES", 100, false], ["MINRES", 8, false],
        ["MINRES", 100, false, false], ["MINRES", 100, false],
        ["GMRES", 100, false], ["GMRES", 8, false],
        ["GMRES", 100, false, false], ["GMRES", 100, false],
        ["GMRES", 7, false], ["GMRES", 9, false], ["GMRES", 10, false],
        ["BICGSTAB", 100, false], ["BICGSTAB", 100, false, false],
        ["BICGSTAB", 100, false], ["BICGSTAB", 1, false],
        ["MINRES", 100, true], ["MINRES", 8, true],
        ["MINRES", 100, true, false], ["MINRES", 100, true],
        ["GMRES", 100, true], ["GMRES", 8, true],
        ["GMRES", 100, true, false], ["GMRES", 100, true],
        ["GMRES", 7, true], ["GMRES", 9, true], ["GMRES", 10, true],
    ][s];
    return `chrono-version: 11.0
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
  type: ${solver}
  max_iterations: ${sweeps}${warm ? "\n  warm_start: true" : ""}${s > 13 && s !== 17 && s !== 24 && s !== 28 && s !== 32 ? "\n  tolerance: 1e-13" : ""}${diagonal ? "" : "\n  enable_diagonal_preconditioner: false"}
`;
};
const section = name => name.endsWith("_ramp")
    ? section(name.replace(/_ramp$/, "_repeat")).split("        repeat:")[0]
    : parts.find(p => p.startsWith(`${name}\n`)).slice(name.length + 1);
const modelText = name => head + (name.startsWith("controller_") ? section("joint_lock") : "") + section(name);
function load(solver, name, compiledQuirks = true) {
    const model = modelText(name);
    return parseMbsYaml(source, scene, { model, solver }, { compiledQuirks });
}

class Drive {
    start = 0;
    elapsed = 0;
    calls = 0;
    synchronize(time) {
        this.saved = [this.start, this.elapsed, this.calls];
        this.start = time;
    }
    advance(dt) { this.elapsed += dt; ++this.calls; }
    getActuation() { return this.invalid ? NaN : (this.start < 0.002 ? 0.25 : -0.3) + 30 * this.elapsed; }
    getLoad() { const x = this.getActuation(); return [x, -2 * x, 3 * x]; }
    rollback() { [this.start, this.elapsed, this.calls] = this.saved; }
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

const table = async path => (await read(path)).trim().split("\n").map(line => line.split(",").map(Number));
const rows = await table("mbs-yaml-integrators.csv");
const bounds = [2e-12, 2e-9, 3e-13, 2e-6];
const worst = [0, 0, 0, 0];
await replay(rows, "current", await table("mbs-yaml-joint-wrenches.csv"));
await replay(await table("mbs-yaml-integrators-archive.csv"), "archive", []);
await replay(await table("mbs-yaml-hht-warm.csv"), "warmHht", await table("mbs-yaml-hht-warm-wrenches.csv"));
await replay(await table("mbs-yaml-euler-force-archive.csv"), "forceSeed",
    await table("mbs-yaml-euler-force-wrenches-archive.csv"));
await replay(await table("mbs-yaml-implicit-apgd.csv"), "apgd", await table("mbs-yaml-implicit-apgd-wrenches.csv"));
await replay(await table("mbs-yaml-projected-apgd.csv"), "projectedApgd", await table("mbs-yaml-projected-apgd-wrenches.csv"));
await replay(await table("mbs-yaml-projected-minres.csv"), "projectedMinres", await table("mbs-yaml-projected-minres-wrenches.csv"));
await replay(await table("mbs-yaml-projected-minres-warm.csv"), "projectedMinresWarm", await table("mbs-yaml-projected-minres-warm-wrenches.csv"));
await replay(await table("mbs-yaml-linearized-minres.csv"), "linearizedMinres", await table("mbs-yaml-linearized-minres-wrenches.csv"));
await replay(await table("mbs-yaml-linearized-minres-warm.csv"), "linearizedMinresWarm", await table("mbs-yaml-linearized-minres-warm-wrenches.csv"));
await replay(await table("mbs-yaml-linearized-gmres-warm.csv"), "linearizedGmresWarm", await table("mbs-yaml-linearized-gmres-warm-wrenches.csv"));
await replay(await table("mbs-yaml-projected-gmres.csv"), "projectedGmres", await table("mbs-yaml-projected-gmres-wrenches.csv"));
await replay(await table("mbs-yaml-linearized-gmres.csv"), "linearizedGmres", await table("mbs-yaml-linearized-gmres-wrenches.csv"));
await replay(await table("mbs-yaml-linearized-bicgstab.csv"), "linearizedBicgstab", await table("mbs-yaml-linearized-bicgstab-wrenches.csv"));
await replay(await table("mbs-yaml-projected-bb.csv"), "projectedBb", await table("mbs-yaml-projected-bb-wrenches.csv"));
await replay(await table("mbs-yaml-implicit-minres.csv"), "implicitMinres", await table("mbs-yaml-implicit-minres-wrenches.csv"));
await replay(await table("mbs-yaml-implicit-gmres.csv"), "implicitGmres", await table("mbs-yaml-implicit-gmres-wrenches.csv"));
await replay(await table("mbs-yaml-implicit-bb.csv"), "implicitBb", await table("mbs-yaml-implicit-bb-wrenches.csv"));
await replay(await table("mbs-yaml-hht-bb.csv"), "hhtBb", await table("mbs-yaml-hht-bb-wrenches.csv"));
await replay(await table("mbs-yaml-hht-apgd.csv"), "hhtApgd", await table("mbs-yaml-hht-apgd-wrenches.csv"));
// Extra C++ Newton terminations under limited GMRES budgets, by setting, model and step size.
function limitedGmresStop(s, c, r) {
    return (s === 18 && ([25, 26, 27, 28, 29, 31, 32, 33, 35, 36, 37, 39, 50].includes(c)
            || (r === 1 && [34, 38, 40].includes(c)))) ||
        (s === 21 && ((c >= 24 && c <= 40) || c === 50 || (r === 0 && c === 8)
            || (r === 1 && [0, 7, 43, 44].includes(c)))) ||
        (s === 22 && ([26, 27, 28, 29, 31, 33, 35, 36, 37, 39, 50].includes(c)
            || (r === 1 && c === 32))) ||
        (s === 23 && c === 26 && r === 1);
}

async function replay(rows, history, wrenches) {
    const linearizedKrylov = ["linearizedBicgstab", "linearizedMinres", "linearizedMinresWarm", "linearizedGmresWarm", "linearizedGmres"].includes(history);
    const forceSeed = history === "forceSeed";
    const legacy = history === "archive", warmHht = history === "warmHht";
    const [solvers, records, stops] = {
        current: [[0, 1, 2, 3, 4], 11006, 375],
        archive: [[0, 1], 208, 16],
        forceSeed: [[2, 3], 721, 101],
        warmHht: [[2, 3], 2286, 33],
        apgd: [[5, 6, 7, 8], 2355, 21],
        projectedApgd: [[5, 6, 7, 8], 2448, 0],
        projectedBb: [[9, 10, 11, 12], 2448, 0],
        projectedMinres: [[13, 14, 15, 16], 2448, 0],
        projectedMinresWarm: [[28, 29, 30, 31], 2448, 0],
        linearizedMinres: [[13, 14, 15, 16], 2448, 0],
        linearizedMinresWarm: [[28, 29, 30, 31], 2448, 0],
        linearizedGmresWarm: [[32, 33, 34, 35, 36, 37, 38], 4284, 0],
        projectedGmres: [[17, 18, 19, 20, 21, 22, 23], 4284, 0],
        linearizedGmres: [[17, 18, 19, 20, 21, 22, 23], 4284, 0],
        linearizedBicgstab: [[24, 25, 26, 27], 1938, 0],
        implicitGmres: [[17, 18, 19, 20, 21, 22, 23], 3685, 126],
        implicitMinres: [[13, 14, 15, 16], 2234, 45],
        implicitBb: [[9, 10, 11, 12], 2355, 21],
        hhtBb: [[9, 10, 11, 12], 4648, 52],
        hhtApgd: [[5, 6, 7, 8], 4616, 57],
    }[history];
    let index = 0, failures = 0, output = 0, pointLineSteps = 0;
    for (const s of solvers) for (const [m, method] of methods.entries())
        for (const [c, name] of (legacy ? cases.slice(0, 2) : cases).entries()) for (const r of [0, 1]) {
            if (forceSeed || history === "apgd" || history === "implicitBb" || history === "implicitMinres" || history === "implicitGmres") {
                if (m !== 1) continue;
            } else if (history === "projectedApgd" || history === "projectedBb" || history === "projectedMinres" || history === "projectedMinresWarm" || history === "projectedGmres") {
                if (m !== 2) continue;
            } else if (warmHht || history === "hhtApgd" || history === "hhtBb") {
                if (m !== 3 && m !== 4) continue;
            } else if (linearizedKrylov) {
                if (m !== 0) continue;
            } else if ((s === 2 && m !== 1 && m !== 2) || (s === 3 && m !== 1)) continue;
            if ((s === 0 || s === 4) && m === 4 && name === "motor_rotation_position_controller") {
                const solver = settings(s, m, r);
                await load(solver, name, false);
                for (const key of ["use_stepsize_control", "use_modified_newton"])
                    await load(solver.replace(`${key}: true`, `${key}: false`), name);
            }
            const sim = await load(settings(s, m, r), name);
            if (legacy) sim.setLegacyPsorMassFactor(true);
            if (forceSeed) sim.setLegacyEulerForceSeed(true);
            checkMethod(sim, m);
            const reported = (c === 13 || c === 14) ? await createMbsYamlParser(source, { model: modelText(name), solver: settings(s, m, r),
                simulation: scene.slice(scene.indexOf("simulation:")) }, { compiledQuirks: true }) : null;
            reported?.populate();
            if (forceSeed) reported?.setLegacyEulerForceSeed(true);
            const drive = new Drive();
            let attached;
            if (name.includes("controller")) {
                attached = await createMbsYamlParser(source, { model: modelText(name), solver: settings(s, m, r),
                    simulation: scene.slice(scene.indexOf("simulation:")) }, { compiledQuirks: true });
                attached.populate();
                if (forceSeed) attached.setLegacyEulerForceSeed(true);
                if (name.startsWith("controller_")) attached.attachLoadController(drive, "c", 0);
                else attached.attachMotorController(drive, "m", 0);
            }
            for (let step = 1; step <= (s === 27 ? 1 : 4 << r); ++step) {
                const row = rows[index++];
                assert.equal(row.length, 48);
                assert.deepEqual(row.slice(0, 4), [s, m, c, r]);
                const start = sim.state().time;
                if (attached) {
                    const x = (start < 0.002 ? 0.25 : -0.3) + 30 * (start + (r ? 5e-4 : 1e-3));
                    if (name.startsWith("controller_")) sim.setLoad("c", [x, -2 * x, 3 * x]);
                    else sim.setActuation("m", x);
                }
                if (row[4] < 0) {
                    assert.ok((s === 3 && (forceSeed || c === 50 || (c === 25 && m === 3))) ||
                        (history === "implicitBb" && s === 12 && c === 50) ||
                        (history === "implicitGmres" && limitedGmresStop(s, c, r)) ||
                        (history === "implicitMinres" && s === 14 && ([25, 26, 27, 28, 29, 31, 33, 35, 36, 37, 39, 50].includes(c)
                            || (r === 1 && [24, 43].includes(c)))) ||
                        (s === 8 && (c === 50 || (c === 25 && m === 3))) || m === 5 || (legacy && s === 1 && (m === 3 || m === 4)) ||
                        (c === 23 && [1, 3, 4].includes(m)) || (c === 24 && [3, 4].includes(m)) ||
                        (c === 25 && m === 4) || (c === 49 && [1, 3, 4].includes(m)) ||
                        (c === 50 && r === 1 && [1, 3].includes(m)));
                    assert.equal(row[4], m === 4 ? -1 : -2);
                    const state = sim.state(), constraints = sim.constraintState();
                    assert.throws(() => sim.step(), new RegExp(method));
                    if (c >= 26 || history === "implicitMinres" || history === "implicitGmres") assert.throws(() => sim.step(), new RegExp(method));
                    assert.deepEqual(sim.state(), state);
                    assert.deepEqual(sim.constraintState(), constraints);
                    if (attached) {
                        const before = attached.state();
                        const history = [drive.start, drive.elapsed, drive.calls];
                        for (let attempt = 0; attempt < 2; ++attempt) {
                            assert.throws(() => attached.step(), RangeError);
                            assert.deepEqual(attached.state(), before);
                            assert.deepEqual([drive.start, drive.elapsed, drive.calls], history);
                        }
                    }
                    ++failures;
                    break;
                }
                assert.equal(row[4], step);
                const state = sim.step();
                assert.equal(state.time, row[5]);
                if (attached) {
                    if ((m > 0 || linearizedKrylov) && start === 0.002) {
                        const before = attached.state();
                        drive.invalid = true;
                        assert.throws(() => attached.step(), RangeError);
                        drive.invalid = false;
                        assert.equal(drive.elapsed, start);
                        assert.deepEqual(attached.state(), before);
                    }
                    const result = attached.step();
                    assert.deepEqual([drive.calls, drive.start, drive.elapsed], [step, start, row[5]]);
                    assert.equal(result.time, state.time);
                    for (const [b, body] of result.bodies.entries())
                        for (const field of Object.keys(body)) assert.deepEqual(body[field], state.bodies[b][field]);
                }
                if (m) {
                    const cpp = { iterations: row[6], setups: row[7], solves: row[8] };
                    // Both starts require a seventh point-line correction at 0.5 ms.
                    if (history === "hhtApgd" && step === 1 && (s === 7 || s === 8) && name === "joint_point_line" && r === 1) {
                        ++pointLineSteps;
                        const counts = n => ({ iterations: n, setups: m === 4 ? 1 : n, solves: n });
                        assert.deepEqual(cpp, counts(7));
                    }
                    assert.deepEqual(sim.integrator().counts, cpp);
                }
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
                if (reported) {
                    reported.step();
                    const { values, violations } = reported.outputComponents().joints[0];
                    const expected = wrenches[output++];
                    assert.deepEqual(expected.slice(0, 5), row.slice(0, 5));
                    assert.equal(violations.length, gaps.length);
                    violations.forEach((x, i) => check(2, x, 36 + i));
                    assert.equal(values.length, 12);
                    values.forEach((v, i) => assert.ok(Math.abs(v - expected[5 + i]) <= bounds[3],
                        [index, method, name, "output", i, v, expected[5 + i]].join(",")));
                }
            }
        }
    assert.equal(pointLineSteps, history === "hhtApgd" ? 4 : 0);
    assert.deepEqual([index, failures], [records, stops]);
    assert.equal(rows.length, index);
    assert.equal(output, wrenches.length);
}

// One faulty rollback cannot strand an earlier controller in a trial step.
{
    const parser = await createMbsYamlParser(source, { model: modelText(cases[4]), solver: settings(0, 1, 0),
        simulation: scene.slice(scene.indexOf("simulation:")) });
    parser.populate({}, "a_");
    parser.populate({}, "b_");
    assert.deepEqual(Object.keys(parser.info()), ["hasModelData", "hasSolverData", "numInstances", "contactMethod",
        "gravity", "time", "timeStep", "firstBodies"]);
    const first = new Drive(), second = new Drive(), failure = new Error("rollback");
    second.invalid = true;
    second.rollback = () => { throw failure; };
    parser.attachMotorController(first, "m", 0);
    parser.attachMotorController(second, "m", 1);
    const before = parser.state();
    assert.throws(() => parser.step(), e => e instanceof AggregateError &&
        e.errors[0] instanceof RangeError && e.errors[1] === failure);
    assert.deepEqual(parser.state(), before);
    assert.deepEqual([first.calls, first.elapsed], [0, 0]);
}

// Sum the momentum of the locked bodies to isolate the second global force.
for (const [m, current, compiled] of [[0, 0.31, 0.28], [1, 0.31, 0.31], [2, 0.31, 0.28], [3, 0.301, 0.2968]])
    for (const [mode, expected] of [[false, current], [true, compiled]]) {
        const sim = await load(settings(0, m, 0), "controller_force_false", mode);
        const momentum = x => {
            sim.setLoad("c", [x, 0, 0]);
            const bodies = sim.step().bodies;
            return 2 * bodies[1].velocity[0] + 0.5 * bodies[2].velocity[0];
        };
        const first = momentum(0.28);
        const force = (momentum(0.31) - first) / 0.001 - 2.5 * 0.5;
        assert.ok(Math.abs(force - expected) < 1e-10, [m, mode, force]);
    }

// A finite initial command can have a non-finite slope on the next segment.
for (const name of ["motor_linear_force_data", "motor_linear_speed_data", "motor_rotation_speed_data",
    "motor_linear_position_data", "motor_rotation_position_data"]) {
    const model = modelText(name)
        .replace("[0.0055,", "[0.0005,")
        .replace("[0.03, 0.02]", "[0.0015, 1e308]");
    const sim = await parseMbsYaml(source, scene, { model, solver: settings(0, 1, 0) }, { compiledQuirks: false });
    const state = sim.state(), constraints = sim.constraintState();
    for (let attempt = 0; attempt < 2; ++attempt) {
        assert.throws(() => sim.step(), /EULER_IMPLICIT/);
        assert.deepEqual(sim.state(), state);
        assert.deepEqual(sim.constraintState(), constraints);
    }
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
for (const [c, name] of cases.entries()) {
    // Only compare when both solvers accept the C++ step.
    const accepted = { 23: [2], 24: [1, 2], 25: [1, 2, 3], 50: [1, 2, 3] };
    for (const m of accepted[c] ?? (c >= 10 ? [1, 2, 3, 4] : [3])) {
        const solve = async s => (await load(settings(s, m, 0), name, false)).step().bodies.flatMap(b => [...b.velocity, ...b.angularVelocity]);
        const direct = await solve(0);
        (await solve(1)).forEach((v, i) => assert.ok(Math.abs(v - direct[i]) < bounds[1]));
    }
}
for (const m of [1, 3]) for (const [from, to] of [
    ["1e-3", "0"], ["states: 1e-9", "states: 0"], ["multipliers: 1e-7", "multipliers: -1"],
    ["rel_tolerance: 1e-6", "rel_tolerance: -1"], ["iterations: 16", "iterations: 0"],
    ["iterations: 16", "iterations: 100001"],
]) await assert.rejects(load(settings(1, m, 0).replace(from, to), cases[0], false), new RegExp(methods[m]));
{
    const solver = settings(3, 1, 0);
    const sim = await load(solver, cases[0]);
    sim.setLegacyEulerForceSeed(true);
    assert.throws(() => sim.step(), RangeError);
    sim.setLegacyEulerForceSeed(false);
    sim.setLegacyPsorMassFactor(true);
    sim.step();
    assert.deepEqual(sim.integrator().counts, { iterations: 7, setups: 7, solves: 7 });
    const cold = await load(solver.replace("warm_start: true", "warm_start: false"), cases[0]);
    cold.step();
    assert.deepEqual(cold.integrator().counts, { iterations: 5, setups: 5, solves: 5 });
}
// Constant torque at 1 ms distinguishes APGD from direct and PSOR.
for (const [s, count] of [[0, 3], [2, 3], [5, 3], [6, 3], [7, 4], [8, 5]]) {
    const solver = settings(s, 1, 0);
    const sim = await load(solver, cases[1]);
    sim.step();
    assert.deepEqual(sim.integrator().counts, { iterations: count, setups: count, solves: count });
    if (s >= 5) {
        const ordinary = await load(solver, cases[1], false);
        checkMethod(ordinary, 1);
        ordinary.step();
    }
}
// Constant linear speed at 1 ms distinguishes BB warm starts and diagonal scaling.
for (const [s, count] of [[9, 4], [10, 4], [11, 5], [12, 6]]) {
    const solver = settings(s, 1, 0);
    const sim = await load(solver, cases[26]);
    sim.step();
    assert.deepEqual(sim.integrator().counts, { iterations: count, setups: count, solves: count });
    const ordinary = await load(solver, cases[26], false);
    checkMethod(ordinary, 1);
    ordinary.step();
}
// The same speed input with HHT requires more Newton corrections.
for (const [s, count] of [[9, 6], [10, 6], [11, 7], [12, 8]]) {
    for (const [m, setups] of [[3, count], [4, 1]]) {
        const solver = settings(s, m, 0);
        const sim = await load(solver, cases[26]);
        sim.step();
        assert.deepEqual(sim.integrator().counts, { iterations: count, setups, solves: count });
        const ordinary = await load(solver, cases[26], false);
        checkMethod(ordinary, m);
        ordinary.step();
    }
}
// Projected Euler starts both solves at zero. Budget and BB scaling affect the
// velocity and the stored reaction, independent of the warm-start flag.
for (const [solvers, speed, reaction] of [
    [[5, 6], 0.026159335243541748, -148.68132951291636],
    [[7, 8], 0.02649232207635102, -148.01535584729783],
    [[9], 0.026159335243573834, -148.68132951285222],
    [[10, 11], 0.026159468487612025, -148.68106302477582],
    [[12], 0.026166452692759995, -148.66709461447988],
]) for (const s of solvers) {
    // Zero arm spin keeps the COM and reference frame velocities equal.
    const model = modelText("joint_lock").replace("initial_angular_velocity: [0.3, -0.1, 0.2]", "initial_angular_velocity: [0, 0, 0]");
    const sim = await parseMbsYaml(source, scene, { model, solver: settings(s, 2, 0) });
    checkMethod(sim, 2);
    assert.ok(Math.abs(sim.step().bodies[1].velocity[0] - speed) <= bounds[1]);
    assert.deepEqual(sim.integrator().counts, { iterations: 1, setups: 2, solves: 2 });
    assert.ok(Math.abs(sim.constraintState().reactions[0] - reaction) <= bounds[3]);
}
// Warm 15-iteration APGD needs two more corrections on the lock.
for (const [s, iterations] of [[5, 8], [6, 8], [7, 8], [8, 10]]) {
    for (const [m, setups] of [[3, iterations], [4, 1]]) {
        const solver = settings(s, m, 0);
        const ordinary = await load(solver, cases[0], false);
        checkMethod(ordinary, m);
        ordinary.step();
        const sim = await load(solver, cases[0]);
        sim.step();
        assert.deepEqual(sim.integrator().counts, { iterations, setups, solves: iterations });
    }
}
for (const [warm, count] of [[false, 9], [true, 13]]) {
    const solver = settings(3, 3, 0).replace("warm_start: true", `warm_start: ${warm}`);
    const ordinary = await load(solver, cases[0], false);
    checkMethod(ordinary, 3);
    ordinary.step();
    const sim = await load(solver, cases[0], true);
    sim.step();
    assert.deepEqual(sim.integrator().counts, { iterations: count, setups: count, solves: count });
}
// Exercise both fixed sides and public body IDs with a passive moving body.
for (const [a, b, speed] of [["ground", "tip", -1.5], ["tip", "ground", 1.5]]) {
    const motor = section("motor_linear_speed_constant")
        .replace("body1: tip", `body1: ${a}`).replace("body2: arm", `body2: ${b}`)
        .replace("[0.4, 0.12, 0.33]", "[0, 0, 0]").replace("[0.3, 1, 0.2]", "[1, 0, 0]");
    for (const order of [["tip", "ground", "free"], ["free", "tip", "ground"]]) {
        let model = head.split("    - name: ground")[0];
        for (const name of order) {
            model += `    - name: ${name}\n      location: [0, 0, 0]\n`;
            model += name === "ground" ? "      fixed: true\n" : "      mass: 2\n      inertia:\n        moments: [1, 1, 1]\n";
            if (name === "free") model += "      initial_linear_velocity: [0.25, 0, 0]\n";
        }
        for (const m of [0, 1, 2]) {
            const sim = await parseMbsYaml(source, scene.replace("[0.5, -1, -9.81]", "[0, 0, 0]"),
                { model: model + motor, solver: settings(20, m, 1) }, { compiledQuirks: true });
            const state = sim.step();
            const expected = { tip: speed, free: 0.25, ground: 0 };
            order.forEach((name, id) => assert.ok(Math.abs(state.bodies[id].velocity[0] - expected[name]) <= bounds[1]));
        }
    }
}
{
    const solver = settings(24, 0, 0);
    for (const [id, expected] of [[24, 0.029108026929896946], [27, 0.10049999999999794]]) {
        const sim = await load(settings(id, 0, 0), cases[0]);
        sim.step();
        assert.ok(Math.abs(sim.state().bodies[1].velocity[0] - expected) <= bounds[1]);
    }
    for (const m of [1, 2, 3]) await assert.rejects(load(settings(24, m, 0), cases[0], false), /BICGSTAB/);
    await assert.rejects(load(solver + "  warm_start: true\n", cases[0]), /cold start/);
    for (const invalid of [solver.replace("iterations: 100", "iterations: 0"),
        solver.replace("iterations: 100", "iterations: 100001"), solver + "  tolerance: -1\n"])
        await assert.rejects(load(invalid, cases[0], false), /BICGSTAB/);
    await assert.rejects(load(solver, "bushing_lock"), /bushings/);
    const collision = await read("mbs-build-compound-model.yaml");
    await assert.rejects(parseMbsYaml(source, scene, { model: collision, solver }), /BICGSTAB.*contact/);
}
// A centered lock with a unit X velocity breaks down after one BiCGSTAB update.
{
    const lock = section("joint_lock").replace("[0.4, 0.12, 0.33]", "[0, 0, 0]");
    const model = head.split("    - name: ground")[0] + `    - name: arm
      location: [0, 0, 0]
      initial_linear_velocity: [1, 0, 0]
      mass: 1
      inertia:
        moments: [1, 1, 1]
    - name: tip
      location: [0, 0, 0]
      fixed: true
` + lock;
    const sim = await parseMbsYaml(source, scene.replace("[0.5, -1, -9.81]", "[0, 0, 0]"),
        { model, solver: settings(24, 0, 0) }, { compiledQuirks: true });
    const before = sim.state(), rows = sim.constraintState();
    for (let i = 0; i < 2; i++) {
        assert.throws(() => sim.step(), /EULER_IMPLICIT_LINEARIZED/);
        assert.deepEqual(sim.state(), before);
        assert.deepEqual(sim.constraintState(), rows);
    }
}
// The GMRES budget changes the returned iterate, while the motor frames are fixed.
{
    const minres = await load(settings(13, 0, 1), "motor_linear_speed_constant");
    const control = await load(settings(18, 0, 1), "motor_linear_speed_constant");
    const model = await load(settings(17, 0, 1), "motor_linear_speed_constant");
    assert.deepEqual(model.constraintState(), minres.constraintState());
    assert.deepEqual(model.constraintState(), control.constraintState());
    control.step();
    model.step();
    assert.notDeepEqual(model.constraintState(), control.constraintState());
}
for (const [s, vx] of [[13, 0.02910802692989692], [14, 0.03397951025167981],
    [17, 0.029108026929896953], [18, 0.036134145795467434]]) {
    for (const m of [0, 2]) {
        const sim = await load(settings(s, m, 0), cases[0]);
        sim.step();
        assert.ok(Math.abs(sim.state().bodies[1].velocity[0] - vx) <= bounds[1]);
    }
}
// Projected Euler clears both multiplier guesses, and the position guess.
for (const [s, expected] of [
    [14, [0.03397951025167981, 0.027837558367015167]],
    [29, [0.03203434290036614, 0.029068805022080708]],
]) {
    const solver = settings(s, 2, 0);
    const sim = await load(solver, cases[0]);
    for (const vx of expected) {
        sim.step();
        assert.ok(Math.abs(sim.state().bodies[1].velocity[0] - vx) <= bounds[1]);
    }
    (await load(solver, cases[0], false)).step();
}
// The second linearized solve also uses the previous reaction impulse.
for (const [s, expected] of [
    [14, [0.03397951025167981, 0.018011525101491458]],
    [29, [0.03203434290036614, 0.02483051872650139]],
    [18, [0.036134145795467434, 0.01874167778926152]],
    [33, [0.0320340479031022, 0.02465556956265282]],
]) {
    const solver = settings(s, 0, 0);
    const sim = await load(solver, cases[0]);
    for (const vx of expected) {
        sim.step();
        assert.ok(Math.abs(sim.state().bodies[1].velocity[0] - vx) <= bounds[1]);
    }
    (await load(solver, cases[0], false)).step();
}
for (const [s, kind, contact] of [[13, 0, /MINRES.*contact/], [28, 0, /MINRES.*contact/], [28, 2, /collision geometry requires linearized Euler/],
    [17, 0, /GMRES.*contact/], [32, 0, /GMRES.*contact/]]) {
    const solver = settings(s, kind, 0);
    await assert.rejects(load(solver, "bushing_lock"), /bushings/);
    const collision = await read("mbs-build-compound-model.yaml");
    await assert.rejects(parseMbsYaml(source, scene, { model: collision, solver }), contact);
    const cables = await read("mbs-yaml-node-pair.yaml");
    await assert.rejects(parseMbsYaml(source, scene, { model: cables, solver }), /finite elements/);
}
for (const [s, r, count] of [[13, 0, 5], [13, 1, 4], [14, 0, 10], [14, 1, 11], [17, 0, 5], [17, 1, 4], [18, 0, 9], [18, 1, 9], [21, 0, 14]]) {
    const solver = settings(s, 1, r);
    const sim = await load(solver, cases[0]);
    sim.step();
    assert.deepEqual(sim.integrator().counts, { iterations: count, setups: count, solves: count });
    (await load(solver, cases[0], false)).step();
}
for (const solver of [settings(13, 1, 0), settings(17, 1, 0)]) {
    await assert.rejects(load(solver, "bushing_lock"), /bushings/);
    for (const [file, reason] of [["mbs-build-compound-model.yaml", /collision/], ["mbs-yaml-node-pair.yaml", /finite elements/]])
        await assert.rejects(parseMbsYaml(source, scene, { model: await read(file), solver }), reason);
}
for (const [full, m, method] of [[13, 3, /MINRES/], [17, 3, /GMRES/]])
    await assert.rejects(load(settings(full, m, 0), cases[0], false), method);
for (const [full, kind, method] of [[13, 0, /MINRES/], [28, 0, /MINRES/], [13, 1, /MINRES/], [13, 2, /MINRES/], [28, 2, /MINRES/], [17, 0, /GMRES/], [32, 0, /GMRES/], [17, 1, /GMRES/], [17, 2, /GMRES/]]) {
    const solver = settings(full, kind, 0);
    if (kind === 1 || (kind === 2 && full === 17))
        await assert.rejects(load(solver + "  warm_start: true\n", cases[0]), /cold start/);
    for (const invalid of [solver.replace("iterations: 100", "iterations: 0"),
        solver.replace("iterations: 100", "iterations: 100001"), solver + "  tolerance: -1\n"])
        await assert.rejects(load(invalid, cases[0], false), method);
}
assert.equal((await load(settings(4, 3, 0), "bushing_lock", false)).step().time, 1e-3);
{
    await assert.rejects(load(settings(4, 0, 0), "bushing_lock"), /EULER_IMPLICIT_LINEARIZED.*bushings/);
    const collision = await read("mbs-build-compound-model.yaml");
    await assert.rejects(parseMbsYaml(source, scene, { model: collision, solver: settings(4, 0, 0) }),
        /SPARSE_QR.*collision geometry/);
    const lock = section("joint_lock");
    const duplicate = lock.replace("  joints:\n", "").replace("name: j", "name: duplicate");
    const model = head + lock + duplicate;
    for (const m of [0, 1]) {
        await assert.rejects(parseMbsYaml(source, scene, { model, solver: settings(4, m, 0) }),
            /SPARSE_QR.*full-rank/);
        const solve = async s => {
            const sim = await load(settings(s, m, 0), "joint_lock");
            sim.step();
            return sim.constraintState().reactions;
        };
        assert.notDeepEqual(await solve(0), await solve(4));
    }
}
{
    const model = head + section("joint_lock").replace("body1: arm", "body1: ground");
    const sim = await parseMbsYaml(source, scene, { model, solver: settings(4, 0, 0) }, { compiledQuirks: true });
    const [, arm, tip] = sim.step().bodies;
    assert.ok(Math.hypot(...tip.velocity) <= bounds[1]);
    assert.ok(Math.hypot(...tip.angularVelocity) <= bounds[1]);
    // The three signed reaction components equal the free tip momentum divided by dt.
    const reaction = sim.constraintState().reactions;
    [-0.3 + 0.0005, 0.1 - 0.001, 0.2 - 0.00981].forEach((v, i) =>
        assert.ok(Math.abs(reaction[i] - 0.5 * v / 1e-3) <= bounds[3]));
    const free = [0.1 + 0.0005, -0.2 - 0.001, 0.05 - 0.00981];
    assert.ok(Math.hypot(...arm.velocity.map((x, i) => x - free[i])) <= bounds[1]);
}
console.log("MBS YAML integrators, pose, velocity, gap, multiplier errors", worst);
