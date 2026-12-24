// Replays timestepper-user.sh through the Wasm module with the tolerances of timestepper_user.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createStaticSolver, createTimestepper } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const load = name => readFile(new URL(name, import.meta.url), "utf8");
const STATES = 1e-10, FORCES = 1e-9;
class Row {
    constructor(values) { this.values = values; this.at = 1; }
    next() { return this.values[this.at++]; }
    flag() { return this.next() !== 0; }
    list(n, read = () => this.next()) { return Array.from({ length: n }, read); }
    end(what) { assert.equal(this.at, this.values.length, what); }
}
const number = s => (s === "-nan" || s === "nan" ? NaN : s === "inf" ? Infinity : s === "-inf" ? -Infinity : Number(s));
const table = (await load("timestepper-user.csv")).trim().split("\n").map(l => l.split(",").map(number));
const rows = kind => table.filter(l => l[0] === kind).map(l => new Row(l));
const text = Object.fromEntries((await load("timestepper-user.txt")).split("@@ ").slice(1)
    .map(s => [s.slice(0, s.indexOf("\n")), s.slice(s.indexOf("\n") + 1)]));

const systems = rows(0).map(l => {
    l.next();
    const n = l.next(), masses = l.list(n);
    const links = l.list(l.next(), () => {
        const [first, second, stiffness, cubic, damping] = l.list(5);
        return { first, ...(second < 0 ? {} : { second }), stiffness, cubic, damping };
    });
    const loads = l.list(l.next(), () => {
        const [coordinate, constant, amplitude, angularFrequency] = l.list(4);
        return { coordinate, constant, amplitude, angularFrequency };
    });
    const constraints = l.list(l.next(), () => {
        const kind = l.next(), terms = l.list(l.next(), () => l.list(2)), [a, b] = l.list(2);
        return [{ type: "position", terms, offset: a, rate: b }, { type: "distance", coordinates: terms.map(t => t[0]), length: a },
            { type: "velocity", terms, speed: a }][kind];
    });
    const position = l.list(n), velocity = l.list(n);
    l.end("system");
    return { masses, links, loads, constraints, position, velocity };
});

let count = 0, worst = 0;
function close(got, expected, tolerance, what) {
    assert.equal(got.length, expected.length, what);
    const size = expected.reduce((m, v) => Math.max(m, Math.abs(v)), 1);
    got.forEach((v, k) => {
        const error = Math.abs(v - expected[k]) / size;
        assert.ok(error <= tolerance, `${what}: ${got} and ${expected}`);
        count++;
        worst = Math.max(worst, error);
    });
}
function sameText(got, expected, what) {
    const split = s => s.split("\n").flatMap(l => [...l.split(/[ =,();]/), "\n"]);
    const a = split(got), b = split(expected), value = s => (/^[-+.\d]/.test(s) ? Number(s.replace(/\.+$/, "")) : NaN);
    let label = "";
    a.forEach((word, k) => {
        const x = value(word), y = value(b[k] ?? "");
        if (Number.isFinite(x) && Number.isFinite(y)) {
            const correction = ["|Ds|", "|Dl|", "|Ds|_WRMS", "|Dl|_WRMS"].includes(label);
            const noise = label === "rate" ? Infinity : correction ? (x < 1 && y < 1 ? 1 : 0.1) : 1e-10;
            assert.ok(Math.abs(x - y) <= 1e-4 * Math.abs(y) + noise, `${what} after ${label}: ${word} and ${b[k]}`);
        } else if (label !== "rate") assert.equal(word, b[k], what);
        if (word && !Number.isFinite(x)) label = word;
    });
    assert.equal(a.length, b.length, what);
}

const types = text.types.trim().split("\n");
for (const l of rows(1)) {
    const run = l.next(), system = systems[l.next()], index = l.next(), type = types[index], dt = l.next();
    const what = `run ${run} ${type}`, stepper = await createTimestepper(module, { type, system, ...(index === 13 ? { recoverySpeed: 0.5 } : {}) });
    stepper.setVerbose(true);
    const jacobianUpdate = ["EVERY_ITERATION", "EVERY_STEP", "NEVER", "AUTOMATIC"][l.next()];
    const maxIterations = l.next(), relativeTolerance = l.next(), stateTolerance = l.next();
    stepper.setControls({ jacobianUpdate, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance: stateTolerance,
        acceptTerminated: l.flag(), stepControl: l.flag() });
    const penalty = l.next(), clamp = l.next(), steps = l.next();
    if (penalty >= 0) stepper.setConstraintsAsPenalty(penalty);
    if (clamp >= 0) stepper.setRecoverySpeed(clamp);
    const n = system.masses.length, m = system.constraints.length;
    let log = "", ok = true, forces = FORCES;
    for (let step = 0; step < steps; step++) {
        if (step === 2) stepper.setModified(true);
        const before = stepper.integrable(), done = stepper.advance(dt);
        log += stepper.log();
        ok = l.flag();
        assert.equal(done, ok, what);
        const state = stepper.integrable();
        if (!ok) {
            assert.deepEqual(state, before);
            break;
        }
        const c = stepper.counts(), h = index === 12 ? c.stepSize : dt;
        forces = Math.max(FORCES, 4 * Number.EPSILON / (h * h));
        close([state.time], l.list(1), STATES, what);
        close(state.position, l.list(n), STATES, what);
        close(state.velocity, l.list(n), STATES, what);
        close(state.acceleration, l.list(n), forces, what);
        close(state.multipliers, l.list(m), forces, what);
        assert.deepEqual([...c.step, ...c.total, c.terminated], l.list(7), what);
        l.next();
        const [stepSize, successes] = l.list(2);
        if (index >= 6 && index < 13) {
            close([c.stepSize], [stepSize], STATES, what);
            assert.equal(c.successfulSteps, successes, what);
        }
        assert.equal(state.steps, step + 1);
    }
    if (ok) {
        assert.equal(stepper.time(), stepper.integrable().time);
        if ([0, 3, 4].includes(index)) {
            close(stepper.state(), l.list(2 * n), STATES, what);
            close(stepper.stateDt(), l.list(2 * n), FORCES, what);
        } else {
            close(stepper.statePos(), l.list(n), STATES, what);
            close(stepper.stateVel(), l.list(n), STATES, what);
            if (index < 6 || index > 10) close(stepper.stateAcc(), l.list(n), forces, what);
        }
        close(stepper.lagrangeMultipliers(), l.list(m), forces, what);
    }
    l.end(what);
    sameText(log, text[`1 ${run}`], what);
}

for (const l of rows(2)) {
    const run = l.next(), source = systems[l.next()], kind = l.next(), maxIterations = l.next(), residual = l.flag();
    const [relativeTolerance, absoluteTolerance, steps, delay, growth, damping] = l.list(6);
    const constraints = source.constraints.map(c => (kind > 0 && c.type === "velocity" ? { type: "position", terms: [[3, 1]], offset: 0.05, rate: 0.25 } : c));
    const solver = await createStaticSolver(module, { type: ["linear", "nonlinear", "rheonomic", "automaticRheonomic", "incremental"][kind],
        system: { ...source, constraints }, maxIterations, steps, damping, adaptive: delay < 0 ? null : { delay, growth },
        test: residual ? "residual" : "correction", relativeTolerance, absoluteTolerance, verbose: true, compiledQuirks: true });
    const n = source.masses.length, what = `static ${run}`;
    const motion = { velocity: source.masses.map((_, i) => 0.1 * (i + 1)), acceleration: source.masses.map((_, i) => 0.5 - 0.3 * i) };
    const report = solver.solve(kind === 2 ? motion : {}), state = solver.integrable();
    close(state.position, l.list(n), STATES, what);
    close(report.multipliers, l.list(constraints.length), FORCES, what);
    close(state.velocity, l.list(n), FORCES, what);
    close(state.acceleration, l.list(n), 1e-6, what);
    assert.equal(state.steps, l.next());
    l.end(what);
    sameText(solver.log(), text[`2 ${run}`], what);
    if (kind > 0 && kind < 4) assert.equal(report.converged, solver.log().includes("+++"));
}

const exits = ["NOT_CONVERGED", "SUCCESS", "ABSTOL_RESIDUAL", "RELTOL_UPDATE", "ABSTOL_UPDATE"];
for (const l of rows(3)) {
    const what = `assembly ${l.next()}`, source = systems[l.next()], level = l.next();
    const [dt, maxIterations, relativeToleranceUpdate, absoluteToleranceUpdate, absoluteToleranceResidual, biasInterval] = l.list(6);
    const position = source.position.map((x, i) => x + (i === 0 ? 0.03 : 0)), velocity = source.velocity.map((v, i) => v + (i === 1 ? 0.2 : 0));
    const solver = await createStaticSolver(module, { type: "linear", system: { ...source, position, velocity } });
    const report = solver.assemble(level, { dt, maxIterations, relativeToleranceUpdate, absoluteToleranceUpdate, absoluteToleranceResidual, biasInterval });
    assert.deepEqual([report.exit, report.iterations], [exits[l.next()], l.next()], what);
    const n = position.length, state = solver.integrable();
    close(state.position, l.list(n), STATES, what);
    close(state.velocity, l.list(n), STATES, what);
    close(state.acceleration, l.list(n), 1e-7, what);
    close(report.multipliers, l.list(source.constraints.length), 1e-7, what);
    l.end(what);
}

// Derivatives, archives, refused inputs.
{
    const system = systems[1], stepper = await createTimestepper(module, { type: "EULER_EXPLICIT_II", system });
    stepper.advance(0.01);
    const { velocity, acceleration } = stepper.integrable();
    assert.deepEqual(stepper.stateGatherDerivative(), [...velocity, ...acceleration]);
    stepper.setIntegrable(systems[0]);
    assert.deepEqual(stepper.integrable().position, systems[0].position);
    assert.deepEqual(stepper.statePos(), []);
    const custom = await createTimestepper(module, { type: "CUSTOM", system }), json = await load("timestepper-user.json");
    custom.readArchive(json);
    assert.ok(custom.isVerbose());
    assert.deepEqual(JSON.parse(custom.archiveJSON()), JSON.parse(json));
    assert.throws(() => stepper.readArchive(json));
    for (const bad of [() => stepper.advance(0), () => stepper.advance(NaN), () => stepper.setControls({ maxIterations: 0 }),
        () => stepper.setControls({ minStep: -1 }), () => stepper.setControls({ speed: 1 }), () => stepper.setConstraintsAsPenalty(-2),
        () => stepper.setInternalState(0, 0), () => stepper.setIntegrable({ masses: [0] })]) assert.throws(bad);
    for (const bad of [{ type: "EULER" }, { type: "HHT", alpha: 0.2 }, { type: "NEWMARK", beta: 0 }, { type: "HHT", system: { masses: [1], links: [{ first: 1 }] } },
        { system: { masses: new Array(513).fill(1) } }]) await assert.rejects(createTimestepper(module, { system, ...bad }));
    await assert.rejects(createStaticSolver(module, { type: "modal", system }));
    await assert.rejects(createStaticSolver(module, { system, absoluteTolerance: 0 }));
    const solver = await createStaticSolver(module, { type: "rheonomic", system: systems[0] });
    assert.throws(() => solver.solve({ velocity: [1] }));
    assert.throws(() => solver.assemble(8));
}
console.log(`timestepper_user.mjs: ${count} values, largest error ${worst}`);
