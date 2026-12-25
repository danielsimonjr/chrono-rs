// Replays src/tests/rust/multicore-run.sh through createMulticoreSystem and
// createMulticoreSmcSystem (the native replay is multicore_run.rs): the
// timers of a step, the thread counts, the contact container, the levels of
// MULTICORE_LOGGING_LEVELS; then a clock that fails or uses the system.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { MULTICORE_LOGGING_LEVELS, createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("multicore-run.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const kind = k => rows.filter(r => r[0] === k);
// Largest absolute difference of a time, s.
const TOL = 1e-15;
const NAMES = ["step", "update", "collision", "advance", "ChIterativeSolverMulticore_Setup", "ChIterativeSolverMulticore_Matrices",
    "ChIterativeSolverMulticore_Solve", "ChIterativeSolverMulticore_Stab", "ChIterativeSolverMulticoreSMC_ProcessContact"];

async function create(smooth, contact, gear, compiledQuirks = false) {
    const options = { bodies: [
        { mass: 1, inertia: [1, 1, 1], position: [0, 0, 0], fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1] }] },
        { mass: 1, inertia: [1, 1, 1], position: [0, 0, contact ? .0999 : 1], shapes: [{ type: "sphere", size: [.1] }] }] };
    const sim = await (smooth ? createMulticoreSmcSystem : createMulticoreSystem)(wasm, { ...options, compiledQuirks });
    if (gear) {
        for (let k = 0; k < 2; ++k) sim.addShaft({ inertia: 1 });
        sim.addShaftLink({ type: "gear", shafts: [0, 1], ratio: 2 });
    }
    return sim;
}
// k^2 ms at reading k.
const squares = () => {
    let k = 0n;
    return () => ++k * k * 1000000n;
};

{
    const { none, info, trace, warning, error } = MULTICORE_LOGGING_LEVELS;
    assert.deepEqual([none, info, trace, warning, error], kind(0)[0].slice(1));
}

assert.equal(kind(1).length, 12);
for (let scene = 0; scene < 6; ++scene) {
    const sim = await create(scene > 2, scene !== 0 && scene !== 3, [1, 2, 5].includes(scene));
    if (scene === 2) sim.step(1e-3);
    for (const [, , k, ...expected] of kind(1).filter(r => r[1] === scene)) {
        // The second step has a clock: the same runs.
        if (k === 2) sim.setClock(squares());
        const out = scene === 2 ? sim.solveSystem(1e-3) : sim.step(scene > 2 ? 1e-4 : 1e-3);
        assert.deepEqual(NAMES.map(name => sim.timerRuns(name)), expected.slice(0, 9), `scene ${scene}`);
        assert.equal(out.contacts, expected[9]);
        assert.equal(sim.bilateralImpulses().length, expected[10]);
        assert.equal(sim.timers().setup, expected[11]);
        assert.equal(sim.timers().step > 0, k === 2);
    }
    assert.equal(sim.timerRuns("none"), 0);
}

const [smoothText, plainText] = (await read("multicore-run.txt")).split("==========\n");
const state = sim => JSON.stringify([sim.timers(), sim.stepStats(), sim.shafts()]);
for (const smooth of [false, true]) {
    const [sim, plain] = [await create(smooth, true, true), await create(smooth, true, true)];
    const dt = smooth ? 1e-4 : 1e-3;
    sim.setClock(squares());
    assert.deepEqual(sim.step(dt), plain.step(dt));
    assert.equal(sim.stepStats(), smooth ? smoothText : plainText);
    const expected = { step: 483, advance: 261, collision: 65, collisionBroad: 11, collisionNarrow: 15, setup: 0, update: 46,
        ...(smooth ? { lsSolve: 0, lsSetup: 27, jacobian: 31, stabilization: 35, processContact: 23 }
            : { lsSolve: 99, lsSetup: 23, jacobian: 27, stabilization: 33, processContact: 0 }) };
    const got = sim.timers();
    assert.deepEqual(Object.keys(got).sort(), Object.keys(expected).sort());
    for (const [name, ms] of Object.entries(expected)) assert(Math.abs(got[name] - ms * 1e-3) <= TOL, name);

    // A clock that throws, gives no time or uses the system ends the step
    // with the system as before it.
    const before = state(sim);
    const after = n => {
        const good = squares();
        let k = 0;
        return bad => () => ++k < n ? good() : bad();
    };
    for (const n of [1, 7, 22]) {
        for (const bad of [() => { throw new RangeError("clock"); }, () => 5, () => -1n, () => sim.timers(), () => sim.step(dt)]) {
            sim.setClock(after(n)(bad));
            assert.throws(() => sim.step(dt), RangeError);
            assert.equal(state(sim), before);
        }
    }
    sim.setClock(squares());
    assert.throws(() => sim.step(-1), RangeError);
    assert.throws(() => sim.setClock(5), RangeError);
    assert.equal(state(sim), before);
    // The default clock, then none; the states follow the plain system.
    sim.setClock();
    assert.deepEqual(sim.step(dt), plain.step(dt));
    assert(sim.timers().step >= sim.timers().advance);
    sim.setClock(null);
    assert.deepEqual(sim.step(dt), plain.step(dt));
    assert.equal(sim.timers().step, 0);

    assert.equal(kind(2).length, 1040);
    for (let run = 0; run < 4; ++run) {
        const tuned = await create(smooth, false, false);
        assert.equal(tuned.threads().tuning, null);
        assert.throws(() => tuned.recomputeThreads(1), RangeError);
        const part = kind(2).slice(260 * run, 260 * run + 260);
        const [, min, max] = part[0];
        tuned.enableThreadTuning(min, max);
        for (const [, , , call, seconds, current, team] of part) {
            tuned.recomputeThreads(seconds);
            const t = tuned.threads();
            assert.deepEqual([t.current, t.team, t.tuning], [current, team, [min, max]], `call ${call}`);
        }
        const kept = JSON.stringify(tuned.threads());
        for (const limits of [[0, 4], [5, 4], [1.5, 4]]) assert.throws(() => tuned.enableThreadTuning(...limits), RangeError);
        for (const seconds of [-1, NaN, Infinity]) assert.throws(() => tuned.recomputeThreads(seconds), RangeError);
        assert.equal(JSON.stringify(tuned.threads()), kept);
    }
    assert.equal(kind(3).length, 4);
    for (const [, a, b, c, chrono, collision, eigen, team] of kind(3)) {
        plain.setNumThreads(a, b, c);
        assert.deepEqual(plain.threads(), { chrono, collision, eigen, team, current: 2, tuning: null });
    }
    assert.throws(() => plain.setNumThreads(2 ** 31), RangeError);

    const cases = kind(4).filter(r => r[1] === Number(smooth));
    assert.equal(cases.length, 5);
    for (const [[, , c, ...compiled], quirks] of cases.flatMap(r => [[r, false], [r, true]])) {
        const target = await create(smooth, true, false, quirks);
        const calls = [0, 0];
        const container = (k, contactMethod) => ({ contactMethod, callback: () => { ++calls[k]; } });
        const [own, other] = smooth ? ["SMC", "NSC"] : ["NSC", "SMC"];
        assert.equal(target.setContactContainer(container(0, own)), true);
        if (c === 1) assert.equal(target.setContactContainer(container(1, own)), true);
        if (c === 2) assert.equal(target.setContactContainer(container(1, other)), false);
        if (c > 2) assert.equal(target.setContactContainer({ contactMethod: c === 3 ? own : other }), c === 3);
        target.step(1e-3);
        // By default the callback comes from the container in use. In C++ every container registers its own in the
        // system (ChContactContainerMulticore.h:44).
        assert.deepEqual(calls, quirks ? compiled : [[1, 0], [0, 1], [1, 0], [0, 0], [1, 0]][c], `case ${c}`);
        assert.throws(() => target.setContactContainer({ contactMethod: "none" }), RangeError);
    }
}

// A new system ends a timed step of the old one, which does not come back in its place.
{
    const raw = (await WebAssembly.instantiate(wasm)).exports;
    for (const smooth of [false, true]) {
        const make = smooth ? raw.multicore_smc_system_create : raw.multicore_nsc_create;
        make(false);
        assert.equal(raw.multicore_system_begin_timed(smooth, 1e-3, true), 1);
        assert.equal(raw.multicore_system_resume_timed(0n), 0);
        make(false);
        assert.equal(raw.multicore_system_resume_timed(1n), -1);
        assert.equal(raw.multicore_system_cancel_timed(), 0);
        assert.equal(raw.multicore_system_threads(smooth), 7);
        // The step of the other system goes on.
        assert.equal(raw.multicore_system_begin_timed(smooth, 1e-3, true), 1);
        (smooth ? raw.multicore_nsc_create : raw.multicore_smc_system_create)(false);
        assert.equal(raw.multicore_system_resume_timed(0n), 0);
        assert.equal(raw.multicore_system_cancel_timed(), 1);
        assert.equal(raw.multicore_system_threads(smooth), 7);
    }
}

// The memory of a timed step: the most bodies, 16384 spheres in a layer,
// and the most contacts of an NSC step, 2048 boxes on a floor.
const spheres = Array.from({ length: 16384 }, (_, i) => ({
    position: [.3 * (i % 128), .3 * Math.floor(i / 128), 0], shapes: [{ type: "sphere", size: [.1] }] }));
const boxes = [{ fixed: true, shapes: [{ type: "box", size: [60, 60, .1], position: [0, 0, -.1] }] },
    ...Array.from({ length: 2048 }, (_, i) => ({
        mass: 1, inertia: [.01, .01, .01], position: [(i % 64) * .5 - 16, Math.floor(i / 64) * .5 - 16, .1],
        shapes: [{ type: "box", size: [.1, .1, .1] }] }))];
const mib = [];
for (const [create, options, contacts] of [
    [createMulticoreSystem, { bodies: spheres, iterations: { sliding: 5 } }, 0],
    [createMulticoreSmcSystem, { bodies: spheres }, 0],
    [createMulticoreSystem, { envelope: .005, bins: [64, 64, 1], bodies: boxes, iterations: { sliding: 5 } }, 8192],
]) {
    const sim = await create(wasm, options);
    sim.setClock(squares());
    // The second step runs beside the records of the first.
    for (let k = 0; k < 2; ++k) assert.equal(sim.step(1e-3).contacts, contacts);
    mib.push(sim.memory() / 2 ** 20);
    assert(mib.at(-1) < 96, `${mib.at(-1)} MiB`);
}
console.log(`multicore run: 12 timed steps, 1040 tuning calls, 4 thread counts and ${kind(4).length} containers match C++; largest timed steps in ${mib.map(m => m.toFixed(1)).join(", ")} MiB`);
