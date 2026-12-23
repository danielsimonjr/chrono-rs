// Replays fsi-coupling.csv (ChFsiSystem::DoStepDynamics compiled from the REAL ChFsiSystem.cpp, ChFsiInterface.cpp and
// ChFsiFluidSystem.cpp with a stub fluid, src/tests/rust/fsi-coupling.sh) through createFsiSpringCoupling, with the
// cases and the tolerance of fsi_coupling.rs (case 7 registers an MBDCallback that takes one multibody step of the whole
// coupling step: registerMbdCallback, whose JavaScript function returns the multibody sub-steps of each coupling step;
// case 8 keeps the gravity delay of the compiled C++ through setCompiledQuirks(true)): |value - reference| at most
// 1e-11 max(1, |reference|) for the body states,
// accelerations, accumulated loads and the fluid clock; the fluid step counts are exact.
// Usage: node fsi_coupling.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFsiSpringCoupling } from "../web/chrono.mjs";

const TOLERANCE = 1e-11;
const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("fsi-coupling.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
// Scheme, fluid step, multibody step, coupling step, steps, short step in place of step 5 (fsi-coupling.sh).
const CASES = [["concurrent", 1e-3, 1e-3, 1e-3, 20, 0], ["sequential", 1e-3, 1e-3, 1e-3, 20, 0], ["concurrent", 4e-4, 3e-4, 1e-3, 20, 0],
    ["sequential", 4e-4, 3e-4, 1e-3, 20, 2e-10], ["sequential", 3e-4, 4e-4, 1e-3, 20, 3.5e-10], ["concurrent", 5e-7, 1e-4, 1e-4, 20, 0],
    ["sequential", 1e-3, 1e-3, 1e-3, 20, 0], ["concurrent", 4e-4, 3e-4, 1e-3, 20, 0], ["concurrent", 4e-4, 3e-4, 1e-3, 20, 0]];
// The frame acceleration of cases 6 and 7: ChFunctionSine(2, 3, 0.4, 0.5) along (1, 1, 0).
const FRAME = { direction: [1, 1, 0], amplitude: 2, frequency: 3, phase: 0.4, shift: 0.5 };
let largest = 0, overall = 0;
const close = (got, expected, what) => {
    const error = Math.abs(got - expected);
    assert.ok(error <= TOLERANCE * Math.max(1, Math.abs(expected)), `${what}: ${got} against ${expected}`);
    largest = Math.max(largest, error);
};
const close3 = (got, expected, what) => got.forEach((g, k) => close(g, expected[k], `${what}[${k}]`));
// Each case twice: as created, then on the clock of the caller (a stage per call) with the fluid and the multibody system
// of the case attached to a coupling that was created with others.
for (const timed of [false, true]) for (const [id, [scheme, stepCfd, stepMbd, h, steps, short]] of CASES.entries()) {
    largest = 0;
    const mine = rows.filter(r => r[0] === id);
    assert.equal(mine.length, 2 * (steps + 1), `rows of case ${id}`);
    const masses = [2, 3.5], inertia = [[0.02, 0.03, 0.04], [0.05, 0.04, 0.06]];
    const anchors = [[0.1, -0.2, 0.25], [-0.3, 0.1, 0.5]];
    const fluid = { k: 50, c: 3, ma: 0.2, kr: 0.07, mr: 0.002, axis: [0.3, -0.2, 0.1] };
    const bodies = [0, 1].map(i => ({ mass: masses[i], inertia: inertia[i], pos: mine[i].slice(4, 7), rot: mine[i].slice(7, 11),
        velocity: mine[i].slice(11, 14), angularVelocity: mine[i].slice(14, 17), anchor: anchors[i] }));
    const other = { mass: 9, inertia: [1, 1, 1], pos: [7, 7, 7], rot: [1, 0, 0, 0], velocity: [1, 1, 1], anchor: [5, 5, 5] };
    const run = await createFsiSpringCoupling(source, timed ? { scheme, stepCfd, stepMbd, k: 1, c: 0, ma: 0, kr: 0, mr: 0,
        axis: [1, 0, 0], gravity: [3, 0, 0], bodies: [other, other] } : { scheme, stepCfd, stepMbd, ...fluid, bodies });
    let reads = 0;
    if (timed) {
        run.attachFluidSystem({ ...fluid, anchors });
        run.attachMultibodySystem({ bodies });
        const mbs = run.multibodySystem();
        assert.deepEqual([mbs.gravity, mbs.time, mbs.bodies.map(b => [b.mass, b.inertia])], [[0, 0, -9.81], 0, masses.map((m, i) => [m, inertia[i]])]);
        run.setClock(() => reads++);
    }
    if (id === 6) run.setGravity([0.5, -0.3, -9]);
    if (id >= 6) run.setFrameAcceleration(FRAME);
    // Case 7: MBDCallback::Advance takes one multibody step of the whole coupling step (threshold 1e-6 stepMbd).
    if (id === 7) run.registerMbdCallback((step, threshold) => {
        assert.ok(Math.abs(threshold - 1e-6 * stepMbd) <= 1e-22);
        return [step];
    });
    if (id === 8) run.setCompiledQuirks(true);
    for (let k = 0; k <= steps; k++) {
        if (k > 0) run.step(short > 0 && k === 5 ? short : h);
        const s = run.state();
        for (let i = 0; i < 2; i++) {
            const r = mine[2 * k + i], b = s.bodies[i], what = `case ${id} step ${k} body ${i}`;
            assert.deepEqual([r[1], r[2]], [k, i]);
            close(s.time, r[3], `${what} time`);
            close3(b.pos, r.slice(4, 7), `${what} position`);
            close3(b.rot, r.slice(7, 11), `${what} rotation`);
            close3(b.velocity, r.slice(11, 14), `${what} velocity`);
            close3(b.angularVelocity, r.slice(14, 17), `${what} angular velocity`);
            close3(b.acceleration, r.slice(17, 20), `${what} acceleration`);
            close3(b.angularAcceleration, r.slice(20, 23), `${what} angular acceleration`);
            close3(b.force, r.slice(23, 26), `${what} force`);
            close3(b.torque, r.slice(26, 29), `${what} torque`);
            close(s.fluidTime, r[29], `${what} fluid time`);
            assert.equal(s.fluidSteps, r[30], `${what} fluid steps`);
            close3(s.fluidGravity, r.slice(31, 34), `${what} fluid gravity`);
        }
    }
    if (timed) assert.ok(reads >= 4 * steps && run.timers().rtf > 0);
    else assert.equal(run.timers().rtf, -1);
    console.log(`case ${id}${timed ? " timed" : ""}: largest difference ${largest}`);
    overall = Math.max(overall, largest);
}
// The documented gravity timing and the compiled delay differ (case 8 without setCompiledQuirks fails the reference);
// a callback that returns no list, a sub-step that is not positive or finite, or more than 65536 sub-steps refuses the
// coupling step with the state unchanged; setStepSizeCFD changes the fluid step after construction.
{
    const [scheme, stepCfd, stepMbd] = CASES[8], mine = rows.filter(r => r[0] === 8);
    const make = () => createFsiSpringCoupling(source, { scheme, stepCfd, stepMbd, k: 50, c: 3, ma: 0.2, kr: 0.07, mr: 0.002,
        axis: [0.3, -0.2, 0.1], bodies: [0, 1].map(i => ({ mass: [2, 3.5][i], inertia: [0.1, 0.1, 0.1], pos: mine[i].slice(4, 7),
            rot: mine[i].slice(7, 11), anchor: [0, 0, 0] })) });
    const [documented, compiled] = [await make(), await make()];
    compiled.setCompiledQuirks(true);
    for (const run of [documented, compiled]) {
        run.setFrameAcceleration(FRAME);
        run.step(1e-3);
        run.step(1e-3);
    }
    assert.notDeepEqual(documented.state().bodies[0].velocity, compiled.state().bodies[0].velocity);
    assert.throws(() => documented.setCompiledQuirks(1));
    const before = JSON.stringify(documented.state());
    for (const plan of [() => 3, () => [0], () => [-1e-3], () => [NaN], () => new Array(65537).fill(1e-9)]) {
        documented.registerMbdCallback(plan);
        assert.throws(() => documented.step(1e-3));
        assert.equal(JSON.stringify(documented.state()), before);
    }
    assert.throws(() => documented.registerMbdCallback(5));
    documented.registerMbdCallback(null);
    for (const h of [0, -1, NaN]) assert.throws(() => documented.setStepSizeCFD(h));
    documented.setStepSizeCFD(5e-4);
    documented.step(1e-3);
    assert.equal(documented.state().fluidSteps, before.match(/"fluidSteps":(\d+)/)[1] * 1 + 2);
}
// The timers on a clock of 1 ms per read. The clock is read once between two stages: CONCURRENT with one sub-step of each
// phase takes 1 ms for each sub-step, 1 ms for the exchanges and 2 ms for both phases; SEQUENTIAL with two multibody
// sub-steps of 0.5 ms takes 5 ms from the first exchange to the last sub-step, 2 ms of them for the exchanges.
{
    const run = await createFsiSpringCoupling(source, { stepCfd: 1e-3, k: 1, c: 0, ma: 0, kr: 0, mr: 0, axis: [0, 0, 1],
        bodies: [{ mass: 1, inertia: [1, 1, 1], pos: [0, 0, 0], rot: [1, 0, 0, 0], anchor: [0, 0, 0] }] });
    const near = (got, want) => Object.entries(want).forEach(([k, v]) => assert.ok(Math.abs(got[k] - v) < 1e-12, `${k}: ${got[k]} against ${v}`));
    near(run.timers(), { step: 0, cfd: 0, mbd: 0, fsi: 0, rtf: -1, rtfCfd: 0, rtfMbd: 0, ratioMbd: -1 });
    let now = 0;
    run.setClock(() => now++);
    run.step(1e-3);
    near(run.timers(), { step: 2e-3, cfd: 1e-3, mbd: 1e-3, fsi: 1e-3, rtf: 2, rtfCfd: 1, rtfMbd: 1, ratioMbd: 1 });
    run.setCouplingScheme("sequential");
    const halves = await createFsiSpringCoupling(source, { scheme: "sequential", stepCfd: 1e-3, stepMbd: 5e-4, k: 1, c: 0, ma: 0, kr: 0,
        mr: 0, axis: [0, 0, 1], bodies: [{ mass: 1, inertia: [1, 1, 1], pos: [0, 0, 0], rot: [1, 0, 0, 0], anchor: [0, 0, 0] }] });
    halves.setClock(() => now++);
    halves.step(1e-3);
    near(halves.timers(), { step: 5e-3, cfd: 1e-3, mbd: 1e-3, fsi: 2e-3, rtf: 5, rtfCfd: 1, rtfMbd: 2, ratioMbd: 1 });
    assert.deepEqual(run.settings(), { scheme: "sequential", stepCfd: 1e-3, stepMbd: 1e-3, verbose: true });
    run.setVerbose(false);
    run.setRtf(0.25);
    assert.equal(run.settings().verbose, false);
    assert.equal(run.timers().rtf, 0.25);
    // A step without a clock leaves the timers. A bad clock, an unknown scheme, another body count and values that are not
    // finite are refused with the state unchanged; the next step is whole again.
    run.setClock(null);
    run.step(1e-3);
    assert.equal(run.timers().rtf, 0.25);
    const before = JSON.stringify([run.state(), run.timers(), run.settings(), run.multibodySystem()]);
    for (const bad of [() => NaN, () => -1, (n => () => n++ < 2 ? 0 : NaN)(0), () => { throw new Error("clock"); }]) {
        run.setClock(bad);
        assert.throws(() => run.step(1e-3));
    }
    assert.throws(() => run.setClock(5));
    assert.throws(() => run.setCouplingScheme("parallel"));
    assert.throws(() => run.setRtf(NaN));
    assert.throws(() => run.setVerbose(1));
    const body = run.multibodySystem().bodies[0];
    for (const bodies of [[], [body, body], [{ ...body, mass: -1 }], [{ ...body, pos: [NaN, 0, 0] }]]) assert.throws(() => run.attachMultibodySystem({ bodies }));
    const stub = { k: 1, c: 0, ma: 0, kr: 0, mr: 0, axis: [0, 0, 1], anchors: [[0, 0, 0]] };
    for (const bad of [{ anchors: [] }, { k: NaN }, { axis: [0, 0] }]) assert.throws(() => run.attachFluidSystem({ ...stub, ...bad }));
    assert.equal(JSON.stringify([run.state(), run.timers(), run.settings(), run.multibodySystem()]), before);
    const { time } = run.state();
    run.setClock(() => performance.now());
    run.step(1e-3);
    assert.ok(Math.abs(run.state().time - time - 1e-3) < 1e-15 && run.timers().rtf >= 0);
}
// Rejections: an unknown scheme, more than 64 bodies, a step that is not positive or needs more than 2^16 fluid steps;
// a refused step leaves the state unchanged.
const base = { stepCfd: 1e-3, k: 1, c: 0, ma: 0, kr: 0, mr: 0, axis: [0, 0, 1],
    bodies: [{ mass: 1, inertia: [1, 1, 1], pos: [0, 0, 0], rot: [1, 0, 0, 0], anchor: [0, 0, 0] }] };
await assert.rejects(createFsiSpringCoupling(source, { ...base, scheme: "parallel" }));
await assert.rejects(createFsiSpringCoupling(source, { ...base, bodies: Array(65).fill(base.bodies[0]) }));
await assert.rejects(createFsiSpringCoupling(source, { ...base, stepCfd: 0 }));
await assert.rejects(createFsiSpringCoupling(source, { ...base, bodies: [{ ...base.bodies[0], mass: -1 }] }));
const run = await createFsiSpringCoupling(source, base);
const before = JSON.stringify(run.state());
for (const dt of [0, -1, NaN, 1e13, 1e-3 * 65537]) assert.throws(() => run.step(dt));
// A gravity or frame acceleration that is not finite, or a frame acceleration without a direction, is refused.
for (const g of [[NaN, 0, 0], [0, Infinity, 0], [0, 0]]) assert.throws(() => run.setGravity(g));
for (const f of [{ direction: [0, 0, 0], amplitude: 1 }, { direction: [1, 0, 0], amplitude: NaN }, { direction: [1, 0] }, 7])
    assert.throws(() => run.setFrameAcceleration(f));
assert.equal(JSON.stringify(run.state()), before);
// A frame acceleration hands the fluid g - a; clearing it (null) keeps the last gravity until the next setGravity.
run.setGravity([0, 0, -2]);
run.setFrameAcceleration({ direction: [0, 0, 3], shift: 1 });
run.step(1e-3);
assert.deepEqual(run.state().fluidGravity, [0, 0, -3]);
run.setFrameAcceleration(null);
run.step(1e-3);
assert.deepEqual(run.state().fluidGravity, [0, 0, -3]);
run.setGravity([0, 0, -2]);
assert.deepEqual(run.state().fluidGravity, [0, 0, -2]);
console.log(`fsi_coupling: ${rows.length} rows, largest difference ${overall}`);
