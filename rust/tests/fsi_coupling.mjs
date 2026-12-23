// Replays fsi-coupling.csv (ChFsiSystem::DoStepDynamics compiled from the REAL ChFsiSystem.cpp, ChFsiInterface.cpp and
// ChFsiFluidSystem.cpp with a stub fluid, src/tests/rust/fsi-coupling.sh) through createFsiSpringCoupling, with the
// cases and the tolerance of fsi_coupling.rs (case 7 registers an MBDCallback that takes one multibody step of the whole
// coupling step; Wasm cannot call back into JavaScript, so the replay takes the same single step with a multibody step
// equal to the coupling step; case 8 reproduces a C++ defect through a Rust callback and is replayed natively only): |value - reference| at most 1e-11 max(1, |reference|) for the body states,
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
    ["sequential", 1e-3, 1e-3, 1e-3, 20, 0], ["concurrent", 4e-4, 1e-3, 1e-3, 20, 0]];
// The frame acceleration of cases 6 and 7: ChFunctionSine(2, 3, 0.4, 0.5) along (1, 1, 0).
const FRAME = { direction: [1, 1, 0], amplitude: 2, frequency: 3, phase: 0.4, shift: 0.5 };
let largest = 0;
const close = (got, expected, what) => {
    const error = Math.abs(got - expected);
    assert.ok(error <= TOLERANCE * Math.max(1, Math.abs(expected)), `${what}: ${got} against ${expected}`);
    largest = Math.max(largest, error);
};
const close3 = (got, expected, what) => got.forEach((g, k) => close(g, expected[k], `${what}[${k}]`));
for (const [id, [scheme, stepCfd, stepMbd, h, steps, short]] of CASES.entries()) {
    const mine = rows.filter(r => r[0] === id);
    assert.equal(mine.length, 2 * (steps + 1), `rows of case ${id}`);
    const masses = [2, 3.5], inertia = [[0.02, 0.03, 0.04], [0.05, 0.04, 0.06]];
    const anchors = [[0.1, -0.2, 0.25], [-0.3, 0.1, 0.5]];
    const run = await createFsiSpringCoupling(source, { scheme, stepCfd, stepMbd, k: 50, c: 3, ma: 0.2, kr: 0.07, mr: 0.002,
        axis: [0.3, -0.2, 0.1], bodies: [0, 1].map(i => ({ mass: masses[i], inertia: inertia[i], pos: mine[i].slice(4, 7),
            rot: mine[i].slice(7, 11), velocity: mine[i].slice(11, 14), angularVelocity: mine[i].slice(14, 17), anchor: anchors[i] })) });
    if (id === 6) run.setGravity([0.5, -0.3, -9]);
    if (id >= 6) run.setFrameAcceleration(FRAME);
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
console.log(`fsi_coupling: ${rows.length} rows, largest difference ${largest}`);
