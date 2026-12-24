// Replays src/tests/rust/multicore-measures.sh through createMulticoreSystem
// and createMulticoreSmcSystem (the native replay is multicore_measures.rs):
// settings, measuresContainer, massMatrix, contactProducts,
// contactForcesMap, solveSystem and assembleSystem.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";
import { rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = parse(await readFile(new URL("multicore-measures.csv", import.meta.url), "utf8"));
assert.equal(table.length, 207);
const at = (scene, tag, step) => table.filter(r => r[0] === scene && r[1] === tag && r[2] === step).map(r => r.slice(3));
// Largest difference relative to max(1, |value|).
const TOL = 1e-12;
const dt = .002;
let worst = 0;
function close(got, expected, what) {
    assert.equal(got.length, expected.length, `${what}: count`);
    got.forEach((v, i) => {
        const error = Math.abs(v - expected[i]) / Math.max(1, Math.abs(expected[i]));
        worst = Math.max(worst, error);
        assert.ok(error <= TOL, `${what} ${i}: ${v} vs ${expected[i]}`);
    });
}

const friction = Math.fround(.4);
function scene(index) {
    const material = index === 1 ? { friction, young: 1e6 } : { friction };
    const shape = (type, size, z = 0) => [{ type, size, position: [0, 0, z], material }];
    const bob = { mass: .7, inertia: [.01, .02, .03], position: [-1, 0, 1], angularVelocity: [0, .5, .25], collide: false };
    const bodies = index === 2 ? [{ fixed: true, collide: false }, bob] : [
        { fixed: true, shapes: shape("box", [2, 2, .1], -.1) },
        { mass: .4, inertia: [.004, .005, .006], products: [.0005, -.00025, .001], position: [1, .25, .1496],
            velocity: [.25, -.125, 0], angularVelocity: [1, -2, .5], shapes: shape("sphere", [.15]) },
        { mass: .5, inertia: [.01, .0125, .015], position: [.25, -1, .1246], velocity: [0, .5, 0], shapes: shape("box", [.25, .1875, .125]) },
        bob,
    ];
    const options = {
        bodies, compiledQuirks: true, bilateralIterations: 10,
        links: [{ type: "spherical", bodies: [bodies.length - 1, 0], frame: { position: [-1.5, 0, 1] } }],
    };
    if (index < 2) options.bins = [8, 6, 4];
    if (index !== 0) return options;
    const s = .09375;
    return {
        ...options, envelope: .005, iterations: { normal: 0, sliding: 20 },
        shafts: [{ inertia: .5, torque: 1.5 }, { inertia: 1.2 }], shaftLinks: [{ type: "gear", shafts: [0, 1], ratio: -2 }],
        particles: { kernelRadius: .1, collisionEnvelope: .001, mass: .05,
            positions: Array.from({ length: 8 }, (_, i) => [-.5 + s * (i % 2), s * (Math.floor(i / 2) % 2), .0625 + s * Math.floor(i / 4)]) },
    };
}
const state = out => out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
const modes = ["normal", "sliding", "spinning"];
const stepSettings = s => [s.stepSize, ...s.gravity, s.solver.tolSpeed, modes.indexOf(s.solver.localSolverMode)];
const collision = (c, particles) => [...c.minBoundingPoint, ...c.maxBoundingPoint, ...c.globalOrigin, ...c.binSize, ...c.invBinSize,
    c.numberOfBinsActive, c.numberOfBinIntersections, c.numberOfContactsPossible, ...c.rigidMinBoundingPoint, ...c.rigidMaxBoundingPoint,
    ...(particles ? [...c.partBinsPerAxis, ...c.partMinBoundingPoint, ...c.partMaxBoundingPoint] : [])];
const solver = ({ solver: m, lastResidual }) => [m.totalIteration, m.residual, m.objectiveValue, m.oldObjectiveValue,
    m.stepLengths.bilateral, m.stepLengths.normal, m.stepLengths.sliding, m.stepLengths.spinning, m.lambdaMax, lastResidual,
    m.maxdHist.length, ...m.maxdHist, ...m.maxdeltalambdaHist];

let steps = 0;
let sim;
for (const index of [0, 1]) {
    const system = await (index ? createMulticoreSmcSystem : createMulticoreSystem)(wasm, scene(index));
    for (let k = 1; k <= 10; ++k) {
        const out = system.step(dt);
        const m = system.measuresContainer();
        assert.equal(out.iterations, m.solver.maxdHist.length);
        const what = `scene ${index} step ${k}`;
        close(stepSettings(system.settings()), at(index, 1, k)[0], `${what} settings`);
        close(collision(m.collision, index === 0), at(index, 2, k)[0], `${what} collision`);
        close(solver(m), at(index, 3, k)[0], `${what} solver`);
        close(system.massMatrix().flat(), at(index, 4, k)[0], `${what} mass`);
        if (index === 0) {
            const { dx, dTx } = system.contactProducts();
            close([...dx, ...dTx], at(0, 5, k)[0], `${what} products`);
        } else {
            assert.deepEqual(system.contactForcesMap(), at(1, 6, k)[0]);
        }
        close(state(out), at(index, 9, k)[0], `${what} state`);
        close(system.appliedForces().flatMap(b => [...b.force, ...b.torque]), at(index, 10, k)[0], `${what} applied`);
        const { violations, largest } = system.constraintViolation();
        close([largest, ...violations], at(index, 11, k)[0], `${what} violation`);
        const unused = [m.collision.tetBinsPerAxis, m.collision.tetMinBoundingPoint, m.collision.tetMaxBoundingPoint].flat();
        const lists = [m.solver.time, m.solver.apgdBeta, m.solver.apgdStep, m.solver.apgdStepTime, m.solver.violation];
        assert.deepEqual([...unused, ...lists.map(l => l.length)], at(index, 13, k)[0]);
        const [, , contacts, , bilaterals] = at(index, 12, k)[0];
        assert.deepEqual([index ? out.contacts : system.contactCount(), violations.length], [contacts, bilaterals]);
        ++steps;
    }
    if (index === 0) sim = system;
}

// SolveSystem: the impulses and velocities of the next step; the particles stay.
const particles = sim.particles();
const solved = sim.solveSystem(dt);
const impulses = sim.impulses();
close([impulses.length, ...impulses, ...solved.velocities], at(0, 7, 10)[0], "SolveSystem");
assert.deepEqual(sim.particles(), particles);
const next = sim.step(dt);
assert.deepEqual([next.contacts, next.iterations, next.residual], [solved.contacts, solved.iterations, solved.residual]);
assert.ok(Math.abs(next.time - 11 * dt) < 1e-15);
assert.deepEqual(next.bodies[1].velocity, solved.velocities.slice(6, 9));

// AssembleSystem without contacts: three constraints, Cq_a of the bob and
// Cq_b of the ground (D^T stores the lower body index first).
const pendulum = await createMulticoreSystem(wasm, scene(2));
close(state(pendulum.step(dt)), at(2, 9, 1)[0], "pendulum");
const assembled = pendulum.assembleSystem(dt);
assert.equal(assembled.jacobian.length, 36);
const constraints = assembled.rhs.flatMap((b, i) => {
    const line = assembled.jacobian.slice(12 * i, 12 * i + 12).map(e => e[2]);
    return [...line.slice(6), ...line.slice(0, 6), b];
});
close([...constraints, ...assembled.velocity, ...assembled.force], at(2, 8, 1)[0], "AssembleSystem");
assert.ok(pendulum.assembleSystem(dt, 1e-9).rhs.every(b => Math.abs(b) <= 1e-9));
for (const [step, speed] of [[0, .6], [dt, -1], [dt, NaN], [NaN, .6]]) assert.throws(() => pendulum.assembleSystem(step, speed), RangeError);
assert.throws(() => pendulum.solveSystem(-1), RangeError);
// With contacts the compiled function never returns; here it ends.
assert.ok(sim.assembleSystem(dt).jacobian.length > 36);

// The constructor values, in the order of the generator after its eleven
// collision settings; SolverType::APGD is enumerator 8.
const enums = { solverType: ["apgd"], solverMode: modes, localSolverMode: modes, contactForceModel: ["hooke", "hertz"],
    adhesionForceModel: ["constant"], tangentialDisplacementMode: ["none", "onestep"] };
for (const [index, create] of [createMulticoreSystem, createMulticoreSmcSystem].entries()) {
    const system = await create(wasm, {});
    const { solver: s, stepSize } = system.settings();
    const got = Object.entries(s).map(([k, v]) => k === "solverType" ? 8 + enums[k].indexOf(v) : k in enums ? enums[k].indexOf(v) : Number(v));
    assert.deepEqual([...got, stepSize], at(index, 0, 0)[0].slice(11));
    const m = system.measuresContainer();
    assert.deepEqual([m.solver.totalIteration, m.solver.stepLengths.normal, m.solver.maxdHist, m.lastResidual], [0, 1, [], 0]);
}
await assert.rejects(async () => (await createMulticoreSystem(wasm, {})).contactProducts(), RangeError);
// The other grid rules: ceil(extent / size) bins, and a density of shapes
// per bin that gives max(1, int(d (k n / V)^(1/3))) bins on each axis. The
// extent is 0.4 + 2, 0.4 and 0.4 m, inflated by 1e-3 on each side.
for (const create of [createMulticoreSystem, createMulticoreSmcSystem]) {
    const balls = [0, 1, 2].map(x => ({ position: [x, 0, 0], shapes: [{ type: "sphere", size: [.2] }] }));
    const bins = async options => {
        const system = await create(wasm, { bodies: balls, gravity: [0, 0, 0], ...options });
        system.step(dt);
        const { minBoundingPoint: lo, maxBoundingPoint: hi, binSize } = system.measuresContainer().collision;
        return binSize.map((b, i) => Math.round((hi[i] - lo[i]) / b));
    };
    assert.deepEqual(await bins({}), [10, 10, 10]);
    assert.deepEqual(await bins({ binSize: [.5, .3, 1] }), [5, 2, 1]);
    const [x, y] = [2.4 * 1.002, .4 * 1.002];
    const scale = Math.cbrt(100 * 3 / (x * y * y));
    assert.deepEqual(await bins({ gridDensity: 100 }), [x, y, y].map(d => Math.trunc(d * scale)));
    for (const bad of [{ binSize: [0, 1, 1] }, { binSize: [1, 1] }, { gridDensity: 0 }, { gridDensity: NaN }, { binSize: [1, 1, 1], gridDensity: 1 },
        { activeBox: [[0, 0, 0]] }, { activeBox: [[0, 0, NaN], [1, 1, 1]] }]) await assert.rejects(create(wasm, bad), RangeError, JSON.stringify(bad));
    // The ball at x = 2 lies outside the active box and stands still.
    const boxed = await create(wasm, { bodies: balls, activeBox: [[-1, -1, -1], [1.5, 1, 1]] });
    assert.deepEqual(boxed.step(dt).bodies.map(b => b.velocity[2] < 0), [true, true, false]);
}
// Without a system every export refuses.
const { exports: raw } = await WebAssembly.instantiate(wasm);
for (const smooth of [0, 1]) for (const name of ["settings", "measures", "mass_matrix", "applied_forces", "constraint_violation", "candidates", "proximities"])
    assert.equal(raw[`multicore_system_${name}`](smooth), -1, name);
assert.deepEqual([raw.multicore_nsc_solve_system(dt), raw.multicore_nsc_assemble_system(dt, 1), raw.multicore_nsc_contact_products(),
    raw.multicore_smc_system_contact_map(), raw.multicore_nsc_contact_count()], [-1, -1, -1, -1, -1]);
for (const smooth of [0, 1]) {
    assert.equal(raw.multicore_system_set_grid(smooth, 1, 5, 0, 0), 0);
    (smooth ? raw.multicore_smc_system_create : raw.multicore_nsc_create)(false);
    assert.deepEqual([1, 0, 2].map(kind => raw.multicore_system_set_grid(smooth, kind, 5, 0, 0)), [1, 0, 0]);
}
// The mass matrix of the largest system: 16384 bodies of 12 entries.
raw.multicore_nsc_create(false);
const body = [1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
for (let i = 0; i < 16384; ++i) {
    const offset = raw.mesh_values(22) >>> 0;
    new Float64Array(raw.memory.buffer, offset, 22).set(body);
    assert.equal(raw.multicore_nsc_add_body(0), i);
}
assert.equal(raw.multicore_system_mass_matrix(0), 3 * 12 * 16384);
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
// SolverType values that name no solver class (steepest-descent,
// gradient-descent, cgs, bicg, bicgstab, qmr, pdip) are refused by
// ChangeSolverType; cg and minres select ChSolverMulticoreCG and
// ChSolverMulticoreMinRes.
for (const solver of ["steepest-descent", "gradient-descent", "cgs", "bicg", "bicgstab", "qmr", "pdip"]) {
    await assert.rejects(createMulticoreSystem(wasm, { solver }), RangeError);
}
for (const solver of ["cg", "minres"]) await createMulticoreSystem(wasm, { solver, compiledQuirks: true });
console.log(`multicore measures: ${steps} steps, largest error ${worst}; the mass matrix of 16384 bodies in ${(bytes / 2 ** 20).toFixed(1)} MiB`);
