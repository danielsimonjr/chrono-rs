// Replays src/tests/rust/multicore-container.sh through createMulticoreSystem
// (the native replay is multicore_container.rs): the constructor values of
// the container fields that no step reads, startRow and the counts of every
// step, and setParticle on the container of a running system.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { compare, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-container.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 44);
// Largest absolute difference of a state (m, m/s, rad/s) or residual,
// declared before the comparison, as in the native replay.
const TOL = 1e-12;
const dt = .002;

function container(kind) {
    const positions = [], velocities = [];
    for (let n = 0; n < 8; ++n) {
        const [i, j, k] = [n % 2, Math.floor(n / 2) % 2, Math.floor(n / 4)];
        positions.push([.09375 * i, .09375 * j, .0625 + .09375 * k]);
        velocities.push([.125 * i, 0, .0625 * j]);
    }
    return {
        positions, velocities, kernelRadius: .1, collisionEnvelope: .001, mass: kind ? .8 : .05, contactRecoverySpeed: .5,
        contactMu: .4, ...(kind ? { fluid: {} } : {}),
    };
}

function scene(kind, extra = {}) {
    const material = f => ({ friction: Math.fround(f) });
    return {
        gravity: [0, 0, -9.81], envelope: .005, mode: "sliding", iterations: { normal: 0, sliding: 30 }, bilateralIterations: 40,
        compiledQuirks: true,
        bodies: [
            { fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: material(.5) }] },
            { mass: .4, inertia: [.0036, .0036, .0036], position: [1, 0, .15], velocity: [.2, 0, 0],
                shapes: [{ type: "sphere", size: [.15], material: material(.2) }] },
            { mass: .7, inertia: [.01, .02, .03], position: [-1, 0, 1], collide: false },
        ],
        links: [{ type: "spherical", bodies: [2, 0], frame: { position: [-1.5, 0, 1] } }],
        particles: { ...container(kind), ...extra },
    };
}

const particleState = sim => sim.particles().flatMap(p => [...p.position, ...p.velocity]);
const state = (sim, out) => [...out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]),
    ...particleState(sim)];

let worst = 0;
let index = 0;
for (const kind of [0, 1]) {
    const sim = await createMulticoreSystem(wasm, scene(kind));
    const first = sim.container();
    assert.deepEqual(rows[index++], [kind, 0, ...Object.values(first.elastic).slice(1)]);
    assert.deepEqual(first, { elastic: { ...first.elastic, yieldStress: 0 }, shearTensor: [], shearTrace: [], startRow: 0,
        rigidContacts: 0, pairs: 0, neighbors: 0 });
    const initial = rows[index++];
    worst = Math.max(worst, compare(particleState(sim), initial.slice(10 + 39), TOL, `kind ${kind} start`));
    for (let step = 1; step <= 20; ++step) {
        if (step === 6) sim.setParticle(5, { position: [.25, .125, .3125], velocity: [0, -.5, -1] });
        if (step === 12) {
            // One value at a time: the other is kept.
            sim.setParticle(0, { position: [-.125, .0625, .046875] });
            sim.setParticle(0, { velocity: [1, .25, 0] });
        }
        const out = sim.step(dt);
        const row = rows[index++];
        const { startRow, rigidContacts, pairs } = sim.container();
        assert.deepEqual(row.slice(0, 9), [kind, 1, step, startRow, 3 * out.contacts, 3, rigidContacts, pairs, out.iterations]);
        worst = Math.max(worst, compare([out.residual, ...state(sim, out)], row.slice(9), TOL, `kind ${kind} step ${step}`));
    }
}
assert.equal(index, rows.length);

// Every field of the options and of setContainer, with a value of its own.
const elastic = { yieldStress: 29, nu: .31, youngsModulus: 2.5e6, hardeningCoefficient: 7, lameLambda: 11, lameMu: 13, thetaS: .017,
    thetaC: .019, alphaFlip: .23 };
const shearTensor = Array.from({ length: 8 }, (_, i) => [0, 3, 6].map(r => [0, 1, 2].map(c => 100 * i + r + c)));
const shearTrace = shearTensor.map(m => m[0][0] + m[1][1] + m[2][2]);
const plain = await createMulticoreSystem(wasm, scene(1));
const sim = await createMulticoreSystem(wasm, scene(1, { elastic, shearTensor, shearTrace, startRow: 77 }));
const full = { elastic, shearTensor, shearTrace, startRow: 77, rigidContacts: 0, pairs: 0, neighbors: 0 };
assert.deepEqual(sim.container(), full);
// The step reads none of them and replaces startRow.
assert.deepEqual(state(sim, sim.step(dt)), state(plain, plain.step(dt)));
const { neighbors } = sim.container();
assert(neighbors > 8);
full.neighbors = neighbors;
assert.deepEqual(sim.container(), { ...full, startRow: 6 });
sim.setContainer({ elastic: { youngsModulus: 1 }, startRow: 4294967295 });
assert.deepEqual(sim.container(), { ...full, elastic: { ...elastic, youngsModulus: 1 }, startRow: 4294967295 });
// The virtual functions that are empty in C++.
const before = [sim.container(), sim.particles()];
sim.computeDof();
sim.innerSolve();
sim.updateRhs();
assert.deepEqual([sim.container(), sim.particles()], before);

// Refused with the container unchanged.
for (const bad of [{ elastic: { nu: NaN } }, { elastic: { alphaFlip: Infinity } }, { elastic: { poisson: 1 } },
    { shearTensor: shearTensor.slice(1) }, { shearTensor: shearTensor.map(m => m.slice(1)) }, { shearTrace: [1] },
    { shearTrace: Array(8).fill(NaN) }, { startRow: -1 }, { startRow: .5 }, { startRow: 2 ** 32 }]) {
    assert.throws(() => sim.setContainer(bad), RangeError);
    assert.throws(() => sim.setParticles({ ...container(1), mass: 2, ...bad }), RangeError);
}
for (const [i, value] of [[8, {}], [-1, {}], [.5, {}], [0, { position: [NaN, 0, 0] }], [0, { velocity: [0, Infinity, 0] }]]) {
    assert.throws(() => sim.setParticle(i, value), RangeError);
}
assert.deepEqual([sim.container(), sim.particles()], before);
sim.setContainer({ shearTensor: [], shearTrace: [] });
assert.deepEqual([sim.container().shearTensor, sim.container().shearTrace], [[], []]);
// ChParticleContainer has no shear fields; a system without a container has none of this.
const particles = await createMulticoreSystem(wasm, scene(0));
assert.throws(() => particles.setContainer({ shearTensor }), RangeError);
assert.throws(() => particles.setContainer({ shearTrace }), RangeError);
const empty = await createMulticoreSystem(wasm, {});
for (const call of [() => empty.container(), () => empty.setContainer({}), () => empty.setParticle(0, {}), () => empty.computeDof(),
    () => empty.innerSolve(), () => empty.updateRhs()]) assert.throws(call, RangeError);

// The exports refuse on their own, before they allocate or change anything.
const { exports: raw } = await WebAssembly.instantiate(wasm);
function set(values) {
    const offset = raw.mesh_values(values.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, values.length).set(values);
}
const base = [.04, 0, 10, 0, 0, 0, 20, 0, 1, 0x7fff, 1, 0, 0, 0];
const nine = [1, 2, 3, 4, 5, 6, 7, 8, 9];
raw.multicore_nsc_create(false);
set(nine);
assert.equal(raw.multicore_nsc_set_container(0, 0, 0), 0);
assert.equal(raw.multicore_nsc_container(), -1);
assert.equal(raw.multicore_nsc_container_hook(0), 0);
set([...base, 1000, 0, 1e-3, .004, 0, .01, .008, 4, 0, 0, 0, 1, 0, 0, 0]);
assert.equal(raw.multicore_nsc_set_fluid(1), 1);
const cases = [[[...nine, ...nine, 5], 1, 1, 1], [nine, 0, 0, 1], [nine.slice(1), 0, 0, 0], [[...nine, 1], 0, 0, 0],
    [[...nine, 1, 1], 0, 2, 0], [[...nine, ...nine, ...nine], 2, 0, 0], [nine, 4097, 0, 0], [nine, 0, 4097, 0],
    [nine, 0xffffffff, 0xffffffff, 0], [[...nine.slice(1), NaN], 0, 0, 0]];
for (const [values, tensors, traces, ok] of cases) {
    set(values);
    assert.equal(raw.multicore_nsc_set_container(tensors, traces, 3), ok, `${values.length} ${tensors} ${traces}`);
}
for (const [values, i, ok] of [[[1, 2, 3, 4, 5, 6], 0, 1], [[1, 2, 3, 4, 5, 6], 1, 0], [[1, 2, 3], 0, 0],
    [[1, 2, 3, 4, 5, NaN], 0, 0], [[NaN, 2, 3, 4, 5, 6], 0, 0]]) {
    set(values);
    assert.equal(raw.multicore_nsc_set_particle(i), ok);
}
for (const [kind, ok] of [[0, 1], [1, 1], [2, 1], [3, 0], [0xffffffff, 0]]) assert.equal(raw.multicore_nsc_container_hook(kind), ok);

// The largest container with every field.
const n = 4096;
const positions = Array.from({ length: n }, (_, i) => [.03 * (i % 16), .03 * (Math.floor(i / 16) % 16), .03 * Math.floor(i / 256)]);
const big = await createMulticoreSystem(wasm, { iterations: { normal: 0, sliding: 5 }, bilateralIterations: 0 });
big.setParticles({ positions, kernelRadius: .04, mass: .02, fluid: {}, shearTensor: Array(n).fill(shearTensor[1]), shearTrace: Array(n).fill(3) });
big.step(.001);
assert.equal(big.container().shearTensor.length, n);
const bytes = big.memory();
assert(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`multicore container: ${index} rows, largest error ${worst}; ${n} particles with every field in ${(bytes / 2 ** 20).toFixed(1)} MiB`);
