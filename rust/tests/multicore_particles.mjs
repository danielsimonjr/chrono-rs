// Replays src/tests/rust/multicore-particles.sh through createMulticoreSystem
// (the native replay is multicore_particles.rs): four scenes with a
// ChParticleContainer of 27 particles, compared on the state of every body
// and particle and on the impulses of all rows after every step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { compare, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-particles.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 373);
// Largest absolute difference of any column (m, m/s, rad/s, N·s),
// declared before the comparison, as in the native replay.
const TOL = 1e-12;
const dt = .005;

// The 27 particles of the generator, read from its first row (the jitter
// uses std::sin, whose last bit Math.sin need not share).
function lattice() {
    const values = rows[0].slice(8 + 13);
    const at = (i, k) => Array.from(values.slice(6 * i + k, 6 * i + k + 3));
    return { positions: Array.from({ length: 27 }, (_, i) => at(i, 0)), velocities: Array.from({ length: 27 }, (_, i) => at(i, 3)) };
}

function scene(index, compiledQuirks = index === 3) {
    const material = f => ({ friction: Math.fround(f) });
    const particles = { ...lattice(), kernelRadius: .1, collisionEnvelope: .001, mass: .05, contactRecoverySpeed: .5 };
    let bodies;
    if (index < 2) {
        bodies = [{ fixed: true, position: [0, 0, -5], shapes: [{ type: "sphere", size: [.01], material: material(.5) }] }];
        if (index === 0) particles.maxVelocity = 2.5;
        else Object.assign(particles, { mu: .3, cohesion: .01, compliance: 1e-6, alpha: .1 });
    } else {
        bodies = [
            { fixed: true, shapes: [{ type: "box", size: [1, 1, .1], position: [0, 0, -.1], material: material(.5) }] },
            { mass: .4, inertia: [.0036, .0036, .0036], position: [.03, -.02, .48], velocity: [0, 0, -1],
                shapes: [{ type: "sphere", size: [.15], material: material(.2) }] },
        ];
        Object.assign(particles, { mu: .2, contactMu: .4 });
    }
    const iterations = index < 2 ? { normal: 40, sliding: 0 } : { normal: index === 3 ? 10 : 0, sliding: 40 };
    return {
        gravity: [0, 0, -9.81], envelope: .005, mode: index < 2 ? "normal" : "sliding", iterations, bilateralIterations: 0,
        compiledQuirks, bodies, particles,
    };
}

function state(sim, out) {
    const values = out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
    for (const p of sim.particles()) values.push(...p.position, ...p.velocity);
    return values;
}

let worst = 0;
let index = 0;
for (let k = 0; k < 4; ++k) {
    const sim = await createMulticoreSystem(wasm, scene(k));
    const first = rows[index++];
    assert.deepEqual(first.slice(0, 3), [k, 0, 0]);
    const initial = sim.particles().flatMap(p => [...p.position, ...p.velocity]);
    worst = Math.max(worst, compare(initial, first.slice(8 + 13 * (k < 2 ? 1 : 2)), TOL, `scene ${k} start`));
    for (let step = 1; step <= (k === 3 ? 3 : 40); ++step) {
        const out = sim.step(dt);
        const row = rows[index++];
        const { rigidContacts, pairs } = sim.container();
        assert.deepEqual(row.slice(0, 7), [k, step, 0, out.contacts, rigidContacts, pairs, out.iterations]);
        worst = Math.max(worst, compare([out.residual], row.slice(7, 8), TOL, `scene ${k} step ${step} residual`));
        worst = Math.max(worst, compare(state(sim, out), row.slice(8), TOL, `scene ${k} step ${step}`));
        const impulses = rows[index++];
        assert.deepEqual(impulses.slice(0, 3), [k, step, 1]);
        worst = Math.max(worst, compare(sim.impulses(), impulses.slice(3), TOL, `scene ${k} step ${step} impulses`));
        // CalculateContactForces with GetBodyContactForce and GetBodyContactTorque,
        // then the forces on the particles.
        const forces = rows[index++];
        assert.deepEqual(forces.slice(0, 3), [k, step, 2]);
        const got = sim.particleContactForces().flatMap(b => [...b.force, ...b.torque]);
        for (const f of sim.pressureForces()) got.push(...f);
        worst = Math.max(worst, compare(got, forces.slice(3), TOL, `scene ${k} step ${step} forces`));
    }
}
assert.equal(index, rows.length);

// Invalid containers are refused with the system unchanged.
const sim = await createMulticoreSystem(wasm, scene(0));
const before = sim.particles();
for (const bad of [{ kernelRadius: 0 }, { mass: -1 }, { mu: NaN }, { family: [1, 70000] }, { family: [1.5, 1] }]) {
    assert.throws(() => sim.setParticles({ ...lattice(), ...bad }), RangeError);
}
assert.throws(() => sim.setParticles({ positions: [[0, 0, 0]], velocities: [[0, 0, 0], [0, 0, 0]] }), RangeError);
assert.throws(() => sim.setParticles({ positions: Array(4097).fill([0, 0, 0]) }), RangeError);
assert.deepEqual(sim.particles(), before);

// The largest container: 4096 particles on a sparse grid, one step.
const big = await createMulticoreSystem(wasm, { iterations: { normal: 5, sliding: 0 }, mode: "normal", bilateralIterations: 0 });
const positions = [];
for (let i = 0; i < 4096; ++i) positions.push([.03 * (i % 16), .03 * (Math.floor(i / 16) % 16), .03 * Math.floor(i / 256)]);
big.setParticles({ positions, kernelRadius: .04 });
big.step(.001);
assert.equal(big.particles().length, 4096);
assert(big.impulses().length > 0);
const bytes = big.memory();
assert(bytes < 96 * 2 ** 20, `${bytes} bytes`);
// A new container of another size after a step: zero forces, no trap.
const swapped = await createMulticoreSystem(wasm, scene(2));
swapped.step(dt);
swapped.setParticles({ positions: [[0, 0, 1], [0, 0, 2]], kernelRadius: .1 });
assert.deepEqual(swapped.particleContactForces().map(b => [...b.force, ...b.torque]).flat(), Array(12).fill(0));
assert.deepEqual(swapped.pressureForces(), [[0, 0, 0], [0, 0, 0]]);

// A dense 16³ lattice, about 58 neighbours per particle: the frictionless
// pair rows are the most entries a step accepts; with friction, or as a
// viscous fluid, the rows pass MAX_ROW_ENTRIES and the step is refused
// before they are built. Each system stays below 96 MiB.
const dense = [];
for (let i = 0; i < 4096; ++i) dense.push([.01 * (i % 16), .01 * (Math.floor(i / 16) % 16), 1 + .01 * Math.floor(i / 256)]);
const anchor = [{ position: [0, 0, -5], fixed: true, shapes: [{ type: "sphere", size: [.01] }] }];
let denseMib = 0;
for (const [mu, fluid, accepted] of [[0, undefined, true], [.3, undefined, false], [0, { enableViscosity: true, viscosity: .01 }, false]]) {
    const d = await createMulticoreSystem(wasm, { bodies: anchor, particles: { positions: dense, kernelRadius: .024, mu, mass: .001, fluid }, iterations: { sliding: 10 } });
    if (accepted) d.step(.001);
    else assert.throws(() => d.step(.001));
    const mib = d.memory() / 2 ** 20;
    assert(mib < 96, `${mib} MiB`);
    denseMib = Math.max(denseMib, mib);
}

// At MAX_ROW_ENTRIES (786432): 1953 particles of that lattice with friction
// have 43686 pairs of 18 entries, and one particle more is refused. With
// 1700 boxes on a floor (6800 contacts of 36 entries) the rows of the boxes
// count too: 1953 particles are refused and 1400 accepted. A system keeps
// its last rows while it builds the next ones, so the memory is that of
// repeated steps.
const boxes = count => [{ fixed: true, shapes: [{ type: "box", size: [60, 60, .1], position: [0, 0, -.1] }] },
    ...Array.from({ length: count }, (_, i) => ({
        inertia: [.01, .01, .01], position: [(i % 64) * .5 - 16, Math.floor(i / 64) * .5 - 16, .1],
        shapes: [{ type: "box", size: [.1, .1, .1] }],
    }))];
let limitMib = 0;
for (const [count, n, contacts] of [[0, 1953, 0], [0, 1954, -1], [1700, 1953, -1], [1700, 1400, 6800]]) {
    const at = dense.slice(0, n).map(([x, y, z]) => [x, y, z + 4]);
    const d = await createMulticoreSystem(wasm, { envelope: .005, bins: [64, 64, 1], iterations: { sliding: 4 },
        bodies: count ? boxes(count) : anchor, particles: { positions: at, kernelRadius: .024, mu: .3, mass: .001 } });
    if (contacts < 0) {
        assert.throws(() => d.step(1e-5), RangeError);
        assert.deepEqual(d.particles()[n - 1].position, at[n - 1]);
        continue;
    }
    for (let k = 0; k < 6; ++k) assert.equal(d.step(1e-5).contacts, contacts);
    if (!count) assert.equal(d.container().pairs, 43686);
    const mib = d.memory() / 2 ** 20;
    assert(mib < 96, `${count} boxes, ${n} particles: ${mib} MiB`);
    limitMib = Math.max(limitMib, mib);
}
console.log(`multicore particles: ${index} rows, largest error ${worst}; 4096 particles in ${(bytes / 2 ** 20).toFixed(1)} MiB; dense lattice in ${denseMib.toFixed(1)} MiB, six steps at the entry limit in ${limitMib.toFixed(1)} MiB`);
