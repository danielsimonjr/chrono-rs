// Replays src/tests/rust/multicore-fluid.sh through createMulticoreSystem
// (the native replay is multicore_fluid.rs): three scenes with a
// ChFluidContainer of 27 particles, compared on the state of every body and
// particle, the impulses of all rows and the densities after every step.
// The compiled density normalization reads in place, which compiledQuirks
// gives.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { compare, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-fluid.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 483);
// Largest absolute difference of any column (m, m/s, rad/s, N·s, kg/m³
// ratio), declared before the comparison, as in the native replay.
const TOL = 1e-12;
const dt = .001;
const h = .032;
const spacing = .9 * h;

// The 27 particles of the generator, read from its first row.
function lattice() {
    const values = rows[0].slice(8 + 13);
    const at = (i, k) => Array.from(values.slice(6 * i + k, 6 * i + k + 3));
    return { positions: Array.from({ length: 27 }, (_, i) => at(i, 0)), velocities: Array.from({ length: 27 }, (_, i) => at(i, 3)) };
}

function scene(index, compiledQuirks = true) {
    const material = f => ({ friction: Math.fround(f) });
    const particles = {
        ...lattice(), kernelRadius: h, collisionEnvelope: 0, mass: 1000 * (spacing * spacing * spacing * .8),
        contactMu: index === 2 ? .3 : 0,
        fluid: {
            tau: .001 * 4, epsilon: 1e-3, rho: 1000, artificialPressure: index !== 1, artificialPressureK: .01,
            artificialPressureDq: .2 * h, artificialPressureN: 4, viscosity: index === 1 ? .01 : 0, enableViscosity: index === 1,
        },
    };
    const bodies = index < 2
        ? [{ fixed: true, position: [0, 0, -5], shapes: [{ type: "sphere", size: [.01], material: material(.5) }] }]
        : [
            { fixed: true, shapes: [{ type: "box", size: [.2, .2, .02], position: [0, 0, -.02], material: material(.5) }] },
            { mass: .05, inertia: [2e-5, 2e-5, 2e-5], position: [.005, -.004, .13], velocity: [0, 0, -.5],
                shapes: [{ type: "sphere", size: [.03], material: material(.2) }] },
        ];
    return {
        gravity: [0, 0, -9.81], envelope: h * .05, bins: [2, 2, 2], mode: "sliding", iterations: { normal: 0, sliding: 40 },
        tolerance: 1e-3, alpha: 0, recoverySpeed: 100000, fullInertia: false, bilateralIterations: 0, compiledQuirks, bodies, particles,
    };
}

let worst = 0;
let index = 0;
for (let k = 0; k < 3; ++k) {
    const sim = await createMulticoreSystem(wasm, scene(k));
    const nb = k < 2 ? 1 : 2;
    const first = rows[index++];
    assert.deepEqual(first.slice(0, 3), [k, 0, 0]);
    for (let step = 1; step <= 40; ++step) {
        const out = sim.step(dt);
        const state = rows[index++];
        const { rigidContacts, neighbors } = sim.container();
        assert.deepEqual(state.slice(0, 7), [k, step, 0, out.contacts, rigidContacts, neighbors, out.iterations]);
        worst = Math.max(worst, compare([out.residual], state.slice(7, 8), TOL, `scene ${k} step ${step} residual`));
        const values = out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
        for (const p of sim.particles()) values.push(...p.position, ...p.velocity);
        assert.equal(values.length, 13 * nb + 6 * 27);
        worst = Math.max(worst, compare(values, state.slice(8), TOL, `scene ${k} step ${step}`));
        const impulses = rows[index++];
        assert.deepEqual(impulses.slice(0, 3), [k, step, 1]);
        worst = Math.max(worst, compare(sim.impulses(), impulses.slice(3), TOL, `scene ${k} step ${step} impulses`));
        const density = rows[index++];
        assert.deepEqual(density.slice(0, 3), [k, step, 2]);
        worst = Math.max(worst, compare(sim.density(), density.slice(3), TOL, `scene ${k} step ${step} density`));
        // CalculateContactForces with GetBodyContactForce and GetBodyContactTorque,
        // then the forces on the particles.
        const forces = rows[index++];
        assert.deepEqual(forces.slice(0, 3), [k, step, 3]);
        const got = sim.particleContactForces().flatMap(b => [...b.force, ...b.torque]);
        for (const f of sim.fluidForces()) got.push(...f);
        worst = Math.max(worst, compare(got, forces.slice(3), TOL, `scene ${k} step ${step} forces`));
    }
}
assert.equal(index, rows.length);

// Invalid fluids are refused with the system unchanged.
const sim = await createMulticoreSystem(wasm, scene(0));
sim.step(dt);
const before = [sim.particles(), sim.density()];
for (const fluid of [{ rho: 0 }, { epsilon: -1 }, { artificialPressureDq: 0 }, { artificialPressure: 2 }, { enableViscosity: .5 }]) {
    assert.throws(() => sim.setParticles({ ...lattice(), kernelRadius: h, fluid }), RangeError);
}
assert.deepEqual([sim.particles(), sim.density()], before);

// The documented normalization differs from the compiled one.
const documented = await createMulticoreSystem(wasm, scene(0, false));
const compiled = await createMulticoreSystem(wasm, scene(0, true));
documented.step(dt);
compiled.step(dt);
assert.notDeepEqual(documented.density(), compiled.density());

// The largest fluid: 4096 particles with viscous rows, one step.
const big = await createMulticoreSystem(wasm, { iterations: { normal: 0, sliding: 5 }, bilateralIterations: 0 });
const positions = [];
for (let i = 0; i < 4096; ++i) positions.push([spacing * (i % 16), spacing * (Math.floor(i / 16) % 16), spacing * Math.floor(i / 256)]);
big.setParticles({ positions, kernelRadius: h, mass: .02, fluid: { enableViscosity: true, viscosity: .01 } });
big.step(dt);
assert.equal(big.density().length, 4096);
assert.equal(big.impulses().length, 4 * 4096);
const bytes = big.memory();
assert(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`multicore fluid: ${index} rows, largest error ${worst}; 4096 viscous particles in ${(bytes / 2 ** 20).toFixed(1)} MiB`);
