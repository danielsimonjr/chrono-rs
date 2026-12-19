// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid, createCoupledSystem, createFlexibleSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const base = { h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 0 };
const zero = [0, 0, 0], dt = 0.001;
const gradient = 0.75 / Math.PI;
const neighbor = 0.5 / Math.PI; // m W(h)
const self = 2 * (1 - 1.5 * 0.01 ** 2 + 0.75 * 0.01 ** 3) / Math.PI;
const shepard = rho => neighbor / (1e-7 + neighbor / rho);
const state = (sim, n) => Array.from({ length: n }, (_, i) => sim.particle(i));

// Two neighbors with unequal densities and an isolated particle. Diagnostics
// describe the current state without changing it or the simulation time.
const fluid = await createFluid(module, { ...base, gravity: [0, 0, -2] });
fluid.addParticle(zero, [1, 0, 0], 2);
fluid.addParticle([1, 0, 0], [-1, 0, 0], 4);
fluid.addParticle([4, 0, 0], zero, 3);
const before = state(fluid, 3);
const report = fluid.fluidDiagnostics({ spacing: 2 });
assert.equal(report.length, 3);
const filtered = fluid.fluidDiagnostics({ spacing: 2, threshold: 1 });
for (const i of [0, 1]) {
    const row = report[i];
    const ax = (i ? 1 : -1) * 2 * 18 / 16 * gradient;
    near(row.acceleration[0], ax);
    near(row.force[0], 2 * ax);
    assert.deepEqual(row.acceleration.slice(1), [0, -2]);
    assert.deepEqual(row.force.slice(1), [0, -4]);
    near(row.densityRate, 4 * gradient);
    near(row.positionDivergence, 8 * gradient);
    assert.equal(row.freeSurface, true);
    assert.equal(filtered[i].freeSurface, false);
    assert.equal(row.fluidNeighbors, 1);
    assert.equal(row.boundaryNeighbors, 0);
    near(row.summedDensity, self + neighbor);
    near(row.shepardDensity, shepard(before[1 - i].density));
}
assert.equal(report[2].fluidNeighbors, 0);
assert.equal(report[2].shepardDensity, 3);
near(report[2].summedDensity, self);
assert.equal(fluid.fluidDiagnostics({ spacing: 1, threshold: 0 })[2].freeSurface, false);
assert.deepEqual(state(fluid, 3), before);

// A manual pass uses the old densities for every particle and immediately
// refreshes pressure. It leaves the earlier diagnostic snapshots intact.
for (const [method, key, applied] of [[undefined, "shepardDensity", 2], ["summation", "summedDensity", 3]]) {
    assert.equal(fluid.reinitializeDensity(method), applied);
    assert.equal(fluid.time, 0);
    for (const [i, p] of state(fluid, 3).entries()) {
        near(p.density, report[i][key]);
        near(p.pressure, 9 * (report[i][key] - 2));
        assert.deepEqual(p.position, before[i].position);
        assert.deepEqual(p.velocity, before[i].velocity);
    }
}

// A periodic marker contributes to summation and the instantaneous rates.
// Shepard requires another fluid particle, so this one remains unchanged.
const periodic = { min: zero, max: [6, 1, 1], axes: [true, false, false] };
const coupled = { ...base, periodic, artificialViscosity: 0.5 };
const rigid = await createCoupledSystem(module, coupled);
rigid.attachMarker(rigid.addBody({ fixed: true, position: [5.5, 0, 0] }), zero);
const flex = await createFlexibleSystem(module, coupled);
const material = { density: 60, thickness: 0.1, young: 1000, poisson: 0 };
for (const p of [[5.5, 0, 0], [5.5, 1, 0], [5.5, 0, 1]]) flex.addNode(p, true);
flex.addTriangle([0, 1, 2], material);
flex.attachMarker(0, [1, 0, 0]);
for (const sim of [rigid, flex]) {
    sim.addParticle([0.5, 0, 0], [-1, 0, 0]);
    const previous = sim.fluidLoad(0);
    const [row] = sim.fluidDiagnostics({ spacing: 1 });
    assert.equal(row.fluidNeighbors, 0);
    assert.equal(row.boundaryNeighbors, 1);
    near(row.acceleration[0], 3 * gradient / 1.01);
    near(row.densityRate, 4 * gradient);
    near(row.positionDivergence, gradient);
    near(row.summedDensity, self + neighbor);
    assert.equal(row.shepardDensity, 2);
    assert.equal(sim.reinitializeDensity("shepard"), 0);
    assert.equal(sim.particle(0).density, 2);
    assert.equal(sim.reinitializeDensity("summation"), 1);
    near(sim.particle(0).density, self + neighbor);
    assert.deepEqual(sim.fluidLoad(0), previous);
    assert.deepEqual(sim.findParticlesInBox({ size: [12, 2, 2] }), [0]);
}

for (const create of [createFluid, createCoupledSystem, createFlexibleSystem]) {
    // The minimum kernel distance applies to self and coincident neighbors.
    const tait = await create(module, { ...base, eos: "tait", basePressure: 1,
        densityReinit: { interval: 1, method: "summation" } });
    assert.deepEqual(tait.fluidDiagnostics({ spacing: 1 }), []);
    assert.equal(tait.reinitializeDensity(), 0);
    tait.addParticle(zero);
    tait.addParticle(zero);
    tait.step(dt);
    near(tait.particle(0).density, 2 * self);
    near(tait.particle(0).pressure, 1 + (18 / 7) * (self ** 7 - 1));

    // Default scheduled method is Shepard. After a manual pass the next
    // two successful whole steps count, including adaptive symplectic steps.
    const scheduled = await create(module, { ...base, densityReinit: { interval: 2 } });
    const control = await create(module, base);
    for (const sim of [scheduled, control]) {
        sim.addParticle(zero);
        sim.addParticle([1, 0, 0]);
        sim.step(dt);
        assert.equal(sim.particle(0).density, 2);
        assert.equal(sim.reinitializeDensity("summation"), 2);
        assert.throws(() => sim.step(0), RangeError);
        sim.fluidDiagnostics({ spacing: 1 });
        assert.equal(sim.stepAdaptive(dt, "symplectic"), dt);
    }
    assert.deepEqual(state(scheduled, 2), state(control, 2));
    scheduled.step(dt);
    control.step(dt);
    assert.notDeepEqual(state(scheduled, 2), state(control, 2));
    assert.equal(control.reinitializeDensity("shepard"), 2);
    assert.deepEqual(state(scheduled, 2), state(control, 2));
    near(scheduled.time, 3 * dt);

    // Full extents, inclusive faces and insertion order for rotated boxes.
    const box = await create(module, { ...base, densityReinit: { interval: 0xffffffff } });
    const size = [2, 1, 1];
    assert.deepEqual(box.findParticlesInBox({ size }), []);
    for (const p of [[-1, 0, 0], [1, 0, 0], [0, 1.25, 0], [0, -1.25, 0], zero, [0, 0, 0.5]]) box.addParticle(p);
    assert.deepEqual(box.findParticlesInBox({ size }), [0, 1, 4, 5]);
    const rotation = new Float64Array([2, 0, 0, 2]);
    assert.deepEqual(box.findParticlesInBox({ size: [3, 0.5, 0.5], rotation }), [2, 3, 4]);
    assert.deepEqual(box.findParticlesInBox({ center: [1, 0, 0], size: [0.1, 0.1, 0.1] }), [1]);
    for (const k of [Math.SQRT1_2, Number.MIN_VALUE, Number.MAX_VALUE]) {
        assert.deepEqual(box.findParticlesInBox({ size: [2.5, 1, 1], rotation: [k, 0, 0, k] }), [2, 3, 4, 5]);
    }

    const saved = state(box, 6);
    for (const method of ["invalid", "Shepard", 0, false, null]) {
        assert.throws(() => box.reinitializeDensity(method), RangeError);
        await assert.rejects(create(module, { ...base, densityReinit: { interval: 1, method } }), RangeError);
    }
    for (const densityReinit of [null, [], false, {}, ...[0, -1, 1.5, 2 ** 32, "2", NaN, Infinity].map(interval => ({ interval }))]) {
        await assert.rejects(create(module, { ...base, densityReinit }), RangeError);
    }
    for (const invalid of [null, {}, { spacing: 0 }, { spacing: -1 }, { spacing: Infinity }, { spacing: "1" },
        { spacing: 1, threshold: null }, { spacing: 1, threshold: -1 }, { spacing: 1, threshold: NaN }]) {
        assert.throws(() => box.fluidDiagnostics(invalid), RangeError);
    }
    for (const invalid of [null, {}, { size: [1, 2] }, { size: [1, 0, 1] }, { size: [-1, 2, 1] },
        { size: [1, NaN, 2] }, { size, center: [1, 2, Infinity] }, { size, rotation: [0, 0, 0, 0] },
        { size, rotation: [1, 2, 3] }, { size, rotation: [0, 0, NaN, 1] }]) {
        assert.throws(() => box.findParticlesInBox(invalid), RangeError);
    }
    assert.deepEqual(state(box, 6), saved);
}

// A periodic image can be a neighbor without lying in the selection box.
const wrapped = await createFluid(module, { ...base, periodic });
wrapped.addParticle([-0.25, 0, 0]);
wrapped.addParticle([0.25, 0, 0]);
assert.equal(wrapped.fluidDiagnostics({ spacing: 1 })[0].fluidNeighbors, 1);
assert.deepEqual(wrapped.findParticlesInBox({ size: [1, 1, 1] }), [1]);

// Collapse a shell on the due step. Retrying after removing the load must
// still run the pending density update and commit both systems together.
const panel = await createFlexibleSystem(module, { ...base, densityReinit: { method: "summation", interval: 2 } });
panel.addNode(zero, true);
panel.addNode([1, 0, 0], true);
panel.addNode([0, 1, 0]);
panel.addTriangle([0, 1, 2], material);
panel.addParticle([0, 0, 3]);
panel.step(dt);
panel.setLoad(2, [0, -1, 0]);
assert.throws(() => panel.step(1), RangeError);
assert.equal(panel.time, dt);
assert.equal(panel.particle(0).density, 2);
panel.setLoad(2, zero);
panel.step(dt);
near(panel.particle(0).density, self);
near(panel.time, 2 * dt);
