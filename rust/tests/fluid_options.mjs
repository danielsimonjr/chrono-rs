// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid, createCoupledSystem, createFlexibleSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const base = { h: 1, mass: 2, restDensity: 2, soundSpeed: 3 };
const zero = [0, 0, 0], dt = 0.01;
const periodic = { min: zero, max: [6, 1, 1], axes: [true, false, false] };
const options = { ...base, artificialViscosity: 0.5, periodic };

// One smoothing length apart across the X seam. At d = h the regularized
// velocity difference is 2 / 1.01 and the cubic gradient is 0.75 / pi.
const gradient = 0.75 / Math.PI;
for (const sign of [-1, 1]) for (const alpha of [0, 0.5, 2]) {
    const sim = await createFluid(module, { ...options, viscosity: 2, artificialViscosity: alpha });
    sim.addParticle([-0.5, 2, -3], [sign, 1, 0]);
    sim.addParticle([6.5, 2, -3], [-sign, -1, 0]);
    assert.deepEqual(sim.particle(0).position, [5.5, 2, -3]);
    assert.deepEqual(sim.particle(1).position, [0.5, 2, -3]);
    const before = sim.particle(0);
    const limits = sim.timeStepLimits();
    const a = sign > 0 ? 6 * alpha * gradient / 1.01 : 0;
    near(limits.courant, 1 / (3 + 2 / 1.01));
    if (a) near(limits.acceleration, Math.sqrt(1 / a));
    else assert.equal(limits.acceleration, Infinity);
    near(limits.recommended, 0.3 * limits.courant);
    assert.deepEqual(sim.particle(0), before);
    assert.equal(sim.time, 0);
    sim.step(dt, "euler");
    for (const i of [0, 1]) {
        const p = sim.particle(i);
        near(p.velocity[0], (i ? -1 : 1) * (sign - dt * a));
        assert.equal(p.velocity[1], i ? -1 : 1);
        near(p.density, 2 + dt * 4 * sign * gradient);
    }
}

// The legacy laminar path also damps tangential motion. Supplying alpha
// zero explicitly selects the unilateral law even with positive viscosity.
const legacy = await createFluid(module, { ...base, viscosity: 2 });
legacy.addParticle(zero, [0, 1, 0]);
legacy.addParticle([1, 0, 0], [0, -1, 0]);
legacy.step(dt, "euler");
near(legacy.particle(0).velocity[1], 1 - dt * 4 * gradient / 1.01);
await assert.rejects(createFluid(module, base), RangeError);

for (const method of ["euler", "midpoint"]) {
    // The acceleration bound wins over the sound speed for this gravity.
    const sim = await createFluid(module, { ...options, gravity: [0, 0, -100] });
    assert.throws(() => sim.timeStepLimits(), RangeError);
    assert.throws(() => sim.stepAdaptive(1), RangeError);
    sim.addParticle([5.99, 0, 0], [1, 0, 0]);
    const limits = sim.timeStepLimits();
    near(limits.courant, 1 / 3);
    near(limits.acceleration, 0.1);
    near(limits.recommended, 0.03);
    const used = method === "midpoint" ? sim.stepAdaptive(1) : sim.stepAdaptive(1, method);
    near(used, 0.03);
    near(sim.time, used);
    near(sim.particle(0).position[0], 0.02);
    near(sim.particle(0).position[2], method === "midpoint" ? -0.045 : 0);
    near(sim.particle(0).velocity[2], -3);
    assert.equal(sim.stepAdaptive(0.001, method), 0.001);
    const state = sim.particle(0), time = sim.time;
    for (const value of [0, -1, NaN, Infinity, "1", null, undefined, Number.MIN_VALUE]) {
        assert.throws(() => sim.stepAdaptive(value, method), RangeError);
    }
    assert.throws(() => sim.stepAdaptive(dt, "rk4"), RangeError);
    assert.deepEqual(sim.particle(0), state);
    assert.equal(sim.time, time);

    // The recommended duration can still drive a rapidly separating
    // pair to negative density. A failed stage must leave both states intact.
    const sparse = await createFluid(module, { ...options, mass: 1000 });
    sparse.addParticle([1, 0, 0], [-1, 0, 0]);
    sparse.addParticle([2, 0, 0], [1, 0, 0]);
    const before = [sparse.particle(0), sparse.particle(1)];
    assert.throws(() => sparse.stepAdaptive(1, method), RangeError);
    assert.equal(sparse.time, 0);
    assert.deepEqual([sparse.particle(0), sparse.particle(1)], before);
    assert.equal(sparse.stepAdaptive(1e-6, method), 1e-6);

    const all = await createFluid(module, { ...base, viscosity: 0, periodic: { min: zero, max: [8, 8, 8] } });
    all.addParticle([-15.75, 8, 23.75], [-1, 2, 1]);
    assert.deepEqual(all.particle(0).position, [0.25, 0, 7.75]);
    all.step(0.5, method);
    assert.deepEqual(all.particle(0).position, [7.75, 1, 0.25]);
}

// An Adami marker across the seam should behave like a nearby marker in
// an unbounded system. Coupled systems keep one clock and step operation.
const rigid = await createCoupledSystem(module, options);
const reference = await createCoupledSystem(module, { ...base, artificialViscosity: 0.5 });
for (const [sim, x] of [[rigid, 5.5], [reference, -0.5]]) {
    const wall = sim.addBody({ fixed: true, position: [x, 0, 0] });
    sim.attachMarker(wall, zero);
}
const flex = await createFlexibleSystem(module, options);
for (const p of [[5.5, 0, 0], [5.5, 1, 0], [5.5, 0, 1]]) flex.addNode(p, true);
flex.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
flex.attachMarker(0, [1, 0, 0]);
for (const sim of [reference, rigid, flex]) {
    assert.equal(sim.timeStepLimits, undefined);
    assert.throws(() => sim.fluidTimeStepLimits(), RangeError);
    assert.throws(() => sim.stepAdaptive(1), RangeError);
    sim.addParticle([sim === reference ? 0.5 : 6.5, 0, 0], [-1, 0, 0]);
    assert.deepEqual(sim.particle(0).position, [0.5, 0, 0]);
    if (sim === reference) sim.step(dt);
    else assert.equal(sim.stepAdaptive(dt, "midpoint"), dt);
    near(sim.time, dt);
    near(sim.particle(0).velocity[0], reference.particle(0).velocity[0]);
    near(sim.particle(0).density, reference.particle(0).density);
}
assert.ok(reference.fluidLoad(0).force[0] < 0);
near(rigid.fluidLoad(0).force[0], reference.fluidLoad(0).force[0]);
near(flex.markerForce(0)[0], reference.fluidLoad(0).force[0]);

// Translating a wall by whole periods must preserve its local lever arm.
// At 2**53 the spacing between representable X coordinates is 2 m. The
// marker's half-metre offset is representable only in a local frame.
async function translatedWalls(x) {
    const config = { ...base, viscosity: 0, periodic: { ...periodic, max: [8, 1, 1] } };
    const body = await createCoupledSystem(module, config);
    body.addBody({ fixed: true, position: [x, 0, 0] });
    body.attachMarker(0, [0.5, 0, 0]);
    const shell = await createFlexibleSystem(module, config);
    for (const p of [[x, 0, 0], [x + 2, 0, 0], [x, 0, 1]]) shell.addNode(p, true);
    shell.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
    shell.attachMarker(0, [0.75, 0.25, 0]);
    for (const sim of [body, shell]) sim.addParticle([0.5, 1, 0], zero, 2.05);
    const limits = [body.fluidTimeStepLimits(), shell.fluidTimeStepLimits()];
    for (const sim of [body, shell]) assert.equal(sim.stepAdaptive(dt), dt);
    return { limits, ...body.fluidLoad(0), marker: shell.markerForce(0),
        nodes: [shell.fluidLoad(0), shell.fluidLoad(1), shell.fluidLoad(2)] };
}

const origin = await translatedWalls(0);
assert.ok(origin.force[1] < 0);
near(origin.force[0], 0);
near(origin.torque[2], 0.5 * origin.force[1]);
near(origin.limits[0].acceleration, origin.limits[1].acceleration);
for (let axis = 0; axis < 3; ++axis) {
    near(origin.marker[axis], origin.force[axis]);
    near(origin.nodes[0][axis], 0.75 * origin.marker[axis]);
    near(origin.nodes[1][axis], 0.25 * origin.marker[axis]);
    near(origin.nodes[2][axis], 0);
}
assert.deepEqual(await translatedWalls(2 ** 53), origin);

// A wall approaching at 1 m/s produces an Adami ghost moving at 2 m/s.
// This affects the acceleration limit. Only fluid neighbors enter Courant.
const moving = { ...options, artificialViscosity: 8 };
const piston = await createCoupledSystem(module, moving);
const panel = await createFlexibleSystem(module, moving);
for (const sim of [piston, panel]) sim.addParticle([0.5, 0, 0]);
piston.addBody({ mass: 10, position: [5.5, 0, 0] });
piston.setVelocity(0, [1, 0, 0]);
piston.attachMarker(0, zero);
// Impulse each 10 kg node equally before attaching the marker.
for (const p of [[5.49, 0, 0], [5.49, 1, 0], [5.49, 0, 1]]) panel.addNode(p);
panel.addTriangle([0, 1, 2], { density: 600, thickness: 0.1, young: 1000, poisson: 0 });
for (let i = 0; i < 3; i++) panel.setLoad(i, [1000, 0, 0]);
panel.step(dt);
for (let i = 0; i < 3; i++) panel.setLoad(i, zero);
panel.attachMarker(0, [1, 0, 0]);
near(panel.node(0).velocity[0], 1);
near(panel.node(0).position[0], 5.5);
const bound = Math.sqrt(1.01 / (6 * moving.artificialViscosity * gradient));
for (const sim of [piston, panel]) {
    const solid = () => sim === piston ? sim.state(0) : sim.node(0);
    const snapshot = () => [sim.time, sim.particle(0), solid(), sim.fluidLoad(0)];
    const before = snapshot();
    const limits = sim.fluidTimeStepLimits();
    near(limits.courant, 1 / 3);
    near(limits.acceleration, bound);
    near(limits.recommended, 0.3 * bound);
    for (const method of ["euler", "rk4", null]) assert.throws(() => sim.stepAdaptive(dt, method), RangeError);
    for (const max of [0, -1, NaN, Infinity, null, "1"]) assert.throws(() => sim.stepAdaptive(max), RangeError);
    assert.deepEqual(snapshot(), before);
    const used = sim.stepAdaptive(1);
    near(used, limits.recommended);
    near(sim.time, before[0] + used);
    near(10 * solid().velocity[0] + base.mass * sim.particle(0).velocity[0], 10);
    assert.ok(sim.particle(0).velocity[0] > 0);
    const accepted = snapshot();
    assert.ok(sim.fluidTimeStepLimits().recommended > 0);
    assert.deepEqual(snapshot(), accepted);
}
near(panel.markerForce(0)[0], piston.fluidLoad(0).force[0]);
near(panel.particle(0).velocity[0], piston.particle(0).velocity[0]);

// An isolated free node has no mass. If the shell rejects a trial, the
// fluid must rewind to the same clock and preserve the last reaction.
panel.addNode([0, 0, 2]);
const panelState = () => [panel.time, panel.particle(0), panel.node(0), panel.markerForce(0)];
const accepted = panelState();
assert.throws(() => panel.stepAdaptive(dt), RangeError);
assert.deepEqual(panelState(), accepted);
assert.ok(panel.fluidTimeStepLimits().recommended > 0);

// Quintic support is 3h. A periodic axis must fit at least three support radii.
const quintic = await createFluid(module, { ...options, kernel: "quintic", periodic: { ...periodic, max: [9, 1, 1] } });
assert.equal(quintic.seed({ shape: "box", center: [9, 0, 0], size: [1, 1, 1], spacing: 1 }), 8);
for (let i = 0; i < 8; ++i) assert.ok([0.5, 8.5].includes(quintic.particle(i).position[0]));
for (const create of [createFluid, createCoupledSystem, createFlexibleSystem]) {
    for (const key of ["artificialViscosity", "viscosity"]) {
        for (const value of [null, -0.1, false, "1", Infinity, NaN]) {
            await assert.rejects(create(module, { ...options, [key]: value }), RangeError);
        }
    }
    await assert.rejects(create(module, { ...options, kernel: "quintic" }), RangeError);
    for (const invalid of [null, false, [], {}, { min: zero, max: [6, 1, 1] },
        { ...periodic, min: [0, 0] }, { ...periodic, max: [6, 1, 0] }, { ...periodic, max: [5.99, 1, 1] },
        { ...periodic, min: [0, 0, NaN] }, { ...periodic, min: [-1e308, 0, 0], max: [1e308, 1, 1] },
        ...[null, [true], [1, 0, 0], [true, false, "false"], Array(3)].map(axes => ({ ...periodic, axes }))]) {
        await assert.rejects(create(module, { ...options, periodic: invalid }), RangeError);
    }
}
