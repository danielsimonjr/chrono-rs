// NSC cohesion is a per-contact tensile impulse in N s.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);

{
    const world = await createSystem(module);
    const id = world.addBody({ radius: 0.5 });
    assert.equal(world.cohesionImpulse(id), 0);
    world.setContactCompliance(id, { normal: 1e-6, damping: 0.25 });
    world.setContactResistance(id, { spinning: 0.01 });
    const previous = world.checkpoint();
    const value = 0.0123456789;
    world.setCohesionImpulse(id, value);
    const saved = world.checkpoint();
    for (const bad of [undefined, null, false, "0", [], {}, -1, NaN, Infinity, Number.MIN_VALUE, Number.MAX_VALUE]) {
        assert.throws(() => world.setCohesionImpulse(id, bad), RangeError);
    }
    for (const bad of [-1, 0.5, 1, 2 ** 32, "0"]) {
        assert.throws(() => world.setCohesionImpulse(bad, value), RangeError);
        assert.throws(() => world.cohesionImpulse(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    // Preserve the declared value even while NSC is disabled. Only the
    // combined coefficient is rounded to single precision for the solver.
    world.reset();
    world.restore(saved);
    assert.equal(world.cohesionImpulse(id), value);
    world.setCohesionImpulse(id, 0);
    assert.deepEqual(world.checkpoint(), previous);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_cohesion_impulse(id, 0.125), 1);
    for (const bad of [-1, NaN, Infinity, Number.MIN_VALUE, Number.MAX_VALUE]) {
        assert.equal(wasm.set_cohesion_impulse(id, bad), 0);
    }
    assert.equal(wasm.set_cohesion_impulse(id + 1, 1), 0);
    assert.ok(Number.isNaN(wasm.cohesion_impulse(id + 1)));
    assert.equal(wasm.cohesion_impulse(id), 0.125);
}

function impact(world, solver) {
    world.setJointSolver(solver);
    world.setNsc({ friction: 0, recovery: 0 });
    const floor = world.addBody({ fixed: true, box: [8, 4, 1], position: [0, 0, -0.5] });
    const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.499] });
    world.setVelocity(ball, [0, 0, 0.0625]);
    return { floor, ball };
}

// With 0.25 N s available on both surfaces, the impulse can arrest
// separation in one step. Jz = -mass * vz = -0.125 N s.
for (const create of [createSystem, createShaftCoupledSystem]) {
    for (const solver of ["psor", "bb-contact"]) {
        const sim = await create(module);
        sim.train?.addShaft({ inertia: 1 });
        const world = sim.world ?? sim;
        const { floor, ball } = impact(world, solver);
        for (const id of [floor, ball]) world.setCohesionImpulse(id, 0.25);
        const copy = await create(module);
        copy.restore(sim.checkpoint());
        const dt = 0.001;
        for (const instance of [sim, copy]) {
            const rigid = instance.world ?? instance;
            assert.equal(rigid.cohesionImpulse(floor), 0.25);
            assert.equal(rigid.cohesionImpulse(ball), 0.25);
            instance.step(dt);
            near(dt * rigid.contactLoad(ball).force[2], -0.125);
            near(dt * rigid.contactLoad(floor).force[2], 0.125);
            near(rigid.state(ball).velocity[2], 0);
        }
        assert.deepEqual(sim.checkpoint(), copy.checkpoint());
    }
}

// The disk solver clamps at the lesser surface impulse. Convert a
// constant 2 N force to an impulse for each step size.
for (const dt of [1 / 64, 1 / 32]) {
    const world = await createSystem(module);
    const { floor, ball } = impact(world, "psor");
    const force = 2;
    world.setCohesionImpulse(floor, dt * force);
    world.setCohesionImpulse(ball, 0.25);
    world.step(dt);
    near(world.contactLoad(ball).force[2], -force);
    near(world.state(ball).velocity[2], 0.0625 - dt * force / 2);
}

// At the cone tip Chrono's spectral step uses successive gradient
// differences. A matrix product in a different order stalled here.
{
    const world = await createSystem(module);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0.5, recovery: 0 });
    const floor = world.addBody({ fixed: true, box: [4, 4, 1], position: [0, 0, -0.5] });
    const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.499] });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    world.setVelocity(ball, [0.25, 0, 0.25]);
    for (const id of [floor, ball]) world.setCohesionImpulse(id, 0.25);
    world.step(0.01);
    assert.ok(world.contactSolveStats().converged);
    const [fx, , fz] = world.contactLoad(ball).force;
    assert.ok(Math.abs(fz + 25) < 1e-8 && Math.abs(fx) < 1e-8);
}
