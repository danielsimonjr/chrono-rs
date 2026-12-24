// Rolling and spinning resistance in rigid and shaft-coupled NSC worlds.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const dt = 0.01;
const none = { rolling: 0, spinning: 0 };
const near3 = (actual, expected) => expected.forEach((v, i) =>
    assert.ok(Math.abs(actual[i] - v) < 1e-8, actual[i] + " != " + v));

{
    const world = await createSystem(module);
    world.setJointSolver("psor");
    const id = world.addBody({ radius: 0.5 });
    assert.deepEqual(world.contactResistance(id), none);
    const legacy = world.checkpoint();
    world.setContactResistance(id, { rolling: 0.125 });
    assert.deepEqual(world.contactResistance(id), { rolling: 0.125, spinning: 0 });
    world.setContactResistance(id, { spinning: 0.25 });
    world.contactResistance(id).spinning = 0;
    assert.deepEqual(world.contactResistance(id), { rolling: 0, spinning: 0.25 });
    const saved = world.checkpoint();
    for (const bad of [null, false, [], 1, "0", { friction: 0 }, { spin: 1 }]) {
        assert.throws(() => world.setContactResistance(id, bad), RangeError);
    }
    for (const key of ["rolling", "spinning"]) {
        for (const value of [-1, Infinity, NaN, null, "1", true]) {
            assert.throws(() => world.setContactResistance(id, { [key]: value }), RangeError);
        }
    }
    for (const bad of [-1, 0.5, 1, 2 ** 32, "0"]) {
        assert.throws(() => world.setContactResistance(bad, none), RangeError);
        assert.throws(() => world.contactResistance(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    // A dormant material survives a checkpoint with NSC disabled.
    world.reset();
    world.restore(saved);
    assert.deepEqual(world.contactResistance(id), { rolling: 0, spinning: 0.25 });
    world.setContactResistance(id, {});
    assert.deepEqual(world.checkpoint(), legacy);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_contact_resistance(id, 0.125, 0.25), 1);
    assert.equal(wasm.set_contact_resistance(id, -1, 0), 0);
    assert.equal(wasm.set_contact_resistance(id, 0, NaN), 0);
    assert.equal(wasm.set_contact_resistance(id + 1, 1, 2), 0);
    assert.equal(wasm.contact_resistance(id + 1), 0);
    assert.equal(wasm.contact_resistance(id), 2);
    const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 2);
    assert.deepEqual([...values], [0.125, 0.25]);
}

// The normal force is 20 N. No sliding friction acts, so the two torques
// come only from angular resistance. The lower and upper surfaces set the
// rolling and spinning limits respectively (2.5 and 1.25 N m).
for (const create of [createSystem, createShaftCoupledSystem]) {
    for (const [resistance, omega, torque] of [
        [{ spinning: 1 / 16 }, [0, 0, 4], [0, 0, -1.25]],
        // The impulse stops a slow spin without reversing it.
        [{ spinning: 1 / 16 }, [0, 0, -0.01], [0, 0, 0.25]],
        [{ rolling: 1 / 4 }, [3, 4, -5], [-1.5, -2, 0]],
        [{ rolling: 1 / 4, spinning: 1 / 16 }, [3, 4, -5], [-1.5, -2, 1.25]],
        [none, [3, 4, -5], [0, 0, 0]],
    ]) {
        const sim = await create(module, [0, 0, -10]);
        const world = sim.world ?? sim;
        world.setJointSolver("psor");
        sim.train?.addShaft({ inertia: 1 });
        world.setNsc({ friction: 0, restitution: 0, recovery: 0 });
        const a = world.addBody({ fixed: true, radius: 0.5 });
        const b = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.99] });
        world.setInertia(b, [0.25, 0.25, 0.25]);
        world.setContactResistance(a, { rolling: 1 / 8, spinning: 1 / 4 });
        world.setContactResistance(b, resistance);
        world.setAngularVelocity(b, omega);
        sim.step(dt);
        const reports = world.contactReports();
        assert.equal(reports.length, 1);
        near3(reports[0].force, world.contactLoad(reports[0].b).force);
        near3(reports[0].torque, world.contactLoad(reports[0].b).torque);
        near3(world.contactLoad(b).force, [0, 0, 20]);
        near3(world.contactLoad(b).torque, torque);
        near3(world.contactLoad(a).torque, torque.map(x => -x));
        near3(world.state(b).angularVelocity, omega.map((x, i) => x + dt * torque[i] / 0.25));
        near3(world.state(b).velocity, [0, 0, 0]);

        const copy = await create(module);
        copy.restore(sim.checkpoint());
        const replay = copy.world ?? copy;
        assert.deepEqual(replay.contactReports(), []);
        assert.deepEqual(replay.contactResistance(a), world.contactResistance(a));
        assert.deepEqual(replay.contactResistance(b), world.contactResistance(b));
        sim.step(dt);
        copy.step(dt);
        assert.deepEqual(replay.contactLoad(b), world.contactLoad(b));
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
}

// In coupled mode Chrono's torque projection changes the normal impulse.
// With μ = 1/8, J = (closing_speed + μ ω) / (1/m + μ²/I).
for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module, [0, 0, 0]);
    const world = sim.world ?? sim;
    sim.train?.addShaft({ inertia: 1 });
    world.setNsc({ friction: 0, restitution: 0, recovery: 0 });
    const a = world.addBody({ fixed: true, radius: 0.5 });
    const b = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.999] });
    world.setInertia(b, [0.2, 0.2, 0.2]);
    world.setVelocity(b, [0, 0, -1]);
    world.setAngularVelocity(b, [0, 0, 3]);
    const mu = 1 / 8;
    for (const id of [a, b]) world.setContactResistance(id, { spinning: mu, rolling: mu });
    world.setJointSolver("bb-contact");
    const copy = await create(module);
    copy.restore(sim.checkpoint());
    const J = (1 + mu * 3) / (0.5 + mu * mu / 0.2);
    for (const instance of [sim, copy]) {
        instance.step(dt);
        const body = (instance.world ?? instance).state(b);
        near3(body.velocity, [0, 0, J / 2 - 1]);
        near3(body.angularVelocity, [0, 0, 3 - mu * J / 0.2]);
    }
    assert.deepEqual(copy.checkpoint(), sim.checkpoint());
}

// The first step arrests the ball. Subsequent impulses balance oblique
// gravity and a constant external torque without slip, rolling or spin.
{
    const world = await createSystem(module, [0.05, -0.025, -10]);
    world.setJointSolver("psor");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0.5, recovery: 0, restitution: 0 });
    const floor = world.addBody({ fixed: true, box: [8, 4, 1], position: [0, 0, -0.5] });
    const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.499] });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    world.setVelocity(ball, [-0.002, 0.001, 0]);
    world.setAngularVelocity(ball, [0.005, 0.01, 0.00001]);
    for (const id of [floor, ball]) world.setContactResistance(id, { rolling: 1 / 64, spinning: 1 / 128 });
    assert.equal(world.contactSolveStats(), null);
    for (let i = 0; i < 100; i++) {
        world.applyTorque(ball, [0, 0, 0.05]);
        world.step(0.001);
        const stats = world.contactSolveStats();
        assert.ok(stats.converged && stats.relativeResidual <= 1e-11);
        assert.ok(stats.iterations > 0 && stats.iterations <= 300);
        const load = world.contactLoad(ball);
        near3(load.force, i ? [-0.1, 0.05, 20] : [3.9, -1.95, 20]);
        near3(load.torque, i ? [0, 0, -0.05] : [-1, -2, -0.052]);
        near3(world.state(ball).position, [0, 0, 0.499]);
    }
    world.restore(world.checkpoint());
    assert.equal(world.contactSolveStats(), null);
    world.setJointSolver("psor");
    world.step(0.001);
    assert.equal(world.contactSolveStats(), null);
}

// A saturated roll and spin can exhaust the coupled BB iteration budget.
// Preserve the diagnostic through failed steps and clear it on separation.
{
    const world = await createSystem(module, [0, 0, -10]);
    world.setJointSolver("psor");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0.5, recovery: 0, restitution: 0 });
    const floor = world.addBody({ fixed: true, box: [8, 4, 1], position: [0, 0, -0.5] });
    const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.499] });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    world.setVelocity(ball, [1, 0, 0]);
    world.setAngularVelocity(ball, [0, 2, 0.5]);
    for (const id of [floor, ball]) world.setContactResistance(id, { rolling: 1 / 64, spinning: 1 / 128 });
    world.step(0.001);
    const stats = world.contactSolveStats();
    assert.equal(stats.iterations, 300);
    assert.equal(stats.converged, false);
    assert.ok(Number.isFinite(stats.relativeResidual) && stats.relativeResidual > 1e-11);
    assert.throws(() => world.step(-1), RangeError);
    assert.deepEqual(world.contactSolveStats(), stats);
    world.setCollisionFilter(ball, 0, 0);
    world.step(0.001);
    assert.deepEqual(world.contactSolveStats(), { iterations: 1, relativeResidual: 0, converged: true });
}

// A coefficient that rounds to zero in Chrono's float contact rows must
// not turn a weak spin limit into a bilateral lock. The f64 disk solver
// can still use the same material, including after checkpoint restore.
for (const key of ["rolling", "spinning"]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setJointSolver("psor");
    world.setNsc({ friction: 0, restitution: 0, recovery: 0 });
    const a = world.addBody({ fixed: true, radius: 0.5 });
    const b = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.99] });
    world.setInertia(b, [0.2, 0.2, 0.2]);
    world.setVelocity(b, [0, 0, -1]);
    world.setAngularVelocity(b, [0, 0, 3]);
    for (const id of [a, b]) world.setContactResistance(id, { [key]: 1e-60 });
    for (const solver of ["bb-contact", "chrono-psor", "pjacobi", "apgd"]) {
        world.setJointSolver(solver);
        const saved = world.checkpoint();
        assert.throws(() => world.step(dt), RangeError);
        assert.deepEqual(world.checkpoint(), saved);
        assert.deepEqual(world.contactReports(), []);
        world.restore(saved);
    }
    world.setJointSolver("psor");
    world.step(dt);
    near3(world.state(b).angularVelocity, [0, 0, 3]);
    near3(world.contactLoad(b).torque, [0, 0, 0]);
}
