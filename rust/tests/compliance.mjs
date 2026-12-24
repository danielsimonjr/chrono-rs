// Per-surface NSC compliance, including dormant settings and coupled replay.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const rigid = { normal: 0, tangential: 0, rolling: 0, spinning: 0, damping: 0 };
const surface = { normal: 1e-5, tangential: 2e-5, rolling: 3e-4, spinning: 4e-4, damping: 0.01 };
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-8, a + " != " + b);

{
    const world = await createSystem(module);
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const id = world.addBody({ radius: 0.5 });
    assert.deepEqual(world.contactCompliance(id), rigid);
    const legacy = world.checkpoint();
    world.setContactCompliance(id, surface);
    world.contactCompliance(id).normal = 1;
    assert.deepEqual(world.contactCompliance(id), surface);
    const saved = world.checkpoint();
    for (const bad of [null, false, [], "0", 1, { friction: 1 }, { tangent: 1 }]) {
        assert.throws(() => world.setContactCompliance(id, bad), RangeError);
    }
    // Positive coefficients must remain positive and finite at float precision.
    for (const field of Object.keys(rigid)) {
        for (const value of [-1, Infinity, NaN, null, "1", true, Number.MIN_VALUE, Number.MAX_VALUE]) {
            assert.throws(() => world.setContactCompliance(id, { [field]: value }), RangeError);
        }
    }
    for (const bad of [-1, 0.5, 1, 2 ** 32, "0"]) {
        assert.throws(() => world.setContactCompliance(bad, surface), RangeError);
        assert.throws(() => world.contactCompliance(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    world.reset();
    world.setMeshContactMode("auto");
    world.restore(saved);
    assert.deepEqual(world.contactCompliance(id), surface);
    world.setContactCompliance(id, { tangential: 0.5 });
    assert.deepEqual(world.contactCompliance(id), { ...rigid, tangential: 0.5 });
    world.setContactCompliance(id, {});
    assert.deepEqual(world.checkpoint(), legacy);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_contact_compliance(id, 1, 2, 3, 4, 5), 1);
    assert.equal(wasm.set_contact_compliance(id, -1, 0, 0, 0, 0), 0);
    assert.equal(wasm.set_contact_compliance(id, 1, 0, NaN, 0, 0), 0);
    assert.equal(wasm.set_contact_compliance(id + 1, 1, 2, 3, 4, 5), 0);
    assert.equal(wasm.contact_compliance(id + 1), 0);
    assert.equal(wasm.contact_compliance(id), 5);
    const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 5);
    assert.deepEqual([...values], [1, 2, 3, 4, 5]);
}

// The two compliances add. The lesser damping is 1/64 s, so dt*(dt+damping)
// equals 1/2048. The normal and spin rows gain diagonal terms 1 and 4.
// At depth 1/64 m and closing speed 1 m/s the normal impulse is
// (1 + 0.5)/(1/2 + 1) = 1 N s. Spin impulse is -(1/8)/(4 + 4) = -1/64 N m s.
const dt = 1 / 64;
for (const create of [createSystem, createShaftCoupledSystem]) {
    for (const solver of ["psor", "bb-contact"]) {
        const sim = await create(module);
        const world = sim.world ?? sim;
        world.setMeshContactMode("auto");
        sim.train?.addShaft({ inertia: 1 });
        world.setJointSolver(solver);
        world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 1 });
        const a = world.addBody({ fixed: true, radius: 0.5 });
        const b = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 63 / 64] });
        world.setInertia(b, [0.25, 0.25, 0.25]);
        world.setVelocity(b, [0, 0, -1]);
        world.setAngularVelocity(b, [0, 0, 1 / 8]);
        for (const id of [a, b]) {
            world.setContactResistance(id, { spinning: 1 / 4 });
            world.setContactCompliance(id, { normal: 1 / 4096, spinning: 1 / 1024, damping: id === a ? dt : 2 * dt });
        }
        sim.step(dt);
        near(world.contactLoad(b).force[2], 64);
        near(world.contactLoad(a).force[2], -64);
        near(world.contactLoad(b).torque[2], -1);
        near(world.contactLoad(a).torque[2], 1);
        near(world.state(b).velocity[2], -0.5);
        near(world.state(b).angularVelocity[2], 1 / 16);

        const copy = await create(module);
        copy.restore(sim.checkpoint());
        const replay = copy.world ?? copy;
        for (const id of [a, b]) {
            assert.deepEqual(replay.contactCompliance(id), world.contactCompliance(id));
            assert.deepEqual(replay.contactResistance(id), world.contactResistance(id));
        }
        sim.step(dt);
        copy.step(dt);
        assert.deepEqual(replay.contactLoad(b), world.contactLoad(b));
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());

        // Each surface fits in a float, but the pair sum would overflow.
        for (const id of [a, b]) world.setContactCompliance(id, { normal: 2e38 });
        const pending = sim.checkpoint();
        const stats = world.contactSolveStats();
        assert.throws(() => sim.step(dt), RangeError);
        assert.deepEqual(sim.checkpoint(), pending);
        assert.deepEqual(world.contactLoad(b), replay.contactLoad(b));
        assert.deepEqual(world.contactSolveStats(), stats);
    }
}
