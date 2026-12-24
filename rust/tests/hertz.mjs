// Material-based Hertz contact through the rigid and coupled Wasm APIs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem, createCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const dt = 0.001;
const defaults = { young: 2e5, poisson: 0.3 };
const lower = { young: 131072, poisson: 0.25 };
const upper = { young: 262144, poisson: -0.125 };
// Chrono computes the composite material in single precision.
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-6 * Math.max(1, Math.abs(b)), a + " != " + b);
const near3 = (v, expected) => expected.forEach((x, i) => near(v[i], x));

{
    const world = await createSystem(module);
    world.setSpringDamper();
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const i = world.addBody({ radius: 0.5 });
    const legacy = world.checkpoint();
    assert.equal(world.hertz(), false);
    assert.deepEqual(world.hertzMaterial(i), defaults);
    world.setHertz(true);
    const active = world.checkpoint();
    for (const bad of [undefined, null, 0, 1, "true", {}, []]) {
        assert.throws(() => world.setHertz(bad), RangeError);
    }
    for (const bad of [undefined, null, {}, [], { young: 1 }, { poisson: 0 },
        { ...lower, friction: 1 },
        ...[NaN, Infinity, "1", 0, -1, Number.MAX_VALUE, Number.MIN_VALUE].map(young => ({ ...lower, young })),
        ...[NaN, Infinity, "0", -1, 0.5, 0.5 - Number.EPSILON].map(poisson => ({ ...lower, poisson }))]) {
        assert.throws(() => world.setHertzMaterial(i, bad), RangeError);
    }
    for (const bad of [-1, 0.5, 1, 2 ** 32, "0"]) {
        assert.throws(() => world.setHertzMaterial(bad, lower), RangeError);
        assert.throws(() => world.hertzMaterial(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), active);
    world.setHertz(false);
    assert.deepEqual(world.checkpoint(), legacy);
    world.setNsc();
    const hard = world.checkpoint();
    // Hertz forces make the system a ChSystemSMC and replace NSC; NSC replaces them again.
    world.setHertz(true);
    assert.deepEqual(world.checkpoint(), active);
    world.setNsc();
    assert.equal(world.hertz(), false);
    assert.deepEqual(world.checkpoint(), hard);
    world.setNsc(null);

    // Materials survive a restart even with the default penalty law active.
    world.setHertzMaterial(i, lower);
    const restored = await createSystem(module);
    restored.setSpringDamper();
    restored.setMeshContactMode("auto");
    restored.restore(world.checkpoint());
    assert.equal(restored.hertz(), false);
    restored.hertzMaterial(i).young = 1;
    assert.deepEqual(restored.hertzMaterial(i), lower);
    restored.setHertzMaterial(i, defaults);
    assert.deepEqual(restored.checkpoint(), legacy);
    restored.restore(active);
    assert.equal(restored.hertz(), true);
    restored.reset();
    restored.setMeshContactMode("auto");
    assert.equal(restored.hertz(), false);
}

// Check the low-level ABI independently of the JavaScript validators.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const i = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_hertz(2), 0);
    assert.equal(wasm.hertz(), 0);
    assert.equal(wasm.set_hertz_material(i, lower.young, lower.poisson), 1);
    assert.equal(wasm.set_hertz_material(i, 0, 0), 0);
    assert.equal(wasm.set_hertz_material(i + 1, 1, 0), 0);
    assert.equal(wasm.hertz_material(i + 1), 0);
    assert.equal(wasm.hertz_material(i), 2);
    const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 2);
    assert.deepEqual([...values], [lower.young, lower.poisson]);
}

// With no overrides, the 2 kg fixed body still contributes to reduced mass.
// Default restitution 0.4 gives this normal load, and slip saturates at mu = 0.6.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ mass: 2, fixed: true, radius: 0.5 });
    const b = world.addBody({ mass: 3, radius: 0.5, position: [0, 0, 0.99] });
    world.setVelocity(b, [50, 0, -0.2]);
    world.setHertz(true);
    world.step(dt);
    const normal = 85.0007841726061;
    near3(world.contactLoad(b).force, [-0.6 * normal, 0, normal]);
}

// Mixed material, reduced mass 1.5 kg, effective radius 3/16 m, overlap
// 1/64 m. The upper sphere's spin adds 0.05 m/s at the contact witness.
const compliance = m => (1 - m.poisson ** 2) / m.young;
const shear = m => 2 * (2 - m.poisson) * (1 + m.poisson) / m.young;
const root = Math.sqrt(3 / 16 / 64);
const sn = 2 * root / (compliance(lower) + compliance(upper));
const st = 8 * root / (shear(lower) + shear(upper));
const log = Math.log(0.25);
const damping = s => -2 * log / Math.hypot(Math.PI, log) * Math.sqrt(5 / 6 * 1.5 * s);
const normal = 2 / 3 * sn / 64 + damping(sn) * 0.25;
const tangent = (dt * st + damping(st)) * 0.15;
assert.ok(tangent < 0.25 * normal);

const fluidOptions = { h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0 };
for (const create of [createSystem, createShaftCoupledSystem, source => createCoupledSystem(source, fluidOptions)]) {
    const sim = await create(module);
    const world = sim.world ?? sim;
    world.setMeshContactMode("auto");
    const a = world.addBody({ mass: 6, radius: 0.75 });
    const b = world.addBody({ mass: 2, radius: 0.25, position: [0, 0, 63 / 64] });
    sim.train?.addShaft({ inertia: 1 });
    if (sim.attachMarker) {
        sim.attachMarker(a, [0, 3, 0]);
        sim.addParticle([0, 0, 10]);
    }
    world.setHertz(true);
    world.setHertzMaterial(a, lower);
    world.setHertzMaterial(b, upper);
    for (const [id, value] of [[a, 0.25], [b, 0.5]]) {
        const material = { friction: value, restitution: value, stiffness: 0, damping: 0 };
        world.setMaterial(id, material);
        assert.deepEqual(world.surfaceSettings(id).material, material);
    }
    world.setVelocity(b, [0.1, 0, -0.25]);
    world.setAngularVelocity(b, [0, -0.2, 0]);
    sim.step(dt);
    near3(world.contactLoad(a).force, [tangent, 0, -normal]);
    near3(world.contactLoad(b).force, [-tangent, 0, normal]);
    near3(world.contactLoad(a).torque, [0, 0.75 * tangent, 0]);
    near3(world.contactLoad(b).torque, [0, 0.25 * tangent, 0]);
    near(world.state(b).velocity[2], -0.25 + dt * normal / 2);
    if (!sim.checkpoint) continue;

    const copy = await create(module);
    copy.restore(sim.checkpoint());
    const replay = copy.world ?? copy;
    assert.equal(replay.hertz(), true);
    assert.deepEqual(replay.hertzMaterial(a), lower);
    assert.deepEqual(replay.hertzMaterial(b), upper);
    for (let i = 0; i < 5; ++i) {
        sim.step(dt);
        copy.step(dt);
        assert.deepEqual(replay.contactLoad(b), world.contactLoad(b));
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
    world.applyForce(b, [0, 0, Number.MAX_VALUE]);
    const pending = sim.checkpoint();
    const previous = world.contactLoad(b);
    assert.throws(() => sim.step(4), RangeError);
    assert.deepEqual(sim.checkpoint(), pending);
    assert.deepEqual(world.contactLoad(b), previous);
}
