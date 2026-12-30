// ChLinkLockPrismatic::LimitZ on one-sided, switched and moving guides.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-prismatic-limits.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, min = -1 / 32, max = 1 / 64;

async function setup(scene) {
    const system = scene === 4 ? await createShaftCoupledSystem(module, [0, -10, 0]) : null;
    const world = system?.world ?? await createSystem(module, [0, -10, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 100 });
    world.setMaxPenetrationRecoverySpeed(.5);
    const axis = scene === 2 ? [1, 0, 0] : [0, 0, 1];
    world.addBody({ fixed: scene !== 3, mass: 6 });
    world.setInertia(0, [2, 3, 4]);
    world.addBody({ mass: 2 });
    world.setVelocity(1, axis.map(x => x * (scene === 1 ? -1.25 : 1.25)));
    world.setInertia(1, [.25, .5, 1]);
    if (scene === 2) {
        for (const body of [0, 1]) world.setOrientation(body, [.5, .5, .5, .5]);
    }
    const anchor = [0, scene === 2 ? .125 : 0, 0];
    assert.equal(world.addPrismatic(0, 1, anchor, axis), 0);
    if (system) {
        system.train.addShaft({ inertia: .5, speed: 1.25 });
        system.coupleTranslation(0, 1, [0, 0, 1], [0, 0, 0]);
    }
    return { world, system, axis, slot: world.addAccumulator(1) };
}

// Restore during sustained load at each stop and compare every subsequent reaction and position.
for (const scene of [0, 1]) {
    const { world, axis, slot } = await setup(scene);
    world.setPrismaticLimits(0, { min, max });
    const advance = w => {
        w.emptyAccumulator(1, slot);
        w.accumulateForce(1, slot, axis.map(x => x * (scene ? -128 : 128)), w.state(1).position);
        w.step(dt);
        const rows = Array.from(w.stateGatherReactions());
        assert.equal(rows.length, 7);
        assert.ok(rows[6 - scene] > 0 && rows[5 + scene] === 0);
        return [w.state(1).position, rows];
    };
    for (let i = 0; i < 8; ++i) world.step(dt);
    advance(world);
    const restored = await createSystem(module, [0, -10, 0]);
    restored.restore(world.checkpoint());
    for (let i = 0; i < 8; ++i) assert.deepEqual(advance(restored), advance(world));
}

assert.equal(rows.length, 144);
for (const scene of [0, 1, 2, 3, 4, 5]) {
    const { world, system, axis, slot } = await setup(scene);
    if (scene === 5) {
        const state = world.stateGather();
        assert.equal(state.x.length, 7);
        state.x[0] = 0.125;
        state.x[2] = max;
        world.stateScatter(state.x, state.v, 0);
    }
    const engine = system ?? world;
    const limits = scene === 0 ? { max } : scene === 1 ? { min } : { min, max };
    world.setPrismaticLimits(0, limits);
    for (let step = 1; step <= 24; ++step) {
        const row = rows[scene * 24 + step - 1];
        if (scene === 2 && step === 4) world.setPrismaticLimits(0, null);
        if (scene === 2 && step === 6) world.setPrismaticLimits(0, limits);
        const travel = world.prismaticLimits(0);
        const flags = Number(travel?.min != null) + 2 * Number(travel?.max != null);
        const load = ((step >= 8 && step <= 16) !== (scene === 1)) ? -128 : 128;
        assert.equal(row.length, 34);
        assert.deepEqual(row.slice(0, 5), [scene, step, step * dt, flags, load]);
        const old = world.state(1), oldSpeed = system?.train.state(0).speed;
        world.emptyAccumulator(1, slot);
        if (system) system.train.setTorque(0, load);
        else world.accumulateForce(1, slot, axis.map(x => x * load), old.position);
        if (step === 2 || step === 6) {
            engine.restore(engine.checkpoint());
            assert.deepEqual(world.prismaticLimits(0), travel);
        }
        engine.step(dt);
        const shaft = [0, 0, 0];
        if (system) {
            const { angle, speed } = system.train.state(0);
            const axial = system.shaftBodyState(0).chronoReaction.shaft;
            assert.ok(Math.abs(.5 * (speed - oldSpeed) - dt * (load - axial)) < 1e-12);
            shaft[0] = angle;
            shaft[1] = speed;
            shaft[2] = axial;
        }
        const axial = system ? shaft[2] : load;
        const guide = world.prismaticReaction(0);
        const [a, b] = world.prismaticReactions(0);
        assert.deepEqual(a.force, guide.force);
        assert.deepEqual(a.torque, guide.torque);
        const velocity = world.state(1).velocity;
        for (let i = 0; i < 3; ++i) {
            assert.equal(a.force[i], -b.force[i]);
            const impulse = 2 * (velocity[i] - old.velocity[i]);
            const applied = axial * axis[i] - (i === 1 ? 20 : 0) - guide.force[i];
            assert.ok(Math.abs(impulse - dt * applied) < 1e-12);
        }
        const values = [];
        for (const body of [0, 1]) {
            const { position, velocity, angularVelocity } = world.state(body);
            values.push(...position, ...velocity, ...angularVelocity);
        }
        values.push(...guide.force, ...guide.torque, world.prismaticTravel(0), world.prismaticViolation(0), ...shaft);
        assert.equal(values.length, row.length - 5);
        values.forEach((value, i) => {
            const col = i + 5, tol = (col >= 23 && col < 29) || col === 33 ? 1e-10 : 1e-13;
            assert.ok(Math.abs(value - row[col]) <= tol,
                `scene=${scene} step=${step} field=${col}: ${value} vs ${row[col]}`);
        });
    }
}

{
    const { world } = await setup(0);
    const plain = world.checkpoint();
    assert.equal(world.prismaticLimits(0), null);
    world.setPrismaticLimits(0, { max });
    assert.deepEqual(world.prismaticLimits(0), { min: null, max });
    world.setPrismaticLimits(0, world.prismaticLimits(0));
    world.setPrismaticLimits(0, null);
    assert.deepEqual(world.checkpoint(), plain);
    world.setPrismaticLimits(0, { min: 0, max: 0 });
    world.step(dt);
    assert.equal(world.prismaticTravel(0), 0);
    const saved = world.checkpoint(), prior = world.prismaticReactions(0);
    for (const bad of [undefined, {}, [], { min: 1, max: 0 }, { min: Infinity }, { max: NaN },
        { min: "0" }, { max, extension: true }, { min: null, max: null }]) {
        assert.throws(() => world.setPrismaticLimits(0, bad), RangeError);
    }
    for (const handle of [-1, .5, 1]) {
        assert.throws(() => world.setPrismaticLimits(handle, { min }), RangeError);
        assert.throws(() => world.prismaticLimits(handle), RangeError);
        assert.throws(() => world.prismaticTravel(handle), RangeError);
        assert.throws(() => world.prismaticViolation(handle), RangeError);
    }
    assert.throws(() => world.step(0), RangeError);
    assert.deepEqual(world.prismaticReactions(0), prior);
    assert.deepEqual(world.checkpoint(), saved);
}

// The hydraulic QR solve cannot interpret a unilateral stop as a lock.
{
    const { world } = await setup(0);
    world.addHydraulic(0, 1, { anchorA: [0, 0, -1], anchorB: [0, 0, 0] });
    const markers = world.hydraulicMarkers([{}]);
    world.setPrismaticLimits(0, { min, max });
    const saved = world.checkpoint();
    assert.throws(() => world.stepMarkerHydraulics(dt, markers), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}
