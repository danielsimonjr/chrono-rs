// ChLinkLockPrismatic ForceZ and LimitZ cushions, replayed from the CSV of link_force_prismatic.rs.
// Positions, velocities and travel within 1e-13, reactions within 1e-10.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("link-force-prismatic.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
let worst = 0;
const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });

async function setup(scene) {
    const world = await createSystem(module, [0, -10, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 100 });
    world.setMaxPenetrationRecoverySpeed(.5);
    const moving = scene === 3;
    const axis = moving ? [1, 0, 0] : [0, 0, 1];
    world.addBody({ fixed: !moving, mass: 6 });
    world.setInertia(0, [2, 3, 4]);
    world.addBody({ mass: 2 });
    world.setVelocity(1, axis.map(x => x * 1.25));
    world.setInertia(1, [.25, .5, 1]);
    if (moving) for (const body of [0, 1]) world.setOrientation(body, [.5, .5, .5, .5]);
    assert.equal(world.addPrismatic(0, 1, [0, moving ? .125 : 0, 0], axis), 0);
    const load = world.addSlideLoad(0);
    assert.equal(load, 0);
    if (scene === 0) {
        world.setSlideForce(load, "active", true);
        world.setSlideForce(load, "actuator", 5);
        world.setSlideForce(load, "stiffness", 40);
        world.setSlideForce(load, "damping", 3);
        world.setSlideForceModulation(load, "actuator", ramp(1, -0.4));
        world.setSlideForceModulation(load, "spring", ramp(1, 0.5));
    }
    if (scene === 1 || scene === 2) {
        const [cushion, k] = scene === 1 ? [.02, 20000] : [.01, 2000];
        world.setSlideLimit(load, "max", .03);
        world.setSlideLimit(load, "min", -.04);
        for (const name of ["maxCushion", "minCushion"]) world.setSlideLimit(load, name, cushion);
        for (const name of ["springMax", "springMin"]) world.setSlideLimit(load, name, k);
        for (const name of ["dampingMax", "dampingMin"]) world.setSlideLimit(load, name, 20);
        world.setSlideLimit(load, "active", true);
        world.setSlideLimit(load, "lowerRow", scene === 2);
        world.setSlideLimit(load, "upperRow", scene === 2);
    }
    if (scene === 2) {
        world.setSlideForce(load, "active", true);
        world.setSlideForce(load, "stiffness", 40);
        world.setSlideForce(load, "damping", 3);
        world.setPrismaticLimits(0, { min: -.04, max: .03 });
    }
    if (moving) {
        world.setSlideForce(load, "active", true);
        world.setSlideForce(load, "actuator", 4);
        world.setSlideForce(load, "stiffness", 25);
        world.setSlideForce(load, "damping", 2);
        world.setSlideForceModulation(load, "actuator",
            { kind: "sine", amplitude: 1.5, frequencyHz: 3, phase: .2, shift: .5 });
    }
    return { world, axis, slot: world.addAccumulator(1) };
}

assert.equal(rows.length, 96);
for (let scene = 0; scene < 4; ++scene) {
    let { world, axis, slot } = await setup(scene);
    for (let step = 1; step <= 24; ++step) {
        const row = rows[scene * 24 + step - 1];
        const load = step >= 8 && step <= 16 ? -6 : 6;
        assert.equal(row.length, 31);
        assert.deepEqual(row.slice(0, 5), [scene, step, step * dt, 0, load]);
        world.emptyAccumulator(1, slot);
        world.accumulateForce(1, slot, axis.map(x => x * load), world.state(1).position);
        if (step === 2 || step === 6) world.restore(world.checkpoint());
        world.step(dt);
        const guide = world.prismaticReaction(0);
        const travel = world.prismaticTravel(0);
        const { limit } = world.slideLoad(0);
        const inside = travel > limit.min && travel < limit.max;
        const violation = !limit.active || limit.penalty || inside ? 0
            : travel <= limit.min ? travel - limit.min : travel - limit.max;
        const values = [];
        for (const body of [0, 1]) {
            const { position, velocity, angularVelocity } = world.state(body);
            values.push(...position, ...velocity, ...angularVelocity);
        }
        values.push(...guide.force, ...guide.torque, travel, violation);
        assert.equal(values.length, row.length - 5);
        values.forEach((value, i) => {
            const col = i + 5, tol = col >= 23 && col < 29 ? 1e-10 : 1e-13;
            worst = Math.max(worst, Math.abs(value - row[col]));
            assert.ok(Math.abs(value - row[col]) <= tol,
                `scene=${scene} step=${step} field=${col}: ${value} vs ${row[col]}`);
        });
    }
}

{
    const { world } = await setup(0);
    const saved = world.checkpoint();
    assert.throws(() => world.addSlideLoad(5), RangeError);
    assert.throws(() => world.setSlideForce(0, "stiffness", NaN), RangeError);
    assert.throws(() => world.setSlideForce(0, "active", 1), RangeError);
    assert.throws(() => world.setSlideForce(1, "stiffness", 1), RangeError);
    assert.throws(() => world.setSlideLimit(0, "elevation", 1), RangeError);
    assert.throws(() => world.setSlideLimit(0, "max", Infinity), RangeError);
    assert.throws(() => world.setSlideForceModulation(0, "spring", { kind: "ramp", intercept: 1 }), RangeError);
    assert.throws(() => world.slideLoad(3), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}

if (process.env.REPORT_ERRORS) console.log("link_force_prismatic wasm worst error", worst);
