// Replay bodies on stiff bushings that land on a floor through WebAssembly, against the ChSolverADMM table of
// src/tests/rust/bushing-contact.sh. The native replay (bushing_contact.rs) uses the same table and limits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [DT, ENVELOPE] = [1e-3, 0.005];
const LIMITS = { position: 1e-7, rotation: 1e-6, velocity: 1e-5, "angular velocity": 1e-4, force: 0.5 };

const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
const qrot = (q, v) => qmul(qmul(q, [0, ...v]), qconj(q)).slice(1);
const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];
const add = (...v) => v[0].map((_, i) => v.reduce((sum, a) => sum + a[i], 0));
const distance = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));

function prepare(world, friction, top) {
    world.setNsc({ friction, restitution: 0, bounceThreshold: 0, recovery: 1, maxRecoverySpeed: 0.6 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.setBbContactSettings({ maxIterations: 4096 });
    world.setJointSolver("bb-contact");
    const floor = world.addBody({ fixed: true, box: [40, 40, 1], position: [0, 0, top - 0.5] });
    world.setCollisionEnvelope(floor, ENVELOPE);
    return floor;
}

async function table(friction) {
    const world = await createSystem(module, [0, 0, -9.81]);
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    prepare(world, friction, 0);
    const [position, velocity, spin] = [[0.1, -0.05, 0.402], [0.6, -0.2, -0.3], [0.1, -0.2, 0.8]];
    const orientation = qaxis([0, 0, 1], 0.3);
    const top = world.addBody({ mass: 40, position });
    world.setInertia(top, [1.2, 1.7, 2.6]);
    world.setOrientation(top, orientation);
    world.setVelocity(top, velocity);
    world.setAngularVelocity(top, spin);
    const balls = [[0.4, 0.05, -0.3], [-0.3, 0.3, -0.3], [-0.25, -0.35, -0.3]].map((offset, k) => {
        const arm = qrot(orientation, offset);
        const foot = world.addBody({ mass: 2, position: add(position, arm), radius: 0.1 });
        world.setInertia(foot, [0.008, 0.009, 0.01]);
        world.setOrientation(foot, orientation);
        world.setVelocity(foot, add(velocity, cross(spin, arm)));
        world.setAngularVelocity(foot, spin);
        world.setCollisionEnvelope(foot, ENVELOPE);
        const [stiffness, damping] = [new Array(36).fill(0), new Array(36).fill(0)];
        for (let i = 0; i < 3; i++) {
            stiffness[7 * i] = (3 + i + k) * 1e7;
            damping[7 * i] = 2e4;
            stiffness[7 * (i + 3)] = (2 + i) * 1e4;
            damping[7 * (i + 3)] = 60;
        }
        if (k === 1) [stiffness[4], stiffness[24], damping[9]] = [2e5, -1e5, 40];
        world.addBushing(top, foot, {
            position: add(position, qrot(orientation, add(offset, [0.02, -0.01, 0.12]))),
            rotation: qmul(qmul(orientation, qaxis([1, 0, 0], 0.2 * k)), qaxis([0, 1, 0], 0.1)),
            stiffness, damping,
        });
        return foot;
    });
    return { world, bodies: [top, ...balls], balls, step: () => world.step(DT) };
}

async function axle(top) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setMeshContactMode("auto");
    const { world } = system;
    const ground = prepare(world, 0.8, top);
    const chassis = world.addBody({ mass: 1200, position: [0, 0, 1] });
    world.setInertia(chassis, [400, 900, 1000]);
    world.addPrismatic(chassis, ground, [0, 0, 1], [0, 0, 1]);
    const json = await readFile(new URL(
        "../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json", import.meta.url), "utf8");
    const { spindles } = system.addDoubleWishbone(chassis, json, [1.3, 0, 0.05], [4, -6]);
    for (const id of spindles) {
        world.setCollisionRadius(id, 0.47);
        world.setCollisionEnvelope(id, ENVELOPE);
    }
    return { world, bodies: [chassis, ...spindles], balls: spindles, step: () => system.step(DT) };
}

async function plastic() {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("auto");
    prepare(world, 0.5, -10);
    const bodies = [0, 1].map(k => {
        const id = world.addBody({ mass: [2, 3][k], position: [0.2 * k, 0, 0] });
        world.setInertia(id, [[0.01, 0.012, 0.014], [0.02, 0.03, 0.04]][k]);
        world.setVelocity(id, [[0.4, -0.3, 0.05], [0, 0, 0]][k]);
        return id;
    });
    world.addBushing(...bodies, {
        position: [0.1, 0.02, 0], rotation: qaxis([0, 0, 1], 0.4), yieldForce: [120, 90, 200],
        stiffness: [3e7, 2e7, 4e7, 0, 0, 0], damping: [100, 200, 150, 0, 0, 0],
    });
    return { world, bodies, balls: [], step: () => world.step(DT) };
}

const rows = (await readFile(new URL("bushing-contact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
for (const [index, build] of [() => table(0.5), () => table(0), axle, plastic].entries()) {
    const cases = rows.filter(row => row[0] === index);
    const scene = await build(cases[0][3]);
    const worst = Object.fromEntries(Object.keys(LIMITS).map(name => [name, 0]));
    const check = (name, error, step) => {
        assert.ok(error <= LIMITS[name], `case ${index} step ${step}: ${name} error ${error} above ${LIMITS[name]}`);
        worst[name] = Math.max(worst[name], error);
    };
    let done = 0;
    for (const row of cases) {
        for (; done < row[1]; done++) scene.step();
        scene.bodies.forEach((id, k) => {
            const state = scene.world.state(id), at = 4 + 13 * k;
            check("position", distance(state.position, row.slice(at, at + 3)), done);
            const turn = qmul(state.orientation, qconj(row.slice(at + 3, at + 7)));
            check("rotation", 2 * Math.hypot(...turn.slice(1)), done);
            check("velocity", distance(state.velocity, row.slice(at + 7, at + 10)), done);
            check("angular velocity", distance(state.angularVelocity, row.slice(at + 10, at + 13)), done);
        });
        scene.balls.forEach((id, k) => {
            const at = 4 + 13 * scene.bodies.length + 3 * k;
            check("force", distance(scene.world.contactLoad(id).force, row.slice(at, at + 3)), done);
        });
    }
    assert.equal(done, index === 3 ? 200 : 400);
    console.log(`case ${index}: ${Object.entries(worst).map(([name, e]) => `${name} ${e.toExponential(2)}`).join(", ")}`);
}

// A stop between two bodies that a weld holds together, beside a bushing: its row has no effect on the motion. The native tests
// (a_limit_on_a_welded_body_stays_without_load, a_limit_on_an_unstable_mount_is_an_error) use the same scenes.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("auto");
    const base = world.addBody({ fixed: true });
    const held = world.addBody({ mass: 2, position: [0, 0, 1] });
    const load = world.addBody({ mass: 3, position: [1, 0, 1] });
    world.addWeld(base, held);
    world.addDistance(base, held, 0.5, "min");
    world.addBushing(held, load, { position: [1, 0, 1], stiffness: [1e6, 1e6, 1e6, 0, 0, 0], damping: [1e3, 1e3, 1e3, 0, 0, 0] });
    for (let i = 0; i < 20; i++) world.step(DT);
    assert.ok(distance(world.state(held).position, [0, 0, 1]) < 1e-9);

    const unstable = await createSystem(module, [0, 0, 0]);
    unstable.setMeshContactMode("auto");
    const wall = unstable.addBody({ fixed: true });
    const body = unstable.addBody({ mass: 1, position: [1, 0, 0] });
    unstable.addBushing(wall, body, { position: [1, 0, 0], stiffness: [-5e6, -5e6, -5e6, 0, 0, 0] });
    unstable.addDistance(wall, body, 1.1, "max");
    assert.throws(() => unstable.step(DT), /solver row 0 has no positive effective mass/);
}
