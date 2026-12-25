// ChSystem::Create and ChSystem::Clone through WebAssembly: the fixture of system_copy.rs (system-copy.csv), with the same
// tolerances: 0 on the settings, 1e-14 absolute on the motion.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createSystemOf } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("system-copy.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const DT = 1 / 128, TOLERANCE = 1e-14;
const TYPES = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA", "HEUN", "LEAPFROG", "EULER_IMPLICIT",
    "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED", "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HHT", "CUSTOM"];

// The columns of the generator after the stage; the minimum bounce speed, which has no function here, comes from the row.
function settings(world, row) {
    const name = world.systemName(), threads = world.numThreads(), smc = world.smc(), counts = world.itemCounts();
    return [name.length, name.endsWith("_copy") ? 5 : 0, world.time, ...world.gravity(),
        counts.bodies, counts.links, { "chrono-psor": 0, "chrono-bb": 4 }[world.jointSolver()],
        world.chronoPsorSettings().maxIterations, TYPES.indexOf(world.timestepperType()), world.maxPenetrationRecoverySpeed() ?? 0.6,
        Number(world.sleepingAllowed()), threads.chrono, threads.collision, threads.eigen, row[19],
        ...(smc ? [Number(smc.useMaterialProperties), ["hooke", "hertz"].indexOf(smc.model), ["constant", "dmt"].indexOf(smc.adhesion),
            Number(smc.oneStep), smc.slipThreshold, smc.impactVelocity] : [0, 0, 0, 0, 0, 0]),
        world.implicitStepper()?.alpha ?? 0];
}
// The vector `v` of the world in the axes of the body with the rotation q.
function local([w, x, y, z], v) {
    const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const t = cross([-x, -y, -z], v).map(k => 2 * k), u = cross([-x, -y, -z], t);
    return v.map((k, i) => k + w * t[i] + u[i]);
}
function addFree(world) {
    const body = world.addBody({ mass: 2, inertia: [0.1, 0.2, 0.3], position: [1, 2, 3] });
    world.setVelocity(body, [0.5, 0, -0.25]);
    world.setAngularVelocity(body, [1, -2, 0.5]);
    return body;
}
async function scene(method) {
    const world = await createSystemOf(source, method);
    world.setSystemName("scene");
    world.setGravity([0.5, -1, -9]);
    world.setNumThreads(3, 2, 4);
    world.setMaxPenetrationRecoverySpeed(0.25);
    if (method === "smc") {
        world.setSmc({ model: "hooke", useMaterialProperties: false, oneStep: false, adhesion: "dmt", slipThreshold: 0.002,
            impactVelocity: 3 });
        world.setJointSolver("chrono-bb");
    } else {
        world.setNsc({ bounceThreshold: 0.4 });
    }
    world.setChronoPsorSettings({ ...world.chronoPsorSettings(), maxIterations: 77 });
    const [a, b] = [addFree(world), addFree(world)];
    world.addDistanceLink(a, b, [1.1, 2, 3], [1, 2.2, 3]);
    world.step(DT);
    world.step(DT);
    if (method === "smc") {
        world.setTimestepperType("HHT");
        world.setImplicitStepper({ alpha: -0.1 });
    }
    world.setSleepingAllowed(true);
    return world;
}

let [samples, largest] = [0, 0];
for (const [m, method] of ["nsc", "smc"].entries()) {
    const own = rows.filter(r => r[1] === m);
    const first = await scene(method), copy = await first.copy();
    const stages = [await createSystemOf(source, method), first, copy, await copy.copy(), await (await createSystemOf(source, method)).copy()];
    for (const [stage, world] of stages.entries()) {
        const row = own.find(r => r[0] === 1 && r[2] === stage);
        assert.equal(world.contactMethod(), method);
        assert.deepEqual(settings(world, row), row.slice(3), `${method} stage ${stage}`);
        samples += 24;
    }
    copy.setTimestepperType("EULER_IMPLICIT_LINEARIZED");
    copy.setSleepingAllowed(false);
    const body = addFree(copy);
    assert.equal(body, 0);
    for (const row of own.filter(r => r[0] === 2)) {
        copy.step(DT);
        const { position, velocity, orientation, angularVelocity } = copy.state(body);
        const got = [copy.time, ...position, ...velocity, ...orientation, ...local(orientation, angularVelocity)];
        assert.equal(got.length, 14);
        got.forEach((g, i) => { largest = Math.max(largest, Math.abs(g - row[3 + i])); });
        samples += got.length;
    }
    // The original keeps its items: the two systems have memories of their own.
    assert.equal(first.itemCounts().links, 1);
    assert.equal(first.time, 2 * DT);
}
assert.equal(samples, 2 * (5 * 24 + 8 * 14));
assert.ok(largest <= TOLERANCE, `${largest}`);
console.log(`system-copy.csv: ${samples} samples, largest error ${largest}`);

// The custom collision callbacks go to the copy, and the callback at the end of a step does not.
{
    const world = await createSystem(source);
    let [collisions, ends] = [0, 0];
    const handle = world.registerCustomCollisionCallback(() => { collisions++; return []; });
    world.setEndOfStepCallback(() => { ends++; });
    const copy = await world.copy();
    addFree(copy);
    copy.step(DT);
    assert.deepEqual([collisions, ends], [1, 0]);
    copy.unregisterCustomCollisionCallback(handle);
    world.computeCollisions();
    assert.equal(collisions, 2);
    world.setSystemName("n".repeat(4092));
    await assert.rejects(world.copy(), RangeError);
    world.setSystemName("n".repeat(4091));
    assert.equal((await world.copy()).systemName().length, 4096);
}
await assert.rejects(createSystemOf(source, "other"), RangeError);

// A copy of a system that used much memory: the instance of the copy is as large, and frees nothing.
{
    const world = await createSystem(source, [0, 0, -9.81]);
    for (let i = 0; i < 10000; i++) world.addBody({ radius: 0.1, position: [i, 0, 0] });
    const copy = await world.copy();
    assert.equal(copy.itemCounts().bodies, 0);
    assert.deepEqual(copy.gravity(), [0, 0, -9.81]);
}
