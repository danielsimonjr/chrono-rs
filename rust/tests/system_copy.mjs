// ChSystem::Create and ChSystem::Clone through WebAssembly: the fixture of system_copy.rs (system-copy.csv), with the same
// tolerances: 0 on the settings, 1e-14 absolute on the motion. Measured: 0 and 2.0e-15.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createSystemOf } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("system-copy.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const DT = 1 / 128, TOLERANCE = 1e-14;
const TYPES = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA", "HEUN", "LEAPFROG", "EULER_IMPLICIT",
    "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED", "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HHT", "CUSTOM"];

// Read the stored bounce threshold through the container archive.
function settings(world) {
    let bounce = 0;
    if (world.contactMethod() === "nsc") {
        const container = world.createContactContainer();
        bounce = JSON.parse(container.archive()).container.min_bounce_speed;
        container.dispose();
    }
    const name = world.systemName(), threads = world.numThreads(), smc = world.smc(), counts = world.itemCounts();
    return [name.length, name.endsWith("_copy") ? 5 : 0, world.time, ...world.gravity(),
        counts.bodies, counts.links, { "chrono-psor": 0, "chrono-bb": 4 }[world.jointSolver()],
        world.chronoPsorSettings().maxIterations, TYPES.indexOf(world.timestepperType()), world.maxPenetrationRecoverySpeed() ?? 0.6,
        Number(world.sleepingAllowed()), threads.chrono, threads.collision, threads.eigen, bounce,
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
        assert.deepEqual(settings(world), row.slice(3), `${method} stage ${stage}`);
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
    // The callback of the contact container does not go to the copy either.
    world.registerAddContactCallback(() => {});
    world.setContactStiff(true);
    const copy = await world.copy();
    assert.deepEqual([copy.getAddContactCallback(), copy.isContactStiff()], [null, true]);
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

// One item of every kind in the original, one that waits in the batch, a contact and the collision timers: the copy has none.
{
    const world = await scene("nsc");
    const ode = { type: "linear", a: [[-1]], b: [0], c: [1], omega: 2, initial: [1] };
    world.addShaft({ inertia: 1 });
    world.addSpring(0, 1, 0.3, 50, 0.1);
    world.setItemName({ kind: "joint", index: 0 }, "rod");
    world.addMesh(m => {
        for (const x of [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]) m.addNode("xyz", { x, v: [0, 0, 0] });
        m.addTetra([0, 1, 2, 3], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0, beta: 0 });
    });
    world.add("ode", ode);
    world.addBatch("ode", ode);
    for (const x of [50, 50.9]) world.addBody({ radius: 0.5, position: [x, 0, 0] });
    let now = 0;
    world.setCollisionClock(() => now++);
    assert.equal(world.contacts().length, 1);
    assert.ok(world.collisionTimers().broad > 0);
    const copy = await world.copy(), fresh = await createSystemOf(source, "nsc");
    fresh.setSystemName("scene_copy");
    assert.deepEqual(copy.collisionTimers(), { broad: 0, narrow: 0 });
    for (let step = 0; step < 2; step++) {
        assert.equal(copy.showHierarchy(1), fresh.showHierarchy(1));
        assert.deepEqual(copy.itemCounts(), { bodies: 0, active: 0, sleeping: 0, fixed: 0, links: 0 });
        assert.deepEqual([copy.links(), copy.otherItems(), Array.from(copy.shaftIds()), copy.batchLength()], [[], [], [], 0]);
        assert.throws(() => copy.mesh(0));
        assert.equal(copy.contacts().length, 0);
        if (step === 0) copy.step(DT);
    }
    assert.deepEqual([world.links().length, world.otherItems().length, world.batchLength()], [2, 1, 1]);
}

// The instance of a copy is as large as that of the original and stays below 96 MiB.
{
    const bytes = [];
    const spy = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const result = await spy.apply(WebAssembly, args);
        bytes.push((result.instance ?? result).exports.memory);
        return result;
    };
    const world = await createSystem(source, [0, 0, -9.81]);
    for (let i = 0; i < 10000; i++) world.addBody({ radius: 0.1, position: [i, 0, 0] });
    const copy = await world.copy();
    WebAssembly.instantiate = spy;
    assert.equal(copy.itemCounts().bodies, 0);
    assert.deepEqual(copy.gravity(), [0, 0, -9.81]);
    assert.equal(bytes.length, 2);
    const [original, twin] = bytes.map(memory => memory.buffer.byteLength);
    assert.ok(twin >= original && twin < 96 * 2 ** 20, `${original} ${twin}`);
    console.log(`copy of 10000 bodies: ${original} and ${twin} bytes`);
}
