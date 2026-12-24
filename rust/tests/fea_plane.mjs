// ChSolverLumpedPSOR with a frictional plane and a load reversal.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128;
const height = 1 / 8;
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
const plane = { node: 1, normal: [0, 0, 1], offset: height, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
const coefficients = [0, 0.5, 2];

async function truss() {
    const mesh = await createMesh(module);
    mesh.addNode([0, 0, 1 + height], true);
    mesh.addNode([0, 0, height]);
    mesh.addBar(0, 1, material);
    return mesh;
}

async function replay(file, surface = {}) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128 * coefficients.length);
    for (const [id, friction] of coefficients.entries()) {
        const mesh = await truss();
        const planes = [{ ...plane, friction, ...surface }];
        const fixed = mesh.node(0);
        mesh.setLoad(1, [3, 4, -4]);
        for (let step = 1; step <= 128; step++) {
            if (step === 65) mesh.setLoad(1, [0, 0, 8]);
            const [mu, index, time, ...data] = rows[id * 128 + step - 1];
            assert.deepEqual([mu, index, time, data.length], [friction, step, dt * step, 10]);
            const count = data[6];
            assert.equal(Number(mesh.node(1).position[2] <= height), count);
            const forces = mesh.stepProjectedContacts(dt, [], planes, options);
            assert.equal(mesh.time, time);
            assert.deepEqual(mesh.node(0), fixed);
            assert.ok(Array.isArray(forces) && forces.length === 1);
            const [force] = forces;
            assert.ok(Array.isArray(force) && force.length === 3);
            const { position, velocity } = mesh.node(1);
            [...position, ...velocity].forEach((x, i) => assert.ok(Math.abs(x - data[i]) < 1e-12,
                `${file}, mu=${mu}, step ${step}, state ${i}: ${x} vs ${data[i]}`));
            force.forEach((x, i) => assert.ok(Math.abs(x - data[7 + i]) < 5e-12,
                `${file}, mu=${mu}, step ${step}, force ${i}: ${x} vs ${data[7 + i]}`));
            if (!count) assert.equal(Math.hypot(...force), 0);
            assert.ok(force[2] >= 0 && Math.hypot(force[0], force[1]) <= friction * force[2] + 1e-12);
        }
    }
}

await replay("fea-plane.csv");
await replay("fea-rebound.csv", { restitution: 0.5, bounceThreshold: 1 / 256 });

// The belt sticks. Its tangential impulse is smaller than the friction limit.
{
    const belt = await truss();
    belt.setLoad(1, [0, 0, -4]);
    const velocity = [dt, -dt / 2, 0];
    const [reaction] = belt.stepProjectedContacts(dt, [], [{ ...plane, friction: 1, velocity }]);
    assert.deepEqual(reaction, [2, -1, 4]);
    assert.deepEqual(belt.node(1).velocity, velocity);
}

// The free velocity is -2 dt and the plane moves at +2 dt. The predicted
// relative rebound speed is 2 dt. Equality must suppress restitution.
for (const [bounceThreshold, rebound] of [[dt, true], [2 * dt, false], [3 * dt, false], [undefined, false]]) {
    const lift = await truss();
    lift.setLoad(1, [0, 0, -4]);
    const contact = { ...plane, velocity: [0, 0, 2 * dt], restitution: 0.5 };
    if (bounceThreshold !== undefined) contact.bounceThreshold = bounceThreshold;
    const [reaction] = lift.stepProjectedContacts(dt, [], [contact], options);
    const speed = rebound ? 4 * dt : 2 * dt;
    assert.equal(reaction[2], rebound ? 12 : 8);
    assert.equal(lift.node(1).velocity[2], speed);
    assert.equal(lift.node(1).position[2], height + dt * speed);
}

// The caller supplies the current offset. A plane about to cross the tip
// produces no force until it is touching at the start of the next step.
{
    const lift = await truss();
    const contact = { ...plane, velocity: [0, 0, dt], offset: height - dt * dt / 2 };
    const step = () => lift.stepProjectedContacts(dt, [], [contact])[0];
    assert.equal(Math.hypot(...step()), 0);
    contact.offset += dt * dt;
    assert.equal(step()[2], 2);
    assert.equal(lift.node(1).velocity[2], dt);
}

const mesh = await truss();
mesh.addNode([0, 0, height]);
mesh.addBar(0, 2, material);
mesh.setLoad(2, [0, 0, -4]);
const links = [[1, 2]];
const snapshot = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.node(2), mesh.bar(0), mesh.bar(1)];
const before = snapshot();
for (const invalid of [
    { node: -1 }, { node: 0 }, { node: 3 }, { node: 1.5 }, { normal: [0, 0] }, { normal: [0, 0, 0] },
    { normal: [Infinity, 0, 1] }, { offset: NaN }, { friction: -1 }, { friction: Infinity },
    { velocity: [0, 0] }, { velocity: [0, 0, Infinity] }, { velocity: null },
    { restitution: -1 }, { restitution: 1.01 }, { restitution: NaN },
    { bounceThreshold: -1 }, { bounceThreshold: Infinity },
    ...Object.keys(plane).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedContacts(dt, links, [plane, { ...plane, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(), before);
}

assert.throws(() => mesh.stepProjectedContacts(Number.MAX_VALUE, links, [plane]), RangeError);
assert.deepEqual(snapshot(), before);

// One sweep splits the downward load between equal masses. Only the first
// node is stopped by the plane. An inactive plane retains its output slot.
const planes = [{ ...plane, node: 2, offset: 0 }, { ...plane, normal: [0, 0, 2] }];
const forces = mesh.stepProjectedContacts(dt, links, planes, { maxIterations: 1 });
assert.deepEqual(forces.map(f => f[2]), [-2, 0, 2]);
for (const [x, y] of forces) assert.equal(Math.hypot(x, y), 0);
assert.equal(mesh.node(1).velocity[2], 0);
assert.equal(mesh.node(2).velocity[2], -dt);
