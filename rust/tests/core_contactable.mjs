// Replays rust/tests/core-contactable.csv (src/tests/rust/core-contactable.sh at 47d2a9b0d1) through createSystem.contactable with
// the tolerance of core_contactable.rs: ChContactable as ChBody implements it. Then the user data, the collision model,
// the memory after the largest residual, and rejections.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-13;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-contactable.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Position, rotation angle and axis, velocity, angular velocity in body axes, mass.
const bodies = [
    [[0.4, -1.1, 0.2], 0.7, [1, 2, -1], [0.3, 0, -0.1], [0, 0.2, 0.4], 5],
    [[-0.6, 0.9, 1.3], 2.1, [-2, 1, 3], [1.5, -0.7, 0.2], [0.8, -1.9, 2.6], 2.5],
    [[0.1, 0.2, -0.3], -1.3, [0, 1, 1], [-0.4, 0.6, 0.9], [-3.1, 0.5, 1.2], 0.75],
    [[2, -3, 4], 0.4, [1, 0, 0], [0, 0, 0], [0, 0, 0], 1],
    [[0, 0, 0], 0, [0, 0, 1], [0, 1, 0], [1, 0, 0], 3]];
const turn = (angle, axis) => {
    const s = Math.sin(angle / 2) / Math.sqrt(axis.reduce((n, x) => n + x * x, 0));
    return [Math.cos(angle / 2), ...axis.map(x => x * s)];
};
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rotate = ([w, ...u], v) => {
    const t = cross(u, v).map(x => 2 * x), c = cross(u, t);
    return v.map((x, i) => x + w * t[i] + c[i]);
};

async function build() {
    const world = await createSystem(module, [0, 0, 0]);
    for (const [k, [position, angle, axis, velocity, omega, mass]] of bodies.entries()) {
        const b = world.addBody({ mass, position, fixed: k === 0 });
        const q = turn(angle, axis);
        // The reference frame first: it moves the center of mass, which the lines below place.
        if (k === 2) world.setComToReference(b, { position: [0.2, -0.1, 0.35], orientation: turn(0.6, [1, -1, 2]) });
        world.setPosition(b, position);
        world.setOrientation(b, q);
        world.setVelocity(b, velocity);
        world.setAngularVelocity(b, rotate(q, omega));
        if (k === 3) world.setAsleep(b, true);
    }
    return world;
}

const triples = d => [d.slice(0, 3), d.slice(3, 6), d.slice(6, 9)];
const rows = ({ n, u, v }) => [...n, ...u, ...v];
const inputs = [0, 6, 16, 3, 9, 16, 13, 10];
const run = [
    c => {
        assert.equal(c.contactableType(), "ONE_6");
        const { position, rotation } = c.collisionModelFrame();
        return [6, c.numCoordsPos(), c.numCoordsVel(), +c.isContactActive(), c.contactableMass(), ...position, ...rotation,
            ...c.stateBlockPos(), ...c.stateBlockVel()];
    },
    (c, d) => c.incrementState(c.stateBlockPos(), d),
    (c, d) => {
        const [p, x, w] = [d.slice(0, 3), d.slice(3, 10), d.slice(10)];
        return [...c.contactPoint(p, x), ...c.contactPointSpeed(p, x, w, { compiledQuirks: true }), ...c.contactPointSpeed(p, x, w)];
    },
    (c, d) => c.contactPointSpeedAbs(d),
    (c, d) => {
        const [force, torque, point] = triples(d);
        return c.loadResidualF({ force, torque, point }, new Array(18).fill(0.5));
    },
    (c, d) => {
        const [force, torque, point] = triples(d);
        return c.computeQ({ force, torque, point }, d.slice(9), new Array(9).fill(7.5), 2);
    },
    (c, [second, ...d]) => rows(c.jacobianForContactPart(d.slice(0, 3), triples(d.slice(3)), second === 1)),
    (c, [second, ...d]) => rows(c.jacobianForRollingContactPart(triples(d), second === 1)),
];
{
    const world = await build();
    const count = new Array(8).fill(0);
    let worst = 0;
    for (const [body, query, ...d] of table) {
        const c = world.contactable(body);
        assert.equal(c.physicsItem(), body);
        const got = run[query](c, d.slice(0, inputs[query])), expected = d.slice(inputs[query]);
        assert.equal(got.length, expected.length);
        got.forEach((x, i) => { worst = Math.max(worst, Math.abs(x - expected[i])); });
        count[query]++;
    }
    assert.deepEqual(count, [5, 15, 15, 15, 9, 15, 30, 30]);
    console.log(`largest error ${worst}`);
    assert.ok(worst <= tolerance, `${worst}`);
}

// User data: any value, with the lifetime of the body handles.
{
    const world = await build();
    const c = world.contactable(1), data = { soil: "clay" };
    assert.equal(c.hasData(), false);
    assert.equal(c.userData(), null);
    c.setUserData(data);
    assert.equal(world.contactable(1).userData(), data);
    assert.equal(world.contactable(2).hasData(), false);
    world.step(1e-3);
    assert.equal(c.hasData(), true);
    c.setUserData(null);
    assert.equal(c.hasData(), false);
    c.setUserData(data);
    world.removeBody(1);
    assert.throws(() => c.userData());
    assert.throws(() => world.contactable(1));
    world.clear();
    assert.equal(world.contactable(world.addBody()).hasData(), false);
    world.contactable(0).setUserData(1);
    world.reset();
    assert.equal(world.contactable(world.addBody()).hasData(), false);
}

{
    const world = await createSystem(module, [0, 0, 0]);
    const c = world.contactable(world.addBody({ radius: 0.5 }));
    c.setUserData(1);
    world.restore(world.checkpoint());
    assert.equal(world.contactable(0).hasData(), false);
}

// The collision model of the shape of a body.
{
    const world = await createSystem(module, [0, 0, 0]);
    const bare = world.addBody(), ball = world.addBody({ radius: 0.5 }), box = world.addBody({ box: [1, 2, 3] });
    assert.equal(world.contactable(bare).collisionModel(), null);
    world.setCollisionFilter(ball, 3, 0xfff7);
    world.setCollisionEnvelope(ball, 0.0625);
    const model = world.contactable(ball).collisionModel();
    assert.equal(model.shape.type, "sphere");
    assert.equal(model.shape.radius, 0.5);
    assert.deepEqual([model.numShapes, model.contactable, model.family, model.familyMask, model.envelope],
        [1, ball, 3, 0x7ff7, 0.0625]);
    assert.deepEqual(world.contactable(box).collisionModel().localBoundingBox, { min: [-0.5, -1, -1.5], max: [0.5, 1, 1.5] });
}

// Rejections leave the world and its buffers usable, and the largest residual stays within the memory of one call.
{
    const world = await build();
    const c = world.contactable(1);
    const x = c.stateBlockPos(), w = c.stateBlockVel(), before = JSON.stringify(bodies.map((_, i) => world.state(i)));
    assert.throws(() => world.contactable(5));
    assert.throws(() => world.contactable(-1));
    assert.throws(() => c.incrementState(w, w));
    assert.throws(() => c.incrementState(x, [NaN, 0, 0, 0, 0, 0]));
    assert.throws(() => c.contactPoint([1, 0], x));
    assert.throws(() => c.contactPointSpeed([1e200, 1e200, 0], x, [0, 0, 0, 1e200, 1e200, 1e200]));
    assert.throws(() => c.contactPointSpeed([1, 0, 0], x, w, { compiledQuirks: 1 }));
    assert.throws(() => c.contactPointSpeedAbs([Infinity, 0, 0]));
    assert.throws(() => c.loadResidualF({ force: [1, 0, 0], point: [0, 0, 0] }, new Array(5).fill(0)));
    assert.throws(() => world.contactable(0).loadResidualF({ force: [1, 0, 0], point: [0, 0, 0] }, new Array(18).fill(0)));
    assert.throws(() => c.loadResidualF({ force: [1, 0, 0], point: [0, 0, 0] }, new Float64Array((1 << 20) + 1)));
    assert.throws(() => c.computeQ({ force: [1, 0, 0], point: [0, 0, 0] }, x, new Array(6).fill(0), 1));
    assert.throws(() => c.computeQ({ force: [1, 0, 0], point: [0, 0, 0] }, x, new Array(6).fill(0), -1));
    assert.throws(() => c.jacobianForContactPart([0, 0, 0], [[1, 0, 0], [0, 1, 0]], true));
    assert.throws(() => c.jacobianForRollingContactPart([[1, 0, 0], [0, 1, 0], [0, 0, 1]], 1));
    assert.equal(c.loadResidualF({ force: [1, 0, 0], point: [0, 0, 0] }, new Float64Array(1 << 20)).length, 1 << 20);
    assert.equal(JSON.stringify(bodies.map((_, i) => world.state(i))), before);
}
{
    // The raw exports refuse an unknown operation, flag or body and a wrong length.
    const { exports: e } = await WebAssembly.instantiate(module);
    e.reset(0, 0, 0);
    const body = e.add_body(1, 0, 0, 0, 0, 0.5);
    const fill = n => {
        const offset = e.mesh_values(n) >>> 0;
        new Float64Array(e.memory.buffer, offset, n).fill(0);
    };
    fill(3);
    for (const call of [[body, 8, 0, 0], [body, 3, 2, 0], [body + 1, 3, 0, 0], [body, 1, 0, 0], [body, 6, 0, 0]])
        assert.equal(e.body_contactable(...call), -1);
    assert.equal(e.body_contactable(body, 3, 0, 0), 3);
    assert.equal(e.body_collision_model(body + 1), 0);
    const largest = e.mesh_values(0x7fffffff);
    assert.equal(largest, 0);
    // A residual of 2^20 entries, then one above the limit of the values buffer.
    fill((1 << 20) + 9);
    assert.equal(e.body_contactable(body, 4, 0, 0), 1 << 20);
    fill((1 << 20) + 10);
    assert.equal(e.body_contactable(body, 4, 0, 0), -1);
    assert.ok(e.memory.buffer.byteLength < 96 << 20);
}
console.log("core_contactable.mjs: ok");
