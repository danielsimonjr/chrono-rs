// Swept contact between two independently indexed shells.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellPair } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, radiusA = 1 / 64, radiusB = 3 / 64, gap = 1 / 32;
const lower = [[-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const upper = [[-0.25, -0.25, gap], [0.25, -0.25, gap], [0, 0.25, gap]];
const settings = {
    sweepRadius: radiusA, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};

function panel(mesh, positions) {
    return mesh.addTriangle(positions.map(p => mesh.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

async function pair() {
    const shells = await createShellPair(module);
    assert.equal(panel(shells.a, lower), 0);
    assert.equal(panel(shells.b, upper), 0);
    for (let i = 0; i < 3; i++) shells.b.setVelocity(i, [0.25, 0, -0.125]);
    return shells;
}

function state(mesh, count = 3) {
    return { time: mesh.time, nodes: Array.from({ length: count }, (_, i) => mesh.node(i)) };
}

function momentum(nodes) {
    const p = [0, 0, 0];
    for (const { mass, velocity } of nodes) velocity.forEach((v, j) => p[j] += v * mass);
    return p;
}

{
    const shells = await pair(), manual = await pair();
    const { a, b } = shells;
    const hits = shells.contacts(dt, settings, radiusB);
    assert.equal(hits.length, 3);
    for (const [x, y] of upper) {
        const hit = hits.find(({ pointA }) => pointA[0] === x && pointA[1] === y);
        assert.ok(hit);
        assert.deepEqual(hit.faces, [0, 0]);
        assert.deepEqual(hit.pointA, [x, y, radiusA]);
        assert.deepEqual(hit.pointB, [x, y, gap - radiusB]);
        assert.deepEqual(hit.force, [-1.125, 0, 4.125]);
    }
    assert.deepEqual(state(a), state(manual.a));
    assert.deepEqual(state(b), state(manual.b));
    manual.a.stepWithContacts(dt, hits.map(hit => ({
        face: hit.faces[0], point: hit.pointA, force: hit.force.map(v => -v),
    })));
    manual.b.stepWithContacts(dt, hits.map(hit => ({
        face: hit.faces[1], point: hit.pointB, force: hit.force,
    })));
    assert.equal(shells.step(dt, settings, radiusB), 3);
    assert.deepEqual(state(a), state(manual.a));
    assert.deepEqual(state(b), state(manual.b));
}

{
    const shells = await pair();
    const csv = await readFile(new URL("./shell-contact-pair.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    const meshes = [shells.a, shells.b];
    for (const [step, row] of rows.entries()) {
        const expected = row.split(",").map(Number);
        assert.equal(expected.length, 38);
        assert.equal(expected[0], step);
        const before = meshes.map(mesh => momentum(state(mesh).nodes));
        const hits = shells.contacts(dt, settings, radiusB);
        assert.equal(hits.length, expected[1]);
        assert.equal(shells.step(dt, settings, radiusB), hits.length);
        let column = 2;
        for (const [side, mesh] of meshes.entries()) {
            const { time, nodes } = state(mesh);
            assert.equal(time, (step + 1) * dt);
            momentum(nodes).forEach((p, j) => {
                const impulse = dt * hits.reduce((sum, hit) => sum + hit.force[j], 0);
                assert.ok(Math.abs(p - before[side][j] - (side ? impulse : -impulse)) < 1e-12);
            });
            for (const { position, velocity } of nodes) {
                for (const [v, tolerance] of [[position, 3e-9], [velocity, 1.5e-8]]) {
                    for (const value of v) {
                        assert.ok(Math.abs(value - expected[column]) <= tolerance,
                            `step ${step}, field ${column}, ${value} vs ${expected[column]}`);
                        column++;
                    }
                }
            }
        }
    }
}

{
    const shells = await pair();
    const { a, b } = shells;
    function rejects(options, radius) {
        const before = [state(a), state(b)];
        assert.throws(() => shells.contacts(dt, options, radius), RangeError);
        assert.throws(() => shells.step(dt, options, radius), RangeError);
        assert.deepEqual([state(a), state(b)], before);
    }
    for (const bad of [0, -radiusB, NaN, Infinity, "0.1"]) {
        rejects(settings, bad);
        rejects({ ...settings, sweepRadius: bad }, radiusB);
    }
    a.step(dt);
    assert.equal(b.time, 0);
    rejects(settings, radiusB);
    b.step(dt);
    assert.equal(shells.step(dt, settings, radiusB), 3);
}

{
    // The first side can complete a trial step. Failure on the massless
    // free node on B must still leave both meshes at the original state.
    const shells = await pair();
    const { a, b } = shells;
    a.setLoad(1, [1, 0, 0]);
    b.addNode([0, 0, 1]);
    const before = [state(a), state(b, 4)];
    assert.equal(shells.contacts(dt, settings, radiusB).length, 3);
    assert.throws(() => shells.step(dt, settings, radiusB), RangeError);
    assert.deepEqual([state(a), state(b, 4)], before);
}

{
    // Internal contacts in B are independent of the paired query and step.
    const shells = await createShellPair(module);
    const { a, b } = shells;
    panel(b, lower);
    panel(b, upper);
    assert.equal(b.selfContacts(dt, { ...settings, sweepRadius: radiusB }).length, 3);
    const before = state(b, 6);
    assert.deepEqual(shells.contacts(dt, settings, radiusB), []);
    assert.equal(shells.step(dt, settings, radiusB), 0);
    assert.equal(a.time, dt);
    assert.deepEqual(state(b, 6), { ...before, time: dt });
}
