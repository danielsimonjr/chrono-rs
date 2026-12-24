// A base and left tip share one shell. The sliding right tip is independent.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellPair } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32;
const surface = {
    sweepRadius: d, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const settings = { ...surface, smc: { model: "hooke", useMaterialProperties: false } };

function panel(mesh, points) {
    mesh.addTriangle(points.map(p => mesh.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

async function pair(reverse = false) {
    const shells = await createShellPair(module);
    const [base, tip] = reverse ? [shells.b, shells.a] : [shells.a, shells.b];
    panel(base, [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
    panel(base, [[-0.375, -0.25, d], [-0.625, -0.25, d + 0.5], [-0.375, -0.5, d + 0.5]]);
    panel(tip, [[0.375, -0.25, d], [0.625, -0.25, d + 0.5], [0.375, 0, d + 0.5]]);
    for (let i = 0; i < 3; i++) tip.setVelocity(i, [0.25, 0, -0.125]);
    return { shells, base, tip };
}

function nodes(mesh, count) {
    return Array.from({ length: count }, (_, i) => mesh.node(i));
}

function momenta(base, tip) {
    const a = nodes(base, 6);
    return [a.slice(0, 3), a.slice(3), nodes(tip, 3)].map(panel => {
        const p = [0, 0, 0];
        for (const n of panel) n.velocity.forEach((v, i) => p[i] += n.mass * v);
        return p;
    });
}

function checkImpulses(before, after, left, right) {
    const forces = [left.map((v, i) => -v - right[i]), left, right];
    forces.forEach((force, i) => force.forEach((f, j) => {
        assert.ok(Math.abs(after[i][j] - before[i][j] - dt * f) < 1e-12);
    }));
}

for (const reverse of [false, true]) {
    for (const flags of [[false, false], [true, false], [false, true], [true, true]]) {
        const { shells, base, tip } = await pair(reverse);
        const before = momenta(base, tip);
        const enabled = flags[reverse ? 1 : 0];
        assert.equal(shells.stepCombined(dt, settings, d, flags), enabled ? 2 : 1);
        // The right tip always slips and compresses. The left tip has
        // zero initial speed and only develops an elastic normal force.
        checkImpulses(before, momenta(base, tip), [0, 0, enabled ? 4 : 0], [-1.125, 0, 4.125]);
    }
}

for (const scalar of [false, true]) {
    const { shells, base, tip } = await pair();
    base.setScalarContacts(scalar);
    tip.setScalarContacts(scalar);
    const csv = await readFile(new URL("./shell-combined.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    const force = hits => [0, 1, 2].map(i => hits.reduce((f, h) => f + h.force[i], 0));
    for (const [step, row] of rows.entries()) {
        const expected = row.split(",").map(Number);
        assert.equal(expected.length, 56);
        assert.equal(expected[0], step);
        const before = momenta(base, tip);
        const left = base.selfContacts(dt, settings);
        const right = shells.contacts(dt, settings, surface);
        assert.equal(left.length + right.length, expected[1]);
        assert.equal(shells.stepCombined(dt, settings, surface, [true, true]), expected[1]);
        checkImpulses(before, momenta(base, tip), force(left), force(right));
        assert.equal(base.time, (step + 1) * dt);
        assert.equal(tip.time, base.time);
        let column = 2;
        for (const { position, velocity } of [...nodes(base, 6), ...nodes(tip, 3)]) {
            for (const [v, geometric] of [[position, 3e-9], [velocity, 1.5e-8]]) {
                const tolerance = scalar ? 1e-13 : geometric;
                for (const value of v) {
                    assert.ok(Math.abs(value - expected[column]) <= tolerance,
                        `step ${step}, field ${column}, ${value} vs ${expected[column]}`);
                    column++;
                }
            }
        }
    }
}

{
    const { shells, base, tip } = await pair();
    const state = count => [base.time, tip.time, nodes(base, 6), nodes(tip, count)];
    const before = state(3);
    for (const flags of [undefined, null, true, [], [false], [true, true, true], [1, false], [true, "false"]]) {
        assert.throws(() => shells.stepCombined(dt, settings, d, flags), RangeError);
        assert.deepEqual(state(3), before);
    }
    base.setLoad(0, [0, 1, 0]);
    tip.addNode([0, 0, 1]);
    const withMasslessNode = state(4);
    assert.throws(() => shells.stepCombined(dt, settings, surface, [true, true]), RangeError);
    assert.deepEqual(state(4), withMasslessNode);
}

{
    const { shells, base, tip } = await pair();
    assert.deepEqual(base.collisionFilter(), { family: 0, mask: 0xffff });
    base.setCollisionFilter(15, 1 << 15);
    tip.setCollisionFilter(1, 1 << 15);
    assert.deepEqual(shells.contacts(dt, settings, d), []);
    const before = momenta(base, tip);
    assert.equal(shells.stepCombined(dt, settings, d, [true, true]), 1);
    checkImpulses(before, momenta(base, tip), [0, 0, 4], [0, 0, 0]);

    base.setCollisionFilter(15, 2);
    assert.throws(() => base.setCollisionFilter(16, 0), RangeError);
    assert.deepEqual(base.collisionFilter(), { family: 15, mask: 2 });
    assert.deepEqual(tip.collisionFilter(), { family: 1, mask: 0x8000 });
    assert.deepEqual(base.selfContacts(dt, settings), []);
    const hits = shells.contacts(dt, settings, d);
    assert.equal(hits.length, 1);
    const after = momenta(base, tip);
    assert.equal(shells.stepCombined(dt, settings, d, [true, true]), 1);
    checkImpulses(after, momenta(base, tip), [0, 0, 0], hits[0].force);
}
