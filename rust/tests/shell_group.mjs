// Two tips and a common base belong to three independent shells.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShell, createShellGroup } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32;
const panels = [
    [[-1, -1, 0], [1, -1, 0], [0, 1, 0]],
    [[-0.375, -0.25, d], [-0.625, -0.25, d + 0.5], [-0.375, -0.5, d + 0.5]],
    [[0.375, -0.25, d], [0.625, -0.25, d + 0.5], [0.375, 0, d + 0.5]],
];
const smc = { model: "hooke", useMaterialProperties: false };
const material = {
    sweepRadius: d, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const moving = {
    sweepRadius: d, friction: 0.125, restitution: 0.25,
    coefficients: { kn: 256, kt: 2048, gn: 6, gt: 3 },
};

function addPanel(mesh, panel, lift = 0) {
    const ids = panels[panel].map(([x, y, z]) => mesh.addNode([x, y, z + lift]));
    mesh.addTriangle(ids, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
    if (panel === 2) for (const id of ids) mesh.setVelocity(id, [0.25, 0, -0.125]);
}

async function scene(order = [0, 1, 2]) {
    const group = await createShellGroup(module, 3);
    const options = order.map((panel, i) => {
        addPanel(group.shells[i], panel);
        const surface = panel === 2 ? moving : material;
        return i === 0 ? { ...surface, smc } : surface;
    });
    return { group, options };
}

function state(mesh, count = 3) {
    return { time: mesh.time, nodes: Array.from({ length: count }, (_, id) => mesh.node(id)) };
}

function momentum(nodes) {
    const p = [0, 0, 0];
    for (const { velocity, mass } of nodes) velocity.forEach((v, j) => p[j] += mass * v);
    return p;
}

async function fixture(name, count) {
    const csv = await readFile(new URL(`shell-${name}.csv`, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, count);
    return rows;
}

// The C++ callback always reports the world force on the higher panel ID.
// Restore that convention before comparing a reversed insertion order.
function checkCallback(hit, order, step, row, scalar) {
    const [a, b] = hit.meshes.map(slot => order[slot]);
    const reverse = a > b;
    const points = reverse ? [...hit.pointB, ...hit.pointA] : [...hit.pointA, ...hit.pointB];
    const vectors = [...hit.force, ...hit.normal].map(x => reverse ? -x : x);
    assert.equal(row.length, 17);
    assert.deepEqual([step, Math.min(a, b), Math.max(a, b)], row.slice(0, 3));
    assert.ok(hit.depth < 0 && Math.abs(hit.depth - row[15]) <= (scalar ? 1e-12 : 5e-8));
    assert.equal(hit.effectiveRadius, row[16]);
    // Both tips remain in geometric contact after their normal force clips to zero.
    assert.equal(hit.force.some(v => v !== 0), step <= (row[2] === 1 ? 56 : 48));
    assert.ok(Math.abs(Math.hypot(...hit.normal) - 1) < 1e-12);
    [...points, ...vectors].forEach((value, i) => {
        const tolerance = scalar ? 1e-12 : i < 6 ? 5e-8 : i < 9 ? 2e-6 : 1e-7;
        assert.ok(Math.abs(value - row[i + 3]) <= tolerance,
            `step ${step}, callback field ${i + 3}, ${value} vs ${row[i + 3]}`);
    });
}

async function replay(filtered, scalar) {
    // The moving tip's lower friction coefficient caps its slip force at
    // 0.125 times the 6.25 N normal force. The stationary tip receives 4 N unless masked.
    const left = filtered ? 0 : 4;
    const forces = [[0.78125, 0, -6.25 - left], [0, 0, left], [-0.78125, 0, 6.25]];
    for (const order of [[0, 1, 2], [2, 1, 0]]) {
        const name = (filtered ? "filtered" : "group") + (order[0] === 0 ? "" : "-reverse");
        const rows = await fixture(name, 256);
        const callbacks = filtered ? [] : await fixture(name + "-forces", 126);
        let cursor = 0, total = 0;
        const { group, options } = await scene(order);
        if (scalar) for (const shell of group.shells) shell.setScalarContacts(true);
        if (filtered) {
            order.forEach((panel, i) => group.shells[i].setCollisionFilter(
                panel + 1, panel === 1 ? 0xfffd : 0xffff));
        }
        const initial = group.shells.map(m => momentum(state(m).nodes));
        const flags = [false, false, false];
        const snapshot = () => group.shells.map(m => state(m));
        for (const [step, row] of rows.entries()) {
            assert.equal(row.length, 56);
            assert.equal(row[0], step);
            const before = snapshot();
            const hits = group.contacts(dt, options, flags);
            assert.deepEqual(snapshot(), before);
            const impulses = group.shells.map(() => [0, 0, 0]);
            for (const { meshes: [a, b], faces, pointA, pointB, force } of hits) {
                assert.ok(a >= 0 && a < b && b < group.shells.length);
                assert.deepEqual(faces, [0, 0]);
                assert.ok(order[a] === 0 || order[b] === 0);
                const tip = order[a] + order[b];
                if (filtered) assert.equal(tip, 2);
                if (step === 0) {
                    const [x, y] = panels[tip][0];
                    for (const [slot, [px, py, pz]] of [[a, pointA], [b, pointB]]) {
                        const z = order[slot] === 0 ? d : 0;
                        assert.ok(Math.hypot(px - x, py - y, pz - z) < 1e-12);
                    }
                }
                force.forEach((value, j) => {
                    impulses[a][j] -= dt * value;
                    impulses[b][j] += dt * value;
                });
            }
            assert.equal(hits.length, row[1]);
            total += hits.length;
            if (!filtered) {
                // Slots are ascending. Reversing insertion puts panel 2 before panel 1.
                for (const hit of order[0] === 0 ? hits : [...hits].reverse()) {
                    checkCallback(hit, order, step, callbacks[cursor++], scalar);
                }
            }
            assert.equal(group.step(dt, options, flags), hits.length);
            const change = [0, 0, 0];
            for (const [i, mesh] of group.shells.entries()) {
                const panel = order[i];
                const { nodes, time } = state(mesh);
                assert.equal(time, (step + 1) * dt);
                const previous = momentum(before[i].nodes);
                momentum(nodes).forEach((p, j) => {
                    assert.ok(Math.abs(p - previous[j] - impulses[i][j]) < 1e-12,
                        `step ${step}, panel ${panel}, axis ${j}`);
                    const delta = p - initial[i][j];
                    change[j] += delta;
                    if (step === 0) assert.ok(Math.abs(delta - dt * forces[panel][j]) < 1e-12);
                });
                let column = 2 + 18 * panel;
                for (const { position, velocity } of nodes) {
                    for (const [v, geometricTolerance] of [[position, 3e-9], [velocity, 1.5e-8]]) {
                        const tolerance = scalar ? 1e-13 : geometricTolerance;
                        for (const value of v) {
                            assert.ok(Math.abs(value - row[column]) <= tolerance,
                                `step ${step}, field ${column}, ${value} vs ${row[column]}`);
                            column++;
                        }
                    }
                }
            }
            assert.ok(Math.hypot(...change) < 1e-12);
        }
        assert.equal(cursor, callbacks.length);
        assert.equal(total, filtered ? 61 : 126);
    }
}
for (const scalar of [false, true]) {
    await replay(false, scalar);
    await replay(true, scalar);
}

{
    // A lift below one float32 ulp disappears only when both shells opt in.
    const lift = 2 ** -31;
    const group = await createShellGroup(module, 3);
    const [base, left, right] = group.shells;
    addPanel(base, 0);
    addPanel(left, 1, lift);
    addPanel(right, 2, lift);
    const options = [{ ...material, smc }, material, moving];
    const flags = [false, false, false];
    const contacts = () => group.contacts(dt, options, flags);
    const depths = () => contacts().map(hit => hit.depth);
    const precise = lift - d;
    assert.deepEqual(depths(), [precise, precise]);
    left.setScalarContacts(true);
    assert.deepEqual(depths(), [precise, precise]);
    base.setScalarContacts(true);
    assert.deepEqual(depths(), [-d, precise]);
    for (const bad of [undefined, null, 0, 1, "true", {}, [false]]) {
        assert.throws(() => left.setScalarContacts(bad), RangeError);
        assert.deepEqual(depths(), [-d, precise]);
    }
    right.setScalarContacts(true);
    assert.deepEqual(depths(), [-d, -d]);
    left.setScalarContacts(false);
    assert.deepEqual(depths(), [precise, -d]);
    left.setScalarContacts(true);
    base.setCollisionFilter(1);
    right.setCollisionFilter(3, 0xfffd);
    const hits = contacts();
    assert.equal(hits.length, 1);
    assert.deepEqual(hits[0].meshes, [0, 1]);
    assert.equal(hits[0].pointB[2], 0);
    assert.equal(hits[0].force[2], 4);
    assert.equal(group.step(dt, options, flags), 1);
    assert.ok(Math.abs(momentum(state(left).nodes)[2] - 4 * dt) < 1e-12);
}

{
    const group = await createShellGroup(module, 2);
    const [base, tip] = group.shells;
    addPanel(base, 0);
    addPanel(tip, 1);
    const options = [{ ...material, smc }, material];
    const defaults = { family: 0, mask: 0xffff };
    assert.deepEqual(base.collisionFilter(), defaults);
    base.setCollisionFilter(15);
    tip.setCollisionFilter(2, 0x7fff);
    const before = state(tip);
    for (const family of [-1, 16, 255, 1.5, NaN, "1"]) {
        assert.throws(() => tip.setCollisionFilter(family), RangeError);
    }
    for (const mask of [-1, 65536, 1.5, NaN, "1"]) {
        assert.throws(() => tip.setCollisionFilter(1, mask), RangeError);
    }
    assert.deepEqual(state(tip), before);
    assert.deepEqual(tip.collisionFilter(), { family: 2, mask: 0x7fff });
    assert.deepEqual(base.collisionFilter(), { family: 15, mask: 0xffff });
    assert.equal(group.step(dt, options, [false, false]), 0);
    tip.setCollisionFilter();
    assert.deepEqual(tip.collisionFilter(), defaults);
    assert.equal(group.step(dt, options, [false, false]), 1);
}

// A single shell can still contain both faces and use the self-contact flag.
for (const [enabled, blocked] of [[false, false], [true, false], [true, true]]) {
    const gravity = [0, 0, -9.81];
    const group = await createShellGroup(module, 1, [gravity]);
    const expected = await createShell(module, gravity);
    for (const mesh of [group.shells[0], expected]) {
        addPanel(mesh, 0);
        addPanel(mesh, 1);
    }
    const options = { ...material, smc };
    if (blocked) {
        group.shells[0].setCollisionFilter(15, 0x7fff);
        assert.deepEqual(group.shells[0].selfContacts(dt, options), []);
    }
    const before = state(group.shells[0], 6);
    const hits = group.contacts(dt, [options], [enabled]);
    assert.deepEqual(state(group.shells[0], 6), before);
    if (enabled && !blocked) {
        assert.deepEqual(hits[0].faces, [0, 1]);
        assert.deepEqual(hits, [{ meshes: [0, 0], ...expected.selfContacts(dt, options)[0] }]);
        assert.equal(expected.stepWithSelfContact(dt, options), 1);
    }
    else expected.step(dt);
    assert.equal(hits.length, Number(enabled && !blocked));
    assert.equal(group.step(dt, [options], [enabled]), hits.length);
    assert.deepEqual(state(group.shells[0], 6), state(expected, 6));
}

for (const count of [0, -1, 1.5, 257, NaN, "3"]) {
    await assert.rejects(createShellGroup(module, count), RangeError);
}
await assert.rejects(createShellGroup(module, 2, [[0, 0, 0]]), RangeError);
await assert.rejects(createShellGroup(module, 1, [[0, Infinity, 0]]), RangeError);
{
    const group = await createShellGroup(module, 256);
    const options = Array(256).fill(material);
    options[0] = { ...material, smc };
    assert.deepEqual(group.contacts(dt, options, Array(256).fill(false)), []);
    assert.equal(group.step(dt, options, Array(256).fill(false)), 0);
    assert.ok(group.shells.every(m => m.time === dt));
}

{
    const { group, options } = await scene();
    const flags = [true, false, true];
    const snapshot = () => group.shells.map(m => state(m));
    const before = snapshot();
    for (const bad of [undefined, [], flags.slice(1), [1, false, false], [false, , true]]) {
        assert.throws(() => group.contacts(dt, options, bad), RangeError);
        assert.throws(() => group.step(dt, options, bad), RangeError);
    }
    for (const bad of [[], options.slice(0, 2), [...options, moving],
        [options[0], { ...material, smc }, moving], [options[0], material, { ...moving, friction: -1 }]]) {
        assert.throws(() => group.contacts(dt, bad, flags), RangeError);
        assert.throws(() => group.step(dt, bad, flags), RangeError);
    }
    assert.throws(() => group.contacts(0, options, flags), RangeError);
    assert.throws(() => group.step(0, options, flags), RangeError);
    assert.deepEqual(snapshot(), before);
    group.shells[2].step(dt);
    const advanced = snapshot();
    assert.throws(() => group.contacts(dt, options, flags), RangeError);
    assert.throws(() => group.step(dt, options, flags), RangeError);
    assert.deepEqual(snapshot(), advanced);
}

{
    const { group, options } = await scene();
    group.shells[0].setLoad(0, [1, 0, 0]);
    group.shells[2].addNode([0, 0, 1]);
    const snapshot = () => group.shells.map((m, i) => state(m, i === 2 ? 4 : 3));
    const before = snapshot();
    assert.throws(() => group.step(dt, options, [true, true, true]), RangeError);
    assert.deepEqual(snapshot(), before);
}
