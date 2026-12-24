// Swept shell self-contact through the standalone Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShell } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32;
const zero = [0, 0, 0];
const ply = { young: 1000, poisson: 0, density: 60, thickness: 0.1 };
const settings = {
    sweepRadius: d, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 0, gt: 0 },
};
const damped = { ...settings, coefficients: { ...settings.coefficients, gn: 2, gt: 1 } };

async function panels(adjacent = false) {
    const m = await createShell(module);
    for (const p of [[-1, -1, 0], [1, -1, 0], [0, 1, 0], [0, 0, d], [0.5, 0, 0.5 + d]]) m.addNode(p);
    if (!adjacent) m.addNode([0, 0.5, 0.5 + d]);
    m.addTriangle([0, 1, 2], ply);
    m.addTriangle([3, 4, adjacent ? 0 : 5], ply);
    return m;
}

async function parallelPanels() {
    const m = await createShell(module);
    for (const p of [[-1, -1, 0], [1, -1, 0], [0, 1, 0], [-0.25, -0.25, d], [0.25, -0.25, d], [0, 0.25, d]]) {
        m.addNode(p);
    }
    m.addTriangle([0, 1, 2], ply);
    m.addTriangle([3, 4, 5], ply);
    return m;
}

function sliding(m) {
    for (let i = 3; i < 6; i++) m.setVelocity(i, [0.25, 0, -0.125]);
    return m;
}

async function foldedStrip() {
    const m = await createShell(module);
    for (const p of [[-1, -1, 0], [1, -1, 0], [0, 1, 0], [1, -1, 0.5], [0, 1, 0.5], [0, 0, d]]) m.addNode(p);
    for (const ids of [[0, 1, 2], [2, 1, 3], [2, 3, 4], [4, 3, 5]]) m.addTriangle(ids, ply);
    return m;
}

function near(a, b) {
    a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-12, a + " vs " + b));
}

function same(m, manual, count = 6) {
    assert.equal(m.time, manual.time);
    for (let i = 0; i < count; i++) {
        const a = m.node(i), b = manual.node(i);
        near(a.position, b.position);
        near(a.velocity, b.velocity);
    }
}

function momentum(m) {
    const p = [...zero];
    for (let i = 0; i < 6; i++) {
        const { velocity, mass } = m.node(i);
        velocity.forEach((v, j) => p[j] += v * mass);
    }
    return p;
}

{
    const m = await panels(), manual = await panels();
    // Normal force 128 * (2d - d) = 4. The origin projects onto the tilted
    // upper plane at (-d/3,-d/3,2d/3), outside the tip.
    const loads = [-1, -1, -2, 4 + 16 * d / 3, -8 * d / 3, -8 * d / 3];
    loads.forEach((f, i) => manual.setLoad(i, [0, 0, f]));
    manual.step(dt);
    loads.forEach((_, i) => manual.setLoad(i, zero));
    assert.equal(m.stepWithSelfContact(dt, settings), 1);
    same(m, manual);
    near(momentum(m), zero);
    m.step(dt);
    manual.step(dt);
    same(m, manual);
}

{
    const m = await panels(), manual = await panels();
    for (const shell of [m, manual]) {
        for (let i = 3; i < 6; i++) shell.setLoad(i, [shell.node(i).mass / dt, 0, 0]);
        shell.step(dt);
        for (let i = 3; i < 6; i++) shell.setLoad(i, zero);
    }
    // At 1 m/s slip, kt * dt gives 4 N, capped to 2 N by friction.
    const before = momentum(m);
    manual.stepWithContacts(dt, [
        { face: 0, point: [dt, 0, d], force: [2, 0, -4] },
        { face: 1, point: [dt, 0, 0], force: [-2, 0, 4] },
    ]);
    assert.equal(m.stepWithSelfContact(dt, settings), 1);
    same(m, manual);
    near(momentum(m), before);
}

{
    const shell = sliding(await parallelPanels()), manual = sliding(await parallelPanels());
    const hits = shell.selfContacts(dt, damped);
    assert.equal(hits.length, 3);
    for (let i = 3; i < 6; i++) {
        const [x, y] = manual.node(i).position;
        const hit = hits.find(({ pointA }) => pointA[0] === x && pointA[1] === y);
        assert.ok(hit);
        assert.deepEqual(hit.faces, [0, 1]);
        near(hit.pointA, [x, y, d]);
        near(hit.pointB, [x, y, 0]);
        near(hit.normal, [0, 0, 1]);
        assert.equal(hit.depth, -d);
        assert.equal(hit.effectiveRadius, 0.1);
        // Effective mass 1/2. Tangential force stays below the Coulomb cap.
        near(hit.force, [-(4096 * dt + 0.5) * 0.25, 0, 128 * d + 0.125]);
    }
    same(shell, manual);
    manual.stepWithContacts(dt, hits.flatMap(({ faces, pointA, pointB, force }) => [
        { face: faces[0], point: pointA, force: force.map(v => -v) },
        { face: faces[1], point: pointB, force },
    ]));
    assert.equal(shell.stepWithSelfContact(dt, damped), 3);
    same(shell, manual);
}

{
    const shell = await panels();
    const smc = { ...settings.smc, model: "hertz" };
    const hits = shell.selfContacts(dt, { ...settings, smc });
    assert.equal(hits.length, 1);
    const [hit] = hits;
    assert.equal(hit.effectiveRadius, 0.1);
    assert.ok(hit.force[2] > 0);
    // With explicit Hertz coefficients the force scales linearly with radius.
    const adjusted = shell.selfContacts(dt, { ...settings, smc: { ...smc, effectiveRadius: 0.2 } });
    assert.deepEqual(adjusted, [{ ...hit, force: hit.force.map(v => 2 * v) }]);
}

for (const adjacent of [true, false]) {
    const m = await panels(adjacent), free = await panels(adjacent);
    free.step(dt);
    const options = { sweepRadius: adjacent ? d : d / 2 };
    assert.deepEqual(m.selfContacts(dt, options), []);
    assert.equal(m.stepWithSelfContact(dt, options), 0);
    same(m, free, adjacent ? 5 : 6);
}

{
    const m = await panels(), clean = await panels();
    for (const shell of [m, clean]) shell.setLoad(4, [0, 1, 0]);
    for (const bad of [{ sweepRadius: 0 }, { friction: -1 }, { restitution: 2 },
        { smc: { model: "bad" } }, { coefficients: { kn: NaN } }, { elasticity: { young: -1 } }]) {
        assert.throws(() => m.selfContacts(dt, { ...settings, ...bad }), RangeError);
        assert.throws(() => m.stepWithSelfContact(dt, { ...settings, ...bad }), RangeError);
    }
    for (const step of [0, NaN]) assert.throws(() => m.selfContacts(step, settings), RangeError);
    for (const step of [0, Number.MAX_VALUE]) {
        assert.throws(() => m.stepWithSelfContact(step, settings), RangeError);
        same(m, clean);
    }
    assert.equal(m.stepWithSelfContact(dt, settings), 1);
    clean.stepWithSelfContact(dt, settings);
    same(m, clean);
}

// Compare the net force on the initially stationary lower panel with
// ChDefaultContactForceTorqueSMC. No external forces act during contact.
const cases = (await readFile(new URL("./shell-smc.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(cases.length, 24);
for (const row of cases) {
    const [model, properties, slide, speed, ...force] = row.split(",");
    const shell = await panels();
    for (let i = 3; i < 6; i++) {
        const scale = shell.node(i).mass / dt;
        shell.setLoad(i, [scale * Number(slide), 0, scale * Number(speed)]);
    }
    shell.step(dt);
    for (let i = 3; i < 6; i++) shell.setLoad(i, zero);
    const before = momentum(shell);
    assert.equal(shell.stepWithSelfContact(dt, {
        sweepRadius: d, smc: { model, useMaterialProperties: properties === "1" },
    }), 1);
    const lower = [...zero];
    for (let i = 0; i < 3; i++) {
        const { mass, velocity } = shell.node(i);
        velocity.forEach((v, j) => lower[j] += mass * v / dt);
    }
    force.forEach((f, j) => assert.ok(Math.abs(lower[j] + Number(f)) < 1e-9, row));
    near(momentum(shell), before);
}

{
    const shell = await createShell(module);
    shell.addNode(zero);
    shell.addNode([1, 0, 0], true);
    shell.setVelocity(0, [0, 1, 0]);
    assert.throws(() => shell.setVelocity(0, [NaN, 0, 0]));
    assert.throws(() => shell.setVelocity(1, [1, 0, 0]));
    assert.throws(() => shell.setVelocity(2, zero));
    near(shell.node(0).velocity, [0, 1, 0]);
    near(shell.node(1).velocity, zero);
}

{
    const initial = await foldedStrip(), reset = await foldedStrip();
    reset.setScalarContacts(true);
    reset.setScalarContacts(false);
    reset.setBendingModel("chrono");
    reset.setBendingModel("exact");
    for (let i = 0; i < 32; i++) {
        initial.stepWithSelfContact(dt, settings);
        reset.stepWithSelfContact(dt, settings);
    }
    same(initial, reset);
}

async function replay(suffix, shell, options, positionTolerance, scalar) {
    if (scalar) {
        shell.setScalarContacts(true);
        // Rejected inputs must leave the selected contact mode in effect.
        for (const invalid of [0, 1, null, undefined, "false", {}, []]) {
            assert.throws(() => shell.setScalarContacts(invalid), RangeError);
        }
    }
    const before = momentum(shell);
    const csv = await readFile(new URL(`shell-self-contact${suffix}.csv`, import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (let i = 0; i < 256; i++) {
        const hits = shell.selfContacts(dt, options);
        for (const { pointA, pointB, normal, depth, effectiveRadius } of hits) {
            const projected = normal.reduce((sum, n, j) => sum + n * (pointB[j] - pointA[j]), 0);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12, `step ${i}`);
            assert.ok(depth < 0 && Math.abs(projected - depth) < (scalar ? 3e-9 : 1e-12), `step ${i}`);
            assert.equal(effectiveRadius, 0.1);
        }
        const count = shell.stepWithSelfContact(dt, options);
        assert.equal(hits.length, count);
        if (count) active++;
        const row = [i, count];
        for (let id = 0; id < 6; id++) {
            const { position, velocity } = shell.node(id);
            row.push(...position, ...velocity);
        }
        const expected = rows[i].split(",").map(Number);
        assert.equal(expected.length, 38);
        assert.equal(expected[0], i);
        assert.equal(expected[1], count);
        for (let j = 2; j < row.length; j++) {
            const tolerance = scalar ? 1e-13 : (j - 2) % 6 < 3 ? positionTolerance : 1e-8;
            assert.ok(Math.abs(row[j] - expected[j]) <= tolerance,
                `step ${i}, field ${j}, ${row[j]} vs ${expected[j]}`);
        }
        near(momentum(shell), before);
    }
    assert.ok(active > 1 && active < 256);
    assert.equal(shell.stepWithSelfContact(dt, options), 0);
}

for (const scalar of [false, true]) {
    const folded = await foldedStrip();
    folded.setBendingModel("chrono");
    // Rejection must leave the selected bending model in effect for the replay.
    for (const invalid of ["unknown", 1, null]) {
        assert.throws(() => folded.setBendingModel(invalid), RangeError);
    }
    for (const [suffix, shell, options, positionTolerance] of [
        ["", await panels(), settings, 1e-9],
        ["-slide", sliding(await panels()), settings, 1e-9],
        ["-fold", folded, settings, 1e-9],
        ["-multi", sliding(await parallelPanels()), damped, 2e-9],
    ]) {
        await replay(suffix, shell, options, positionTolerance, scalar);
    }
}
