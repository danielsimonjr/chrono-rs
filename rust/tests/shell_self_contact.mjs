// Swept shell self-contact through the standalone Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShell } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32;
const zero = [0, 0, 0];
const settings = {
    sweepRadius: d, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 0, gt: 0 },
};

async function panels(adjacent = false) {
    const m = await createShell(module);
    for (const p of [[-1, -1, 0], [1, -1, 0], [0, 1, 0], [0, 0, d], [0.5, 0, 0.5 + d]]) m.addNode(p);
    if (!adjacent) m.addNode([0, 0.5, 0.5 + d]);
    const ply = { young: 1000, poisson: 0, density: 60, thickness: 0.1 };
    m.addTriangle([0, 1, 2], ply);
    m.addTriangle([3, 4, adjacent ? 0 : 5], ply);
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

for (const adjacent of [true, false]) {
    const m = await panels(adjacent), free = await panels(adjacent);
    free.step(dt);
    assert.equal(m.stepWithSelfContact(dt, { sweepRadius: adjacent ? d : d / 2 }), 0);
    same(m, free, adjacent ? 5 : 6);
}

{
    const m = await panels(), clean = await panels();
    for (const shell of [m, clean]) shell.setLoad(4, [0, 1, 0]);
    for (const bad of [{ sweepRadius: 0 }, { friction: -1 }, { restitution: 2 },
        { smc: { model: "bad" } }, { coefficients: { kn: NaN } }, { elasticity: { young: -1 } }]) {
        assert.throws(() => m.stepWithSelfContact(dt, { ...settings, ...bad }), RangeError);
    }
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
    const shell = await panels();
    let active = 0;
    for (let i = 0; i < 256; i++) {
        if (shell.stepWithSelfContact(dt, settings)) active++;
        near(momentum(shell), zero);
    }
    assert.ok(active > 1 && active < 256);
    assert.equal(shell.stepWithSelfContact(dt, settings), 0);
}
