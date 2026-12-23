// Replay the rigid tire that falls onto a box patch with Bullet contacts through Wasm: same file, cases and
// tolerances as wheel_patch.rs, which describes them.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./wheel-patch.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const [RADIUS, HEIGHT, MASS] = [0.467, 0.254, 66.4];
const STEPS = 100;
const FIRST_LOAD = 45;
const EXACT = 2.2e-15;

async function scene(first) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({ friction: Math.fround(0.6), restitution: Math.fround(0.4), bounceThreshold: 0, recovery: 1 });
    world.addBody({ fixed: true, mass: 1, position: [0, 0, -0.5], box: [4, 4, 1] });
    const transverse = MASS * (3 * RADIUS * RADIUS + HEIGHT * HEIGHT) / 12;
    world.addBody({ mass: MASS, cylinder: [RADIUS, HEIGHT], inertia: [transverse, MASS * RADIUS * RADIUS / 2, transverse] });
    world.setReferenceToWorld(1, { position: first.slice(3, 6), rotation: first.slice(6, 10) });
    world.setVelocity(1, first.slice(10, 13));
    world.setAngularVelocity(1, first.slice(13, 16));
    world.setCollisionEnvelope(0, 0.03);
    world.setCollisionEnvelope(1, 0.03);
    world.setMeshBoxMargin(0, 0.01);
    world.setMeshCylinderMargin(1, 0.01);
    return world;
}

const largest = (a, b) => Math.max(...a.map((x, i) => Math.abs(x - b[i])));

async function replay(c, last) {
    const states = rows.filter(r => r[0] === 0 && r[1] === c);
    const contacts = rows.filter(r => r[0] === 1 && r[1] === c);
    assert.equal(states.length, STEPS);
    const world = await scene(states[0]);
    const out = { state: 0, geometry: 0, distance: 0, force: 0, counts: [] };
    for (const [step, s] of states.entries()) {
        assert.equal(s[2], step);
        const b = world.state(1);
        const state = [...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity];
        world.step(1e-3);
        const reports = world.contactReports();
        const cpp = contacts.filter(r => r[2] === step);
        assert.equal(s[16], cpp.length);
        out.counts.push([reports.length, cpp.length]);
        if (step > last) continue;
        out.state = Math.max(out.state, largest(state, s.slice(3, 16)));
        if (reports.length !== cpp.length) continue;
        reports.forEach((r, i) => {
            const [point, sign] = r.a === 1 ? [r.pointA, -1] : [r.pointB, 1];
            const rust = [...point, ...r.normal.map(x => sign * x)];
            out.geometry = Math.max(out.geometry, largest(rust, [...cpp[i].slice(4, 7), ...cpp[i].slice(10, 13)]));
            out.distance = Math.max(out.distance, Math.abs(r.depth - cpp[i][13]));
            const force = r.force.map(x => sign * x);
            const expected = cpp[i].slice(14, 17);
            out.force = Math.max(out.force, largest(force, expected) / Math.max(Math.hypot(...expected), 1));
        });
    }
    return out;
}

async function check(c, last, limits) {
    const r = await replay(c, last);
    const found = [r.state, r.geometry, r.distance, r.force];
    console.log(`case ${c} to step ${last}: ${found.join(", ")}`);
    found.forEach((x, k) => assert.ok(x < limits[k], `case ${c} to step ${last}: ${["state", "geometry", "distance", "force"][k]} ${x}`));
}
await check(2, STEPS - 1, [4.5e-15, EXACT, EXACT, 3e-14]);
await check(3, STEPS - 1, [4.3e-12, EXACT, EXACT, 5.7e-12]);
await check(0, FIRST_LOAD, [EXACT, EXACT, EXACT, 1.8e-14]);
await check(0, STEPS - 1, [1.2e-14, EXACT, EXACT, 1e-12]);
await check(1, FIRST_LOAD - 1, [1.6e-14, EXACT, EXACT, 1.9e-14]);
await check(1, 89, [4.5e-14, EXACT, EXACT, 7.3e-13]);
for (const c of [0, 1, 2, 3]) {
    const r = await replay(c, FIRST_LOAD);
    r.counts.forEach(([rust, cpp], step) => {
        assert.equal(rust, cpp, `case ${c} step ${step}`);
        if (c === 1 || c === 2) assert.equal(rust, 1, `case ${c} step ${step}`);
    });
    if (c === 0) assert.deepEqual(r.counts[FIRST_LOAD], [3, 3]);
}
console.log("wheel patch: contact counts equal on all 400 steps");
