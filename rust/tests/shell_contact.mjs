// Prescribed shell contact forces through the standalone Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShell, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024;
const zero = [0, 0, 0];

async function panel() {
    const shell = await createShell(module);
    for (const p of [zero, [1, 0, 0], [0, 1, 0], [0, -1, 0]]) shell.addNode(p, p === zero);
    const ply = { young: 1000, poisson: 0, density: 60, thickness: 0.1 };
    shell.addTriangle([0, 1, 2], ply);
    shell.addTriangle([1, 0, 3], ply);
    return shell;
}

function near(a, b) {
    assert.equal(a.length, 3);
    a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) < 1e-12, a + " vs " + b));
}

function same(shell, reference) {
    assert.equal(shell.time, reference.time);
    for (let i = 0; i < 4; i++) {
        const a = shell.node(i), b = reference.node(i);
        near(a.position, b.position);
        near(a.velocity, b.velocity);
    }
}

{
    const shell = await panel(), manual = await panel();
    shell.setLoad(3, [0, 0, -1]);
    shell.stepWithContacts(dt, [
        { face: 0, point: [0.25, 0.5, 2], force: [4, 0, 0] },
        { face: 0, point: [-0.5, 0.25, -1], force: [0, 4, 0] },
        { face: 1, point: [0.25, -0.5, 0], force: [0, 0, 4] },
    ]);
    // The second contact projects outside the face, contributing -2 Y to node 1.
    manual.setLoad(1, [1, -2, 1]);
    manual.setLoad(2, [2, 1, 0]);
    manual.setLoad(3, [0, 0, 1]);
    manual.step(dt);
    same(shell, manual);
    near(shell.node(0).position, zero);
    near(shell.node(0).velocity, zero);
    manual.setLoad(1, zero);
    manual.setLoad(2, zero);
    manual.setLoad(3, [0, 0, -1]);
    manual.step(dt);
    shell.stepWithContacts(dt, []);
    same(shell, manual);
}

{
    const shell = await panel(), manual = await panel();
    for (const m of [shell, manual]) {
        m.setLoad(1, [0, 0, 32]);
        m.step(0.125);
        m.setLoad(1, zero);
    }
    // The projected point is (0.5,0.25,0.125) on the new plane z=x/4.
    const point = [0.25, 0.25, 1.125];
    near(shell.contactVelocity(0, point), [0, 0, 1]);
    near(shell.contactVelocity(0, [1.25, -0.25, 0.3125]), [0, 0, 2.5]);
    shell.stepWithContacts(dt, [{ face: 0, point, force: [4, 8, -12] }]);
    manual.setLoad(1, [2, 4, -6]);
    manual.setLoad(2, [1, 2, -3]);
    manual.step(dt);
    same(shell, manual);
}

{
    const shell = await panel(), reference = await panel();
    for (const m of [shell, reference]) m.setLoad(3, [1, 0, 0]);
    const valid = { face: 1, point: [0, -1, 0], force: [0, 0, 1] };
    assert.throws(() => shell.contactVelocity(2, zero), RangeError);
    assert.throws(() => shell.contactVelocity(0, [NaN, 0, 0]), RangeError);
    assert.throws(() => shell.stepWithContacts(0, [valid]), RangeError);
    for (const bad of [
        { ...valid, face: 2 }, { ...valid, face: 0.5 },
        { ...valid, point: [0, 0] }, { ...valid, force: [Infinity, 0, 0] },
        // Node 2 has mass 1. At dt=1/8 this force collapses it onto node 0.
        { face: 0, point: [0, 1, 0], force: [0, -64, 0] },
    ]) {
        assert.throws(() => shell.stepWithContacts(0.125, [valid, bad]), RangeError);
        same(shell, reference);
    }
    shell.step(dt);
    reference.step(dt);
    same(shell, reference);
}

// Chrono's residual on the undeformed face and speed on its updated plane.
const fixture = await readFile(new URL("./shell-contact.csv", import.meta.url), "utf8");
const rows = fixture.trim().split("\n");
assert.equal(rows.length, 36);
for (const line of rows) {
    const data = line.split(",").map(Number);
    const point = data.slice(0, 3);
    const test = await createShell(module);
    for (const p of [[1,2,3], [3,2,3], [1,5,7]]) test.addNode(p);
    test.addTriangle([0,1,2], { young: 1000, poisson: 0, density: 3, thickness: 0.2 });
    test.stepWithContacts(dt, [{ face: 0, point, force: [4,-2,3] }]);
    for (let i = 0; i < 3; i++) {
        const { velocity, mass } = test.node(i);
        near(velocity.map(x => x * mass / dt), data.slice(3 + i * 3, 6 + i * 3));
    }
    near(test.contactVelocity(0, point), data.slice(12));
}

// Route both witnesses from the mesh query to a free shell. This simple
// test supplies a prescribed normal force, not a material response law.
{
    const geometry = await createSystem(module);
    const shell = await createShell(module);
    const vertices = [[-2,-2,0], [2,-2,0], [0,2,0],
        [0,0,1/32], [0.5,0,0.5], [0,0.5,0.5]];
    const triangles = [[0,1,2], [3,4,5]];
    for (const v of vertices) shell.addNode(v);
    for (const ids of triangles) {
        shell.addTriangle(ids, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
    }
    const hits = geometry.meshSelfContacts({ vertices, triangles, sweepRadius: 1/32 });
    assert.equal(hits.length, 1);
    const { faces: [a,b], pointA, pointB, normal } = hits[0];
    shell.stepWithContacts(dt, [
        { face: a, point: pointA, force: normal.map(x => -x) },
        { face: b, point: pointB, force: normal },
    ]);
    assert.ok(shell.contactVelocity(a, pointA)[2] < 0);
    assert.ok(shell.contactVelocity(b, pointB)[2] > 0);
    const momentum = [0,0,0];
    for (let i = 0; i < vertices.length; i++) {
        const { mass, velocity } = shell.node(i);
        velocity.forEach((v, j) => momentum[j] += mass * v);
    }
    near(momentum, zero);
}
