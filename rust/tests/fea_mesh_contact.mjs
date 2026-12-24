// The node cloud of the mixed mesh through WebAssembly: the same fixture as fea_mesh_contact.rs (2 x 2 ANCF 3423
// shells with a ChContactSurfaceNodeCloud falling on the box of a fixed ChBody, src/tests/rust/fea-mesh-contact.sh),
// the box on a free body (fea-mesh-contact.sh --free), the limits of the export and the state after rejected calls.
// Tolerances as in fea_mesh_contact.rs, about five times the largest native errors: the scalar GJK of the port and
// Bullet's reach the box face through different simplices, so the witness points differ by one or two f32 ulps
// from the first contact on. Contact counts are exact; before the first contact the states agree within 1e-11.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const POSITION_TOL = 1e-6;
const VELOCITY_TOL = 5e-4;
const POINT_TOL = 1e-6;
const NORMAL_TOL = 1e-4;
const DISTANCE_TOL = 1e-7;
const FORCE_TOL = 2e-4;
const FREE_TOL = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-mesh-contact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const freeRows = (await readFile(new URL("fea-mesh-contact-free.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const material = { friction: 0.3, restitution: 0.8, young: 2e5, poisson: 0.3 };

async function build({ cloud = true, free = false } = {}) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (const r of rows.filter(r => r[0] === 1)) {
        assert.equal(mesh.addNode("xyzD", { x: r.slice(2, 8), v: r.slice(8, 14) }), r[1]);
    }
    const layer = { thickness: 0.01, angle: 0, density: 500, young: 2e6, poisson: 0.3 };
    for (let i = 0; i < 2; i++) {
        for (let j = 0; j < 2; j++) {
            mesh.addShellAncf([3 * i + j, 3 * (i + 1) + j, 3 * (i + 1) + j + 1, 3 * i + j + 1],
                { lengthX: 0.1, lengthY: 0.1, alpha: 0.01, layers: [layer] });
        }
    }
    const body = free
        ? mesh.addNode("xyzrot", { x: [0, 0, -0.05, 1, 0, 0, 0], v: [0, 0, 0.3, 0.4, -0.3, 0.2] }, false)
        : mesh.addNode("xyzrot", { x: [0, 0, -0.05, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] }, true);
    mesh.setMass(body, 10, free ? [[0.8417, 0, 0], [0, 0.8417, 0], [0, 0, 1.6667]] : [[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    mesh.setContact({ envelope: 0.002, margin: 0.001 });
    assert.equal(mesh.addContactBox(body, [1, 1, 0.1], material), 0);
    if (cloud) assert.equal(mesh.addNodeCloud([0, 1, 2, 3, 4, 5, 6, 7, 8], 0.005, material), 0);
    return mesh;
}

const close = (got, want, tol, what) => {
    assert.equal(got.length, want.length, what);
    const e = Math.max(0, ...got.map((g, i) => Math.abs(g - want[i])));
    assert.ok(e <= tol, `${what}: ${got} vs ${want}`);
    return e;
};

{
    const mesh = await build();
    const largest = new Array(7).fill(0);
    for (let step = 1; step <= 100; step++) {
        mesh.step(1e-3);
        const record = rows.find(r => r[0] === 2 && r[1] === step);
        const expected = rows.filter(r => r[0] === 3 && r[1] === step);
        const contacts = mesh.contacts();
        assert.equal(record[3], expected.length);
        assert.equal(contacts.length, expected.length, `step ${step}`);
        const free = expected.length === 0 && step < 10;
        for (let n = 0; n < 9; n++) {
            const { x, v } = mesh.node(n, "xyzD");
            const chunk = record.slice(4 + 12 * n, 16 + 12 * n);
            largest[0] = Math.max(largest[0], close(x, chunk.slice(0, 6), free ? FREE_TOL : POSITION_TOL, `step ${step} node ${n}`));
            largest[1] = Math.max(largest[1], close(v, chunk.slice(6), free ? FREE_TOL : VELOCITY_TOL, `step ${step} node ${n}`));
        }
        for (const e of expected) {
            const found = contacts.filter(c => c.node === e[2]);
            assert.equal(found.length, 1);
            const c = found[0];
            const what = `step ${step} contact of node ${c.node}`;
            largest[2] = Math.max(largest[2], close([...c.pointSurface, ...c.pointBox], e.slice(3, 9), POINT_TOL, what));
            largest[3] = Math.max(largest[3], close(c.normal, e.slice(9, 12), NORMAL_TOL, what));
            largest[4] = Math.max(largest[4], close([c.distance, c.radius], e.slice(12, 14), DISTANCE_TOL, what));
            largest[5] = Math.max(largest[5], close(c.force, e.slice(14, 17), FORCE_TOL, what));
        }
        const { force, torque } = mesh.contactForce(9);
        largest[6] = Math.max(largest[6], close([...force, ...torque], record.slice(112, 118), FORCE_TOL, `step ${step} box`));
    }
    console.log("largest errors", largest.map(e => e.toExponential(2)).join(" "));
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20);
}

// Rejections leave the mesh unchanged: the replay continues as before.
{
    const mesh = await build();
    const reference = await build();
    const bad = { ...material, poisson: 0.5 };
    assert.throws(() => mesh.setContact({ envelope: -1, margin: 0.001 }));
    assert.throws(() => mesh.setContact({ envelope: 0.002, margin: NaN }));
    assert.throws(() => mesh.addNodeCloud([], 0.005, material));
    assert.throws(() => mesh.addNodeCloud([0, 0], 0.005, material));
    assert.throws(() => mesh.addNodeCloud([10], 0.005, material));
    assert.throws(() => mesh.addNodeCloud([0.5], 0.005, material));
    assert.throws(() => mesh.addNodeCloud([0], 0, material));
    assert.throws(() => mesh.addNodeCloud([0], 0.005, bad));
    assert.throws(() => mesh.addNodeCloud([...Array(11).keys()], 0.005, material));
    assert.throws(() => mesh.addContactBox(0, [1, 1, 1], material));
    assert.throws(() => mesh.addContactBox(9, [1, 0, 1], material));
    assert.throws(() => mesh.addContactBox(9, [1, 1, 1], bad));
    assert.throws(() => mesh.contactForce(0));
    assert.throws(() => mesh.step(NaN));
    for (let k = 0; k < 12; k++) {
        mesh.step(1e-3);
        reference.step(1e-3);
    }
    assert.deepEqual(mesh.contacts(), reference.contacts());
    assert.equal(mesh.contacts().length, 3);
    for (let n = 0; n < 9; n++) assert.deepEqual(mesh.node(n, "xyzD"), reference.node(n, "xyzD"));
}

// A box and no surface: nothing touches.
{
    const mesh = await build({ cloud: false });
    for (let k = 0; k < 30; k++) mesh.step(1e-3);
    assert.equal(mesh.contacts().length, 0);
    assert.deepEqual(mesh.contactForce(9), { force: [0, 0, 0], torque: [0, 0, 0] });
}

// Without contact turned on, surfaces and boxes are refused.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    mesh.addNode("xyz", { x: [0, 0, 0], v: [0, 0, 0] });
    assert.throws(() => mesh.addNodeCloud([0], 0.005, material));
    assert.deepEqual(mesh.contacts(), []);
}
console.log("fea_mesh_contact.mjs: ok");

// The box on a free body takes the opposite force and torque of the nodes and moves by them.
{
    const mesh = await build({ free: true });
    let largest = [0, 0, 0, 0];
    for (let step = 1; step <= 100; step++) {
        mesh.step(1e-3);
        const r = freeRows.find(r => r[0] === 2 && r[1] === step);
        assert.equal(r.length, 131);
        assert.equal(mesh.contacts().length, r[3], `free step ${step}`);
        for (let n = 0; n < 9; n++) {
            const { x, v } = mesh.node(n, "xyzD");
            largest[0] = Math.max(largest[0], close(x, r.slice(4 + 12 * n, 10 + 12 * n), POSITION_TOL, `free ${step} ${n}`));
            largest[1] = Math.max(largest[1], close(v, r.slice(10 + 12 * n, 16 + 12 * n), VELOCITY_TOL, `free ${step} ${n}`));
        }
        const { force, torque } = mesh.contactForce(9);
        largest[2] = Math.max(largest[2], close([...force, ...torque], r.slice(112, 118), FORCE_TOL, `free ${step} box`));
        const { x, v } = mesh.node(9, "xyzrot");
        largest[3] = Math.max(largest[3], close(x, r.slice(118, 125), POSITION_TOL, `free ${step} body`), close(v, r.slice(125, 131), VELOCITY_TOL, `free ${step} body`));
    }
    console.log("free box: largest errors", largest.map(e => e.toExponential(2)).join(" "));
}
