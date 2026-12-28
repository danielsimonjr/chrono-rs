// addEasyMesh against compiled ChBodyEasyMesh bodies: rust/tests/body-easy-mesh.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, parseObj } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("body-easy-mesh.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 7);

// Relative to the larger of 1 and the value. Measured: 1.6e-14, and 0 for the distance.
const tolerance = 1.5e-13, contactTolerance = 1e-15;
const tetrahedron = { vertices: [[0, 0, 0], [1, 0, 0], [0, .5, 0], [0, 0, .75]],
    triangles: [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]] };
const open = { vertices: tetrahedron.vertices.map(([x, y, z]) => [x + .25, y + .125, z + .25]),
    triangles: tetrahedron.triangles.filter((_, i) => i !== 2) };
const file = await parseObj(module, await read("body-easy-mesh.obj"));
const multiply = ([a, b, c, d], [e, f, g, h]) => [a*e - b*f - c*g - d*h, a*f + b*e + c*h - d*g,
    a*g - b*h + c*e + d*f, a*h + b*g - c*f + d*e];
const pose = { position: [1, -.5, .25],
    rotation: multiply([Math.cos(.1875), 0, Math.sin(.1875), 0], [Math.cos(.125), Math.sin(.125), 0, 0]) };
const rotate = (q, v) => multiply(multiply(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const cases = [
    [tetrahedron, {}], [tetrahedron, { collide: true }], [tetrahedron, { collide: true, sweepRadius: .05 }],
    [tetrahedron, { computeMass: false }], [open, {}], [file, { density: 500 }], [file, { density: 500, collide: true }],
];
let worst = 0, worstContact = 0, samples = 0;
for (const [id, [mesh, options]] of cases.entries()) {
    const row = rows[id], contact = id === 1 || id === 2;
    assert.equal(row.length, 27);
    const w = await createSystem(module, [.25, -.5, -2]);
    const body = w.addEasyMesh(mesh, { ...pose, ...options, fixed: contact });
    if (!contact) {
        w.setVelocity(body, [.5, .25, -.125]);
        w.setAngularVelocity(body, [.75, -1.25, .5]);
    }
    const { inertia } = w.inertiaTensors(body), { mass } = w.massProperties();
    const got = [mass, ...w.frameComToReference(body).position,
        ...[[0, 0], [1, 1], [2, 2], [0, 1], [0, 2], [1, 2]].map(([a, b]) => inertia[a][b])];
    if (contact) {
        const position = rotate(pose.rotation, [.25, -.31, .25]).map((x, k) => x + pose.position[k]);
        const m = 1000 * 4 / 3 * Math.PI * .25 ** 3;
        w.addBody({ mass: m, position, radius: .25, inertia: Array(3).fill(.4 * m * .25 * .25) });
    }
    // Those of the first step, which starts from here.
    const contacts = w.contacts();
    assert.equal(contacts.length, row[11]);
    worstContact = Math.max(worstContact, Math.abs(contacts.reduce((sum, c) => sum + c.depth, 0) - row[12]));
    for (let k = 0; k < 16; k++) w.step(1 / 1024);
    const f = w.referenceFrame(body);
    got.push(w.time, ...f.position, ...f.orientation, ...f.velocity, ...f.angularVelocity);
    const expected = [...row.slice(1, 11), ...row.slice(13)];
    assert.equal(got.length, expected.length);
    got.forEach((g, k) => {
        const error = Math.abs(g - expected[k]) / Math.max(1, Math.abs(expected[k]));
        assert.ok(error <= tolerance, `case ${id}, value ${k}: ${g} for ${expected[k]}`);
        worst = Math.max(worst, error);
    });
    samples += got.length + 2;
}
assert.ok(worstContact <= contactTolerance, `${worstContact}`);

const w = await createSystem(module);
for (const options of [{ density: 0 }, { density: -1 }, { density: NaN }, { density: Infinity }, { density: "1" },
    { collide: true, sweepRadius: -1e-3 }, { collide: true, sweepRadius: NaN }, { computeMass: 1 }, { fixed: 1 },
    { position: [0, NaN, 0] }, { rotation: [0, 0, 0, 0] }, { rotation: [1, 0, 0] }]) {
    assert.throws(() => w.addEasyMesh(tetrahedron, options), RangeError, JSON.stringify(options));
}
const inwards = { ...tetrahedron, triangles: tetrahedron.triangles.map(([a, b, c]) => [a, c, b]) };
for (const mesh of [inwards, null, {}, { ...tetrahedron, triangles: [[0, 1, 4]] }]) {
    assert.throws(() => w.addEasyMesh(mesh), RangeError);
}
// A refused body leaves the system as it was.
assert.equal(w.addEasyMesh(tetrahedron), 0);
// Exercise the same unchecked mesh path used for open assets on a translated solid.
const translated = await createSystem(module);
const d = 1e5;
const unit = translated.addEasyMesh({
    vertices: [[d,d,d],[d+1,d,d],[d,d+1,d],[d,d,d+1]],
    triangles: tetrahedron.triangles,
}, { density: 6 });
assert.ok(Math.abs(translated.massProperties().mass-1)<1e-14);
const { inertia } = translated.inertiaTensors(unit);
for (let i=0; i<3; ++i) for (let j=0; j<3; ++j) {
    assert.ok(Math.abs(inertia[i][j] - (i === j ? 6/80 : 6/480)) < 1e-13);
}
console.log(`Wasm ChBodyEasyMesh: ${samples} samples, largest error ${worst}, contact distance ${worstContact}`);
