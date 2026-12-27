// addEasyCylinder along each ChAxis against compiled ChBodyEasyCylinder bodies: rust/tests/body-easy-cylinder.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("body-easy-cylinder.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);

// The bounds of rust/tests/body_easy_cylinder.rs.
const tolerance = 1e-14, contactTolerance = 1e-15;
const radius = .3, height = 1.25, ball = .25;
const multiply = ([a, b, c, d], [e, f, g, h]) => [a*e - b*f - c*g - d*h, a*f + b*e + c*h - d*g,
    a*g - b*h + c*e + d*f, a*h + b*g - c*f + d*e];
const pose = { position: [1, -.5, .25],
    rotation: multiply([Math.cos(.1875), 0, Math.sin(.1875), 0], [Math.cos(.125), Math.sin(.125), 0, 0]) };
const rotate = (q, v) => multiply(multiply(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
let worst = 0, worstContact = 0, samples = 0;
for (const [n, row] of rows.entries()) {
    const a = Math.floor(n / 4), id = n % 4, contact = id < 3;
    assert.deepEqual([row.length, row[0], row[1]], [22, a, id]);
    const w = await createSystem(module, [.25, -.5, -2]);
    const body = w.addEasyCylinder({ axis: "xyz"[a], radius, height, collide: contact, fixed: contact, ...pose });
    if (!contact) {
        w.setVelocity(body, [.5, .25, -.125]);
        w.setAngularVelocity(body, [.75, -1.25, .5]);
    }
    const { mass } = w.massProperties(), { inertia } = w.inertiaTensors(body);
    // The tensor is in the axes of referenceFrame(), which are those of a turned shape: its axis is the last one.
    const moments = [0, 1, 2].map(k => inertia[k][k]);
    if (contact && a < 2) moments.splice(a, 0, moments.pop());
    const got = [mass, ...moments];
    if (contact) {
        const at = [0, 0, 0];
        at[id] = (id === a ? height / 2 : radius) + ball - .01;
        const m = 1000 * 4 / 3 * Math.PI * ball ** 3;
        w.addBody({ mass: m, position: rotate(pose.rotation, at).map((x, k) => x + pose.position[k]), radius: ball,
            inertia: Array(3).fill(.4 * m * ball * ball) });
    }
    const contacts = w.contacts();
    assert.equal(contacts.length, row[6]);
    worstContact = Math.max(worstContact, Math.abs(contacts.reduce((sum, c) => sum + c.depth, 0) - row[7]));
    for (let k = 0; k < 16; k++) w.step(1 / 1024);
    const s = w.state(body);
    got.push(w.time, ...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity);
    const expected = [...row.slice(2, 6), ...row.slice(8)];
    assert.equal(got.length, expected.length);
    got.forEach((g, k) => {
        const error = Math.abs(g - expected[k]) / Math.max(1, Math.abs(expected[k]));
        assert.ok(error <= tolerance, `axis ${a}, case ${id}, value ${k}: ${g} for ${expected[k]}`);
        worst = Math.max(worst, error);
    });
    samples += got.length + 2;
}
assert.equal(samples, 240);
assert.ok(worstContact <= contactTolerance, `${worstContact}`);

const w = await createSystem(module), size = { radius: .5, height: 1 };
for (const options of [{ axis: "w" }, { axis: 0 }, { radius: 0 }, { radius: NaN }, { height: -1 }, { height: undefined },
    { density: 0 }, { density: Infinity }, { radius: 1e200, height: 1e200 }, { collide: 1 }, { fixed: 1 }, { extra: 1 },
    { position: [0, NaN, 0] }, { rotation: [0, 0, 0, 0] }]) {
    assert.throws(() => w.addEasyCylinder({ ...size, ...options }), RangeError, JSON.stringify(options));
}
// A refused body leaves the system as it was.
assert.equal(w.addEasyCylinder(size), 0);
console.log(`Wasm ChBodyEasyCylinder: ${samples} samples, largest error ${worst}, contact distance ${worstContact}`);
