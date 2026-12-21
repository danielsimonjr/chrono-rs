// Analytical checks of mass- and stiffness-proportional damping on XYZ solids.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const zero = [0, 0, 0], unit = [1, 0, 0], reference = [zero, unit, [0, 1, 0], [0, 0, 1]];
const dt = 1 / 16, q = 1 / 8, v = 1 / 4, k = 64;
const alpha = 0.5, beta = 0.02, damping = { alpha, beta };
const off = { alpha: 0, beta: 0 };
const axis = (rotated, x) => rotated ? [0, x, 0] : [x, 0, 0];

function prepare(rotated) {
    mesh.reset();
    const ids = reference.map((p, i) => mesh.addNode(p, i !== 1, i === 1 ? 3 : 0));
    mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
    mesh.setCorotated(rotated);
    mesh.setPositions([[1, axis(rotated, 1 + q)], [2, rotated ? [-1, 0, 0] : reference[2]]]);
    mesh.setVelocity(1, axis(rotated, v));
}
function near(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-12,
        `component ${i}: ${actual[i]} vs ${x}`));
}
function forces(expected) {
    const actual = mesh.tetraDampingForces(0);
    assert.equal(actual.length, 4);
    actual.forEach((force, i) => near(force, expected[i]));
}

// The tetrahedron contributes 1 kg per node. The 3 kg point mass affects
// acceleration but contributes nothing to the element damping force.
const mass = 4, c = alpha + beta * k;
prepare(true);
forces([zero, zero, zero, zero]);
mesh.setTetraDamping(0, { alpha, beta: 0 });
forces([zero, [0, -alpha * v, 0], zero, zero]);
mesh.setTetraDamping(0, { alpha: 0, beta });
const axial = beta * k * v;
forces([[0, axial, 0], [0, -axial, 0], zero, zero]);
// Without rotation, the same velocity is a shear in the reference frame.
mesh.setCorotated(false);
const shear = axial / 2;
forces([[shear, shear, 0], [0, -shear, 0], [-shear, 0, 0], zero]);
mesh.setCorotated(true);
mesh.setTetraDamping(0, damping);
forces([[0, axial, 0], [0, -c * v, 0], zero, zero]);
near(mesh.tetraCorotated(0).forces[1], [0, -k * q, 0]);

const snapshot = () => [mesh.time, mesh.tetraDampingForces(0), ...reference.map((_, i) => mesh.node(i))];
const before = snapshot();
for (const id of [-1, 1, 0.5, 2 ** 32, NaN]) {
    assert.throws(() => mesh.setTetraDamping(id, off), RangeError);
    assert.throws(() => mesh.tetraDampingForces(id), RangeError);
}
for (const invalid of [null, undefined, {}, { alpha }, { beta }, [alpha, beta]]) {
    assert.throws(() => mesh.setTetraDamping(0, invalid), RangeError);
}
for (const key of ["alpha", "beta"]) {
    for (const bad of [-1, NaN, Infinity, null, "0", false]) {
        assert.throws(() => mesh.setTetraDamping(0, { ...damping, [key]: bad }), RangeError);
    }
}
assert.deepEqual(snapshot(), before);
mesh.setTetraDamping(0, off);
forces([zero, zero, zero, zero]);

// Local axial extension follows M q'' + C q' + K q = 0. For this linear
// oscillator Euler, Heun and RK4 give the order 1, 2 and 4 Taylor polynomials.
function expectedStep(method) {
    const acceleration = (x, speed) => -(k * x + c * speed) / mass;
    if (method === "explicit") {
        const speed = v + dt * acceleration(q, v);
        return [q + dt * speed, speed];
    }
    if (method === "implicit" || method === "chronoImplicit") {
        const incoming = method === "chronoImplicit" ? c * v : 0;
        const speed = (mass * v - dt * (k * q + incoming)) / (mass + dt * c + dt ** 2 * k);
        return [q + dt * speed, speed];
    }
    const order = { euler: 1, heun: 2, rk4: 4 }[method];
    let x = q, speed = v, dx = q, dv = v;
    for (let i = 1; i <= order; i++) {
        [dx, dv] = [dt * dv / i, dt * acceleration(dx, dv) / i];
        x += dx;
        speed += dv;
    }
    return [x, speed];
}
for (const rotated of [false, true]) {
    for (const method of ["explicit", "euler", "heun", "rk4", "implicit", "chronoImplicit"]) {
        prepare(rotated);
        mesh.setTetraDamping(0, damping);
        const [x, speed] = expectedStep(method);
        mesh.step(dt, method);
        assert.equal(mesh.time, dt);
        assert.equal(mesh.node(1).mass, mass);
        near(mesh.node(1).velocity, axis(rotated, speed));
        near(mesh.node(1).position, axis(rotated, 1 + x));
        forces([axis(rotated, beta * k * speed), axis(rotated, -c * speed), zero, zero]);
    }
}
