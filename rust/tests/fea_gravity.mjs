// Compare automatic gravity in a bar and a tetrahedron to ChMesh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const csv = await readFile(new URL("fea-gravity.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
const bar = { area: 0.25, density: 16, young: 400 };
const tetra = { density: 16, young: 400, poisson: 0.25 };
const corners = [[3, 0, 0], [4, 0, 0], [3, 1, 0], [3, 0, 1]];
function prepare(gravity, secondMass) {
    mesh.reset([0, 0, gravity]);
    assert.equal(mesh.automaticGravity(), null);
    mesh.addNode([0, 0, 0], false, 1);
    mesh.addNode([1, 0, 0], false, secondMass);
    mesh.addBar(0, 1, bar);
    mesh.addTetra(corners.map(p => mesh.addNode(p)), tetra);
    mesh.setCorotated(true);
}
const nodes = () => Array.from({ length: 6 }, (_, i) => mesh.node(i));
assert.equal(rows.length, 64);
for (const enabled of [true, false]) {
    prepare(-9.81, 3);
    mesh.setAutomaticGravity(enabled);
    assert.equal(mesh.automaticGravity(), enabled);
    const cases = rows.filter(([flag]) => flag === Number(enabled));
    assert.equal(cases.length, 32);
    for (const [i, [, step, time, ...expected]] of cases.entries()) {
        assert.deepEqual([step, time, expected.length], [i + 1, (i + 1) * dt, 36]);
        mesh.step(dt, "chronoImplicit");
        assert.equal(mesh.time, time);
        const actual = nodes().flatMap(n => [...n.position, ...n.velocity]);
        actual.forEach((x, j) => assert.ok(Math.abs(x - expected[j]) < 1e-11,
            `automatic gravity ${enabled}, step ${step}, component ${j}: ${x} vs ${expected[j]}`));
    }
}

// Equal point masses keep the bar horizontal. Each endpoint carries 1 kg
// of point mass plus 2 kg from the bar and a persistent 6 N upward load.
// Automatic gravity acts on that 1 kg and the tetrahedron. Lumped gravity
// acts on all masses. Changing modes leaves motion and mass untouched.
prepare(-12, 1);
for (const i of [0, 1]) mesh.setLoad(i, [0, 0, 6]);
let barVelocity = 0, tetraVelocity = 0;
for (const [mode, barAcceleration, tetraAcceleration] of [
    [null, -10, -12], [true, -2, -12], [false, 2, 0], [null, -10, -12],
]) {
    const before = [mesh.time, nodes()];
    if (mode === null) mesh.useLumpedGravity();
    else mesh.setAutomaticGravity(mode);
    for (const bad of [0, 1, "false", null, undefined, {}]) {
        assert.throws(() => mesh.setAutomaticGravity(bad), RangeError);
        assert.equal(mesh.automaticGravity(), mode);
    }
    assert.deepEqual([mesh.time, nodes()], before);
    mesh.step(dt);
    barVelocity += dt * barAcceleration;
    tetraVelocity += dt * tetraAcceleration;
    nodes().forEach(({ velocity, mass }, i) => {
        assert.equal(mass, i < 2 ? 3 : 2 / 3);
        const vz = i < 2 ? barVelocity : tetraVelocity;
        assert.ok(Math.hypot(velocity[0], velocity[1], velocity[2] - vz) < 1e-12);
    });
}
mesh.setAutomaticGravity(false);
mesh.reset();
assert.equal(mesh.automaticGravity(), null);
