// A rotated axial oscillator checks both the internal force and the implicit tangent.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, load = 2;
const reference = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const axial = x => [0.6 * x, 0.8 * x, 0];
const tip = q => [2 + 0.6 * (1 + q), -1 + 0.8 * (1 + q), 3];
const snapshot = () => [mesh.time, mesh.corotated(), ...reference.map((_, i) =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];

function near(actual, expected) {
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-11,
        `component ${i}: ${actual[i]} vs ${x}`));
}

for (const method of ["implicit", "chronoImplicit"]) {
    for (const bar of [false, true]) {
        mesh.reset();
        const ids = reference.map((position, i) => mesh.addNode(position, i !== 1));
        mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
        if (bar) mesh.addBar(0, 1, { area: 0.25, density: 8, young: 128, damping: 1 / 8 });
        mesh.setCorotated(true);
        // The unit tetrahedron contributes 1 kg and E/6 = 64 N/m along X.
        // The optional parallel bar adds 1 kg, 32 N/m and 4 N s/m.
        const mass = bar ? 2 : 1, k = bar ? 96 : 64, c = bar ? 4 : 0;
        let q = 1 / 8, v = 1 / 4;
        mesh.setPositions([[0, [2, -1, 3]], [1, tip(q)], [2, [1.2, -0.4, 3]], [3, [2, -1, 4]]]);
        mesh.setLoad(1, axial(load));
        const supports = () => [0, 2, 3].map(i => mesh.node(i));
        const fixed = supports();

        // Reject both an overflowing incoming shape and a valid start whose
        // solved velocity overflows. A step through the opposite face is
        // accepted: ChElementTetraCorot_4 negates the reflection.
        for (const [extension, speed] of [[1e200, v], [q, -1e200]]) {
            mesh.setPosition(1, tip(extension));
            mesh.setVelocity(1, axial(speed));
            const before = snapshot();
            assert.throws(() => mesh.step(dt, method), RangeError);
            assert.deepEqual(snapshot(), before);
        }

        mesh.setVelocity(1, axial(v));
        for (let step = 1; step <= 16; step++) {
            // Chrono also includes incoming bar damping in its residual.
            const damping = method === "chronoImplicit" ? c * v : 0;
            v = (mass * v + dt * (load - k * q - damping)) / (mass + dt * c + dt ** 2 * k);
            q += dt * v;
            mesh.step(dt, method);
            const node = mesh.node(1);
            assert.equal(node.mass, mass);
            near(node.position, tip(q));
            near(node.velocity, axial(v));
            near(mesh.tetraCorotated(0).forces[1], axial(-64 * q));
            assert.deepEqual(supports(), fixed);
            assert.equal(mesh.time, dt * step);
        }
    }
}
