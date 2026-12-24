// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid, createCoupledSystem, createFlexibleSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b, tol = 1e-7) => assert.ok(Math.abs(a - b) < tol, a + " != " + b);
const base = { h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 1 };
const zero = [0, 0, 0], dt = 1e-6;
const consistency = { spacing: 1 };

// Replace one fluid neighbor by the same stationary marker on either a
// rigid body or a shell. The central particle always has 26 neighbors.
async function scene(create, options, dense) {
    const sim = await create(module, options);
    if (create === createCoupledSystem) {
        const wall = sim.addBody({ fixed: true, position: [0, 0, 1] });
        sim.attachMarker(wall, zero);
    } else if (create === createFlexibleSystem) {
        for (const p of [[0, 0, 1], [1, 0, 1], [0, 1, 1]]) sim.addNode(p, true);
        sim.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
        sim.attachMarker(0, [1, 0, 0]);
    }
    sim.addParticle(zero);
    if (dense) {
        for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) for (let z = -1; z <= 1; z++) {
            if (x === 0 && y === 0 && (z === 0 || (z === 1 && create !== createFluid))) continue;
            sim.addParticle([x, y, z], [x, x * x, 0]);
        }
    } else {
        sim.addParticle([1, 0, 0], [-1, 1, 0], 2.1);
    }
    return sim;
}

// For a cubic kernel at unit spacing, the gradient moment at the center
// is isotropic. Sum the axial, face-diagonal and body-diagonal shells.
const g = 0.75 / Math.PI, u = Math.SQRT2, v = Math.sqrt(3);
const moment = 2 * g * (1 + 4 * (2 - u) ** 2 / u + 4 * (2 - v) ** 2 / v);
// At rest density 8 m μ / (2 ρ)² = 1. The pair law weights each
// neighbor's y velocity by -d W'(d) / (d² + 0.01). Each shell has
// respectively 2, 8 or 8 neighbors with x² = 1.
const weight = d => g * d * (2 - d) ** 2 / (d * d + 0.01);
const pairSum = 2 * weight(1) + 8 * weight(u) + 8 * weight(v);
// A stationary marker's ghost velocity is the negative weighted mean of
// x² at its five axial, eight face-diagonal and four body-diagonal neighbors.
const w2 = (2 - u) ** 3, w3 = (2 - v) ** 3;
const wallMean = (2 + 6 * w2 + 4 * w3) / (5 + 8 * w2 + 4 * w3);
const diagnostics = sim => sim.fluidDiagnostics({ spacing: 1 });
const particles = sim => [sim.particle(0), sim.particle(1)];

for (const create of [createFluid, createCoupledSystem, createFlexibleSystem]) {
    for (const invalid of [null, false, true, [], {}, 1,
        ...[0, -1, "1", null, NaN, Infinity, 1e-200, 1e200].map(spacing => ({ spacing }))]) {
        await assert.rejects(create(module, { ...base, consistency: invalid }), RangeError);
    }

    // Insufficient support leaves the original equations intact, including
    // viscosity, density diffusion and XSPH transport.
    const sparse = { ...base, artificialViscosity: 0.25, deltaSph: 0.2, xsph: 0.5 };
    const original = await scene(create, sparse, false);
    const fallback = await scene(create, { ...sparse, consistency }, false);
    assert.deepEqual(diagnostics(fallback), diagnostics(original));
    for (const sim of [original, fallback]) sim.step(dt, "symplectic");
    assert.deepEqual(particles(fallback), particles(original));

    // The same dense geometry with a smaller nominal volume falls below
    // the support threshold. Diagnostic spacing is an independent input.
    const raw = await scene(create, base, true);
    const small = await scene(create, { ...base, consistency: { spacing: 0.5 } }, true);
    const corrected = await scene(create, { ...base, consistency }, true);
    const reference = diagnostics(raw)[0];
    assert.deepEqual(diagnostics(small)[0], reference);
    const initial = corrected.particle(0);
    const row = diagnostics(corrected)[0];
    assert.deepEqual(corrected.particle(0), initial);
    assert.equal(corrected.time, 0);
    const { acceleration, force, densityRate, ...geometry } = row;
    const { acceleration: plain, force: plainForce, densityRate: plainRate, ...baseline } = reference;
    assert.deepEqual(geometry, baseline);
    assert.equal(row.boundaryNeighbors, create === createFluid ? 0 : 1);
    assert.equal(row.fluidNeighbors + row.boundaryNeighbors, 26);
    near(plainRate, -2 * moment);
    near(densityRate, -2);
    // div([x, x², 0]) = 1 and the y Laplacian is 2. The ghost replaces
    // a zero y velocity at +Z, reducing the viscous acceleration.
    const ghost = create === createFluid ? 0 : -wallMean;
    const rawAy = pairSum + weight(1) * ghost;
    const ay = 1 + g * ghost / moment;
    near(plain[1], rawAy);
    near(plainForce[1], base.mass * rawAy);
    near(acceleration[1], ay);
    near(force[1], base.mass * ay, 2e-7);

    const method = create === createFluid ? "euler" : "midpoint";
    raw.step(dt, method);
    small.step(dt, method);
    assert.deepEqual(small.particle(0), raw.particle(0));
    assert.equal(corrected.stepAdaptive(dt, method), dt);
    const p = corrected.particle(0);
    near((p.density - initial.density) / dt, densityRate, 1e-4);
    near(p.velocity[1] / dt, ay, 1e-4);
    assert.equal(corrected.time, dt);
}
