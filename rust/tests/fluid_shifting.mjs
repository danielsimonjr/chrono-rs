// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid, createCoupledSystem, createFlexibleSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-12, x + " != " + y);
const base = { h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 0 };
const zero = [0, 0, 0], dt = 0.01;
const ppst = { method: "ppst", spacing: 1 };
const diffusion = { method: "diffusion", spacing: 1 };
const gradient = 0.75 / Math.PI;
const particles = sim => [sim.particle(0), sim.particle(1)];

// Two particles one smoothing length apart, moving tangentially. Shifts
// change position only. The PPST cap uses promoted float literals in Chrono.
const capped = raw => raw * Math.fround(0.05) * dt / (raw + Math.fround(1e-9));
const push = dt * (1.241 - 1) / 1.241;
const pull = dt * Math.fround(0.1);
for (const [shifting, displacement] of [
    [ppst, -capped(3 * push)],
    [{ ...ppst, push: 0.1 }, -0.1 * push],
    [{ ...ppst, push: 0 }, 0],
    [{ ...ppst, spacing: 0.7 }, capped(pull)],
    [{ ...ppst, spacing: 0.7, pull: 0.25 }, 0.25 * pull],
    [{ ...ppst, spacing: 0.6 }, 0],
    // With spacing 1 the divergence is 0.75 / pi, below the default taper.
    [diffusion, 0],
    [{ ...diffusion, lower: 0, upper: 0.5, coefficient: 0.25 }, -dt * 0.25 * gradient * (gradient / 0.5)],
    [{ ...diffusion, spacing: 2.5 }, -dt * gradient],
    [{ ...diffusion, spacing: 2.5, coefficient: 0 }, 0],
]) {
    for (const xsph of [0, 0.5]) {
        const sim = await createFluid(module, { ...base, shifting, xsph });
        sim.addParticle(zero, [0, 1, 0]);
        sim.addParticle([1, 0, 0], [0, -1, 0]);
        sim.step(dt, "euler");
        for (const [i, p] of particles(sim).entries()) {
            const sign = i ? -1 : 1;
            near(p.position[0], i + sign * displacement);
            near(p.position[1], sign * dt * (1 - 2 * xsph / (4 * Math.PI)));
            assert.deepEqual(p.velocity, [0, sign, 0]);
            assert.equal(p.density, 2);
        }
    }
}

// A compressing pair starts with zero pressure. The midpoint pressure
// accelerates the particles and contributes half a dt² to symplectic drift.
function compress(sim) {
    sim.addParticle(zero, [1, 0, 0]);
    sim.addParticle([1, 0, 0], [-1, 0, 0]);
}
const d = 1 - dt;
const midGradient = gradient * d * (4 - 3 * d);
const midDensity = 2 + 2 * dt * gradient;
const acceleration = -4 * 9 * (midDensity - 2) * midGradient / midDensity ** 2;
for (const method of [undefined, "midpoint", "symplectic"]) {
    const sim = await createFluid(module, base);
    compress(sim);
    sim.step(dt, method);
    const p = sim.particle(0);
    near(p.position[0], dt + (method === "symplectic" ? dt ** 2 * acceleration / 2 : 0));
    near(p.velocity[0], 1 + dt * acceleration);
    near(p.density, 2 + 4 * dt * midGradient);
    assert.equal(sim.time, dt);
}

// A capped adaptive symplectic step must use its accepted duration for
// both stages, including PPST displacement limiting and density diffusion.
for (const shifting of [ppst, { ...diffusion, lower: 0, upper: 0.5 }]) {
    const options = { ...base, shifting, xsph: 0.25, deltaSph: 0.1 };
    const fixed = await createFluid(module, options);
    const adaptive = await createFluid(module, options);
    for (const sim of [fixed, adaptive]) {
        sim.addParticle(zero, [1, 1, 0], 2.1);
        sim.addParticle([1, 0, 0], [-1, -1, 0]);
    }
    for (const cap of [1, 0.001]) {
        const expected = Math.min(cap, adaptive.timeStepLimits().recommended);
        const used = adaptive.stepAdaptive(cap, "symplectic");
        near(used, expected);
        fixed.step(used, "symplectic");
        assert.deepEqual(particles(adaptive), particles(fixed));
        assert.equal(adaptive.time, fixed.time);
    }
}

// Compare two-way marker loads across a periodic seam with a rigid wall
// and a shell carrying the same stationary marker.
for (const shifting of [ppst, { ...diffusion, lower: 0, upper: 0.1 }]) {
    const options = { ...base, shifting, artificialViscosity: 0.5, xsph: 0.1,
        periodic: { min: zero, max: [6, 1, 1], axes: [true, false, false] } };
    const rigid = await createCoupledSystem(module, options);
    rigid.attachMarker(rigid.addBody({ fixed: true, position: [5.5, 0, 0] }), zero);
    const flex = await createFlexibleSystem(module, options);
    for (const p of [[5.5, 0, 0], [5.5, 1, 0], [5.5, 0, 1]]) flex.addNode(p, true);
    flex.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
    flex.attachMarker(0, [1, 0, 0]);
    for (const sim of [rigid, flex]) sim.addParticle([0.5, 0, 0], [-1, 0, 0]);
    for (const [a, b] of [[rigid, flex], [flex, rigid]]) {
        const start = a.particle(0).velocity[0];
        a.step(dt, "symplectic");
        assert.equal(b.stepAdaptive(dt, "symplectic"), dt);
        assert.equal(a.time, b.time);
        assert.deepEqual(a.particle(0), b.particle(0));
        const force = rigid.fluidLoad(0).force;
        assert.deepEqual(force, flex.markerForce(0));
        assert.ok(force[0] < 0);
        near(base.mass * (a.particle(0).velocity[0] - start), -dt * force[0]);
    }
    // A massless node causes the shell to reject after the fluid trial.
    flex.addNode([0, 0, 2]);
    const state = () => [flex.time, flex.particle(0), flex.markerForce(0), flex.node(0)];
    const before = state();
    assert.throws(() => flex.step(dt, "symplectic"), RangeError);
    assert.throws(() => flex.stepAdaptive(dt, "symplectic"), RangeError);
    assert.deepEqual(state(), before);
    assert.ok(flex.fluidTimeStepLimits().recommended > 0);
}

for (const create of [createFluid, createCoupledSystem, createFlexibleSystem]) {
    const sim = await create(module, { ...base, shifting: ppst });
    sim.addParticle(zero, [0, 1, 0]);
    const before = sim.particle(0);
    for (const method of [null, "unknown", "Symplectic", ...(create === createFluid ? [] : ["euler"])]) {
        assert.throws(() => sim.step(dt, method), RangeError);
        assert.throws(() => sim.stepAdaptive(dt, method), RangeError);
    }
    for (const invalid of [0, -1, "0.1", NaN, Infinity, null]) {
        assert.throws(() => sim.step(invalid, "symplectic"), RangeError);
        assert.throws(() => sim.stepAdaptive(invalid, "symplectic"), RangeError);
    }
    assert.equal(sim.time, 0);
    assert.deepEqual(sim.particle(0), before);
    for (const shifting of [null, [], {}, false, "ppst", { method: "other", spacing: 1 },
        { method: "ppst" }, { method: "diffusion" }, { ...ppst, spacing: 0 }, { ...diffusion, spacing: -1 },
        { ...ppst, spacing: "1" }, { ...diffusion, spacing: NaN }, { ...ppst, spacing: Infinity },
        { ...ppst, pull: null }, { ...ppst, push: -1 }, { ...ppst, pull: false }, { ...ppst, push: "1" },
        { ...ppst, coefficient: 1 }, { ...ppst, lower: 0 }, { ...ppst, upper: 1 },
        { ...diffusion, pull: 0 }, { ...diffusion, push: 3 }, { ...diffusion, coefficient: -1 },
        { ...diffusion, lower: -1 }, { ...diffusion, upper: 2 }, { ...diffusion, upper: 1 },
        { ...diffusion, upper: Infinity }, { ...diffusion, lower: null }, { ...diffusion, coefficient: NaN }]) {
        await assert.rejects(create(module, { ...base, shifting }), RangeError);
    }
}

// A whole number of laps must not round away the acceleration or XSPH
// displacement, even when the correction is smaller than one velocity ULP.
{
    const periodic = { min: zero, max: [8, 1, 1], axes: [true, false, false] };
    const single = await createFluid(module, { ...base, gravity: [1, 0, 0], periodic });
    single.addParticle([0.25, 0, 0], [2 ** 53, 0, 0]);
    single.step(1, "symplectic");
    near(single.particle(0).position[0], 0.75);
    const pair = await createFluid(module, { ...base, periodic, xsph: 0.5 });
    pair.addParticle(zero, [2 ** 53, 0, 0]);
    pair.addParticle([0, 1, 0], [2 ** 53 + 2, 0, 0]);
    pair.step(1, "euler");
    near(pair.particle(0).position[0], 0.25 / Math.PI);
    near(pair.particle(1).position[0], 2 - 0.25 / Math.PI);
}
