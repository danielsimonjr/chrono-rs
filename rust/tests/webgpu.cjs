// Compare the optional GPU backend with Rust/Wasm on a secure local origin.
// CHROMIUM_PATH and a directory containing the packaged demo are optional.
const { chromium } = require("playwright");
const path = require("node:path");
const assert = require("node:assert/strict");
(async () => {
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--enable-unsafe-webgpu", "--enable-unsafe-swiftshader", "--use-angle=swiftshader"],
    });
    try {
        const page = await browser.newPage();
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        page.on("console", m => { if (m.type() === "error") errors.push(m.text()); });
        await page.route("http://localhost/**", route => {
            const file = path.basename(new URL(route.request().url()).pathname);
            if (!file) return route.fulfill({body:"DEM test",contentType:"text/html"});
            return route.fulfill({path:path.join(process.argv[2] || "dist", file),
                contentType: file.endsWith(".wasm") ? "application/wasm" : "text/javascript"});
        });
        await page.goto("http://localhost/");
        const result = await page.evaluate(async () => {
            const { createDem } = await import("./chrono.mjs");
            const adapter = await navigator.gpu.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const options = {
                radius: 0.125, mass: 0.5, stiffness: 2000, damping: 7,
                min: [-2, -2, 0], max: [2, 2, 3],
                particles: Array.from({length: 81}, (_, i) => ({
                    position: [(i % 9 - 4) * 0.24, (Math.floor(i/9) - 4) * 0.25, 0.12],
                    velocity: [i % 2 ? 0.1 : -0.1, 0, 0],
                })),
            };
            const cpu = await createDem(source, options);
            const gpu = await createDem(source, {...options, backend: "webgpu", device});
            let maxError = 0;
            for (const n of [1, 8, 15]) {
                await Promise.all([cpu.step(0.0005, n), gpu.step(0.0005, n)]);
                const expected = cpu.snapshot();
                gpu.snapshot().forEach((v,i) => { maxError = Math.max(maxError, Math.abs(v - expected[i])); });
            }
            const time=gpu.time;
            const failed = await gpu.step(1e-80).then(() => false, () => true);
            if (!failed || time !== gpu.time) throw new Error("Failed batch advanced time");
            cpu.dispose();
            gpu.dispose();

            const sliding = coefficient => ({ coefficient, stiffness: 1200, damping: 16 });
            async function frictionStep(name, particles, contact, verify) {
                const settings = {
                    ...options, particles, gravity: [0, 0, 0], ...contact,
                };
                const wasm = await createDem(source, settings);
                const webgpu = await createDem(source, {...settings, backend: "webgpu", device});
                try {
                    for (const sim of [wasm, webgpu]) {
                        particles.forEach((p, i) => {
                            const spin = sim.angularVelocity(i);
                            const initial = p.angularVelocity ?? [0, 0, 0];
                            if (spin.length !== 3 || initial.some((v, j) => spin[j] !== v)) {
                                throw new Error(`${name}: incorrect initial spin on ${sim.backend}`);
                            }
                        });
                    }
                    await Promise.all([wasm.step(0.001), webgpu.step(0.001)]);
                    let error = 0;
                    function compare(field, actual, expected, length) {
                        if (actual.length !== length || expected.length !== length) {
                            throw new Error(`${name}: incorrect ${field} length`);
                        }
                        for (let i = 0; i < length; i++) {
                            const delta = Math.abs(actual[i] - expected[i]);
                            if (!(delta < 1e-5)) {
                                throw new Error(`${name}: ${field}[${i}] GPU ${actual[i]} vs Wasm ${expected[i]}`);
                            }
                            error = Math.max(error, delta);
                        }
                    }
                    compare("snapshot", webgpu.snapshot(), wasm.snapshot(), 6 * particles.length);
                    particles.forEach((_, i) => {
                        compare(`spin ${i}`, webgpu.angularVelocity(i), wasm.angularVelocity(i), 3);
                    });
                    // A missing friction implementation on both backends must also fail.
                    for (const sim of [wasm, webgpu]) {
                        if (!verify(sim)) throw new Error(`${name}: incorrect impulse on ${sim.backend}`);
                    }
                    return error;
                } finally {
                    wasm.dispose();
                    webgpu.dispose();
                }
            }

            // Spin alone drives the tangential impulse between the two spheres.
            const pairError = await frictionStep("pair", [
                { position: [-0.109375, 0, 1], angularVelocity: [0, 0, 2] },
                { position: [0.109375, 0, 1] },
            ], { friction: sliding(0.5) }, sim => {
                const a = sim.particle(0).velocity, b = sim.particle(1).velocity;
                return a[1] < 0 && b[1] > 0 && Math.abs(a[1] + b[1]) < 1e-6
                    && sim.angularVelocity(0)[2] < 2 && sim.angularVelocity(1)[2] < 0;
            });
            // Sliding at the lower Z wall reaches the Coulomb cap and spins up the sphere.
            const wallError = await frictionStep("wall", [
                { position: [0, 0, 0.09375], velocity: [1, 0, 0], angularVelocity: [0, 2, 0] },
            ], { friction: sliding(0.02) }, sim => {
                const [vx, , vz] = sim.particle(0).velocity;
                return vx < 1 && vz > 0 && Math.abs(1 - vx - 0.02 * vz) < 1e-6
                    && sim.angularVelocity(0)[1] > 2;
            });

            // Equal overlaps give the same normal load, but the rolling arms
            // are half the center distance for the pair and the wall gap below.
            const pairArm = 0.109375, wallArm = 0.09375;
            const rollers = [
                { position: [-pairArm, 0, 1], angularVelocity: [3, 0, 2] },
                { position: [pairArm, 0, 1], angularVelocity: [0, 0, 1] },
                { position: [1, 0, wallArm], angularVelocity: [0, 2, 3] },
                // The tangential speed is below 1e-4 m/s despite the axial spin.
                { position: [-1, 0, wallArm], angularVelocity: [0, 1 / 1024, 3] },
            ];
            const rollingResistance = { pair: 0.04, wall: 0.07 };
            const inertia = 0.4 * options.mass * options.radius ** 2;
            const overlap = options.radius - wallArm;
            const normalImpulse = 0.001 * options.stiffness * overlap * Math.sqrt(overlap / options.radius);
            let rollingError = 0;
            for (const contact of [{}, { rollingResistance }, { rollingResistance, friction: sliding(0.5) }]) {
                const name = !contact.rollingResistance ? "default rolling" :
                    contact.friction ? "rolling and sliding" : "rolling only";
                const error = await frictionStep(name, rollers, contact, sim => {
                    const pairLoss = (contact.rollingResistance?.pair ?? 0) * normalImpulse * pairArm / inertia;
                    const wallLoss = (contact.rollingResistance?.wall ?? 0) * normalImpulse * wallArm / inertia;
                    // Sliding torque follows the measured tangential impulse.
                    // Rolling torque is opposite on the two spheres and leaves axial spin alone.
                    const pairSlip = sim.particle(0).velocity[1] * options.mass * pairArm / inertia;
                    const wallSlip = -sim.particle(2).velocity[0] * options.mass * wallArm / inertia;
                    const slowSlip = -sim.particle(3).velocity[0] * options.mass * wallArm / inertia;
                    const [a, b, floor, slow] = rollers.map((_, i) => sim.angularVelocity(i));
                    const near = (v, expected) => Math.abs(v - expected) < 1e-5;
                    return (contact.friction ? pairSlip < 0 && wallSlip < 0 : pairSlip === 0 && wallSlip === 0)
                        && near(a[2], 2 + pairSlip - pairLoss) && near(b[2], 1 + pairSlip + pairLoss)
                        && near(floor[1], 2 + wallSlip - wallLoss) && near(slow[1], 1 / 1024 + slowSlip)
                        && near(a[0], 3) && near(floor[2], 3) && near(slow[2], 3);
                });
                rollingError = Math.max(rollingError, error);
            }

            // Both ratios are large enough to make the net normal loads tensile.
            // The original Hertz load must still set the sliding and rolling torques.
            const gravity = [3, -4, -12], cohesionRatio = 6, adhesionRatio = 8;
            const attraction = { gravity, cohesionRatio, adhesionRatio };
            const weight = options.mass * 13;
            const mu = 0.01;
            const attractionError = await frictionStep("cohesion and adhesion", [
                rollers[0], rollers[1], { ...rollers[2], velocity: [1, 0, 0] },
                { position: [1, 0, options.max[2] - wallArm] },
                // Tangency to another particle and the floor carries no load.
                { position: [-1 - options.radius, 0, options.radius] },
                { position: [-1 + options.radius, 0, options.radius] },
            ], { ...attraction, friction: sliding(mu), rollingResistance }, sim => {
                const [a, b, floor, ceiling, left, right] = Array.from({length: 6}, (_, i) => sim.particle(i).velocity);
                const [gx, gy, gz] = gravity.map(g => 0.001 * g);
                const pair = (normalImpulse - 0.001 * weight * cohesionRatio) / options.mass;
                const wall = (normalImpulse - 0.001 * weight * adhesionRatio) / options.mass;
                const slip = mu * normalImpulse / options.mass;
                const pairTorque = normalImpulse * pairArm / inertia;
                const wallTorque = normalImpulse * wallArm / inertia;
                const near = (v, expected) => Math.abs(v - expected) < 1e-6;
                return near(a[0], gx - pair) && near(b[0], gx + pair)
                    && near(a[1], gy - slip) && near(b[1], gy + slip)
                    && near(floor[2], gz + wall) && near(ceiling[2], gz - wall)
                    && near(floor[0], 1 + gx - slip)
                    && near(sim.angularVelocity(0)[2], 2 - (mu + rollingResistance.pair) * pairTorque)
                    && near(sim.angularVelocity(1)[2], 1 + (rollingResistance.pair - mu) * pairTorque)
                    && near(sim.angularVelocity(2)[1], 2 + (mu - rollingResistance.wall) * wallTorque)
                    && [left, right].every(v => near(v[0], gx) && near(v[1], gy) && near(v[2], gz));
            });

            // Reject ratios beyond float32 even at zero gravity, and separately
            // reject a representable ratio whose resulting force overflows.
            for (const invalid of [
                { cohesionRatio: -1 }, { adhesionRatio: NaN },
                { gravity: [0, 0, 0], cohesionRatio: 1e40 }, { gravity, adhesionRatio: 1e38 },
            ]) {
                const rejected = await createDem(source, { ...options, particles: [rollers[0]],
                    ...invalid, backend: "webgpu", device }).then(sim => {
                    sim.dispose();
                    return false;
                }, error => error instanceof RangeError);
                if (!rejected) throw new Error("Invalid DEM attraction parameters accepted");
            }

            // Two isolated persistent contacts, both below the Coulomb cap.
            // The pair slips along Y and the floor contact slips along X.
            const historyOptions = {
                ...options, gravity: [0, 0, 0],
                particles: [
                    { position: [-0.109375, 0, 1], angularVelocity: [0, 0, 2] },
                    { position: [0.109375, 0, 1] },
                    { position: [1, 0, 0.09375], velocity: [0.25, 0, 0] },
                ],
                friction: { coefficient: 0.6, stiffness: 1200, damping: 2, mode: "single" },
            };
            const multiOptions = {
                ...historyOptions, friction: {...historyOptions.friction, mode: "multi"},
            };
            const single = await createDem(source, historyOptions);
            const reference = await createDem(source, multiOptions);
            const multi = await createDem(source, {...multiOptions, backend: "webgpu", device});
            function state(sim) {
                const values = Array.from(sim.snapshot());
                const count = values.length / 6;
                for (let i = 0; i < count; i++) values.push(...sim.angularVelocity(i));
                return values;
            }
            let historyError = 0;
            try {
                for (const n of [1, 3, 4, 2]) {
                    await Promise.all([single, reference, multi].map(sim => sim.step(0.0005, n)));
                    const actual = state(multi), expected = state(reference);
                    if (actual.length !== 27 || expected.length !== 27) throw new Error("Missing DEM state");
                    expected.forEach((v, i) => {
                        const delta = Math.abs(v - actual[i]);
                        if (!(delta < 1e-5)) {
                            throw new Error(`Multi-step batch ${n}, component ${i}: GPU ${actual[i]} vs Wasm ${v}`);
                        }
                        historyError = Math.max(historyError, delta);
                    });
                    if (n === 3) {
                        // Force a later dispatch to overflow after updating the trial history.
                        // Subsequent good batches must still match the uninterrupted reference.
                        const before = multi.time;
                        const rejected = await multi.step(1e12, 2).then(() => false, () => true);
                        const after = state(multi);
                        if (!rejected || multi.time !== before || actual.some((v, i) => v !== after[i])) {
                            throw new Error("Failed multi-step batch changed the committed state");
                        }
                    }
                }
                for (const sim of [reference, multi]) {
                    for (const [id, axis] of [[0, 2], [2, 1]]) {
                        const spinChange = sim.angularVelocity(id)[axis] - single.angularVelocity(id)[axis];
                        if (!(Math.abs(spinChange) > 1e-3)) {
                            throw new Error(`${sim.backend}: friction history had no effect on particle ${id}`);
                        }
                    }
                }
            } finally {
                single.dispose();
                reference.dispose();
                multi.dispose();
            }

            // Material contact derives normal and tangential coefficients from
            // the two surfaces. No explicit spring or damping settings apply.
            const material = { young: 2e5, poisson: 0.25, restitution: 0.8 };
            const wallMaterial = { young: 8e5, poisson: 0.3, restitution: 0.6 };
            const materialOptions = {
                material, radius: options.radius, mass: options.mass,
                min: options.min, max: options.max, gravity: [0, 0, 0],
            };
            async function materialRun(contact, dt, batches, tolerance, verify) {
                const settings = {...materialOptions, ...contact};
                const wasm = await createDem(source, settings);
                const webgpu = await createDem(source, {...settings, backend: "webgpu", device});
                let error = 0;
                try {
                    for (const n of batches) {
                        await Promise.all([wasm.step(dt, n), webgpu.step(dt, n)]);
                        const actual = state(webgpu), expected = state(wasm);
                        if (actual.length !== 9 * contact.particles.length || expected.length !== actual.length) {
                            throw new Error("Missing material DEM state");
                        }
                        expected.forEach((v, i) => {
                            const delta = Math.abs(v - actual[i]);
                            if (!(delta < tolerance)) {
                                throw new Error(`Material batch ${n}, component ${i}: GPU ${actual[i]} vs Wasm ${v}`);
                            }
                            error = Math.max(error, delta);
                        });
                        for (const sim of [wasm, webgpu]) verify(sim, n);
                    }
                    return error;
                } finally {
                    wasm.dispose();
                    webgpu.dispose();
                }
            }
            // Initial normal speeds are zero, so each first impulse is purely Hertzian.
            const materialDt = 0.0001;
            const compliance = m => (1 - m.poisson ** 2) / m.young;
            const hertz = (other, radius) => 4 / 3 * Math.sqrt(radius * overlap) * overlap /
                (compliance(material) + compliance(other));
            const materialError = await materialRun({
                particles: historyOptions.particles, wallMaterial, friction: { coefficient: 0.6 },
            }, materialDt, [1, 3, 5], 1e-4, (sim, n) => {
                if (n === 1) {
                    const force = speed => speed * options.mass / materialDt;
                    const pair = hertz(material, options.radius / 2);
                    const wall = hertz(wallMaterial, options.radius);
                    if (Math.abs(force(-sim.particle(0).velocity[0]) / pair - 1) > 1e-5 ||
                        Math.abs(force(sim.particle(2).velocity[2]) / wall - 1) > 1e-5) {
                        throw new Error(`Incorrect Hertz contact force on ${sim.backend}`);
                    }
                }
                if (!(sim.angularVelocity(0)[2] < 2 && sim.angularVelocity(1)[2] < 0 &&
                    sim.angularVelocity(2)[1] > 0)) {
                    throw new Error(`Missing material shear torque on ${sim.backend}`);
                }
            });

            // Keep both overlaps through multiple batches to exercise the
            // material model's persistent springs with attraction enabled.
            const adhesiveMaterialError = await materialRun({
                particles: historyOptions.particles, wallMaterial, friction: { coefficient: 0.6 }, ...attraction,
            }, materialDt, [1, 3, 5], 1e-4, (sim, n) => {
                if (n !== 1) return;
                const pair = hertz(material, options.radius / 2) - weight * cohesionRatio;
                const wall = hertz(wallMaterial, options.radius) - weight * adhesionRatio;
                const vx = sim.particle(0).velocity[0], vz = sim.particle(2).velocity[2];
                if (!(Math.abs(vx - materialDt * (gravity[0] - pair / options.mass)) < 1e-6 &&
                    Math.abs(vz - materialDt * (gravity[2] + wall / options.mass)) < 1e-6)) {
                    throw new Error(`Incorrect material attraction on ${sim.backend}`);
                }
            });

            // Both contacts begin at tangency, closing at 1 m/s. In the absence
            // of gravity or friction, the outgoing speeds should approach e.
            const reboundError = await materialRun({
                particles: [
                    { position: [-0.125, 0, 1], velocity: [0.5, 0, 0] },
                    { position: [0.125, 0, 1], velocity: [-0.5, 0, 0] },
                    { position: [1, 0, 0.125], velocity: [0, 0, -1] },
                ],
            }, 0.00025, [256], 5e-4, sim => {
                const [a, b, floor] = [0, 1, 2].map(i => sim.particle(i));
                const pairSpeed = b.velocity[0] - a.velocity[0];
                if (b.position[0] - a.position[0] <= 2 * options.radius || floor.position[2] <= options.radius ||
                    Math.abs(pairSpeed - material.restitution) > 0.01 ||
                    Math.abs(floor.velocity[2] - material.restitution) > 0.01) {
                    throw new Error(`Unexpected rebound on ${sim.backend}: pair ${pairSpeed}, wall ${floor.velocity[2]}`);
                }
            });
            device.destroy();
            return { maxError, pairError, wallError, rollingError, attractionError, historyError,
                materialError, adhesiveMaterialError, reboundError, fallback: adapter.info.isFallbackAdapter };
        });
        console.log(result);
        assert.ok(result.maxError < 0.0001);
        assert.deepEqual(errors, []);
    } finally {
        await browser.close();
    }
})();
