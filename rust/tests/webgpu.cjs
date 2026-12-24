// Compare the optional GPU backend with Rust/Wasm on a secure local origin.
// The first argument is the directory of the packaged demo, by default dist.
const withPage = require("./webgpu-page.cjs");
const assert = require("node:assert/strict");
(async () => {
    await withPage(process.argv[2] || "dist", async page => {
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        page.on("console", m => { if (m.type() === "error") errors.push(m.text()); });
        const result = await page.evaluate(async () => {
            const { createDem, createRectangularBatch } = await import("./chrono.mjs");
            const adapter = await navigator.gpu.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            // Check the packaged lazy matrix module independently of the particle
            // kernels. Small dyadic inputs give exact products even with fused
            // operations, and 67 records exercise a partial second workgroup.
            const matrices = await createRectangularBatch(source, { precision: "f32" });
            const shaders = await createRectangularBatch(null, { backend: "webgpu", device });
            const packed = (width, stride) => Float32Array.from(
                { length: 67 * width }, (_, i) => ((i * stride) % 23 - 11) / 8);
            const a = packed(6, 5), b = packed(6, 7), s = packed(6, 3), v = packed(2, 13);
            for (const [method, left, right] of [
                ["multiplyVector", a, v], ["symmetricMultiply", s, a],
                ["transposeProduct", a, b], ["conjugate", a, s],
            ]) {
                const expected = await matrices[method](left, right);
                const actual = await shaders[method](left, right);
                if (actual.length !== expected.length || actual.some((x, i) => x !== expected[i])) {
                    throw new Error("WebGPU matrix mismatch in " + method);
                }
            }
            matrices.dispose();
            shaders.dispose(); // later particle checks reuse this device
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
            for (const sim of [cpu, gpu]) {
                if (sim.integrator !== "centeredDifference" || sim.isFixed(0) !== false) {
                    throw new Error(`${sim.backend}: unexpected DEM defaults`);
                }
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
            // computeRollingAngAcc of ChDemHelpers.cuh gives no resistance in the
            // frictionless mode. A friction law without tangential stiffness and
            // damping has rolling resistance and no sliding force.
            const rolling = { rollingResistance, friction: { coefficient: 0.5, stiffness: 0, damping: 0 } };
            for (const [name, contact] of [["default rolling", {}], ["frictionless rolling", { rollingResistance }],
                ["rolling only", rolling], ["rolling and sliding", { rollingResistance, friction: sliding(0.5) }]]) {
                const error = await frictionStep(name, rollers, contact, sim => {
                    const active = contact.friction ? rollingResistance : { pair: 0, wall: 0 };
                    const slides = contact.friction?.stiffness > 0;
                    const pairLoss = active.pair * normalImpulse * pairArm / inertia;
                    const wallLoss = active.wall * normalImpulse * wallArm / inertia;
                    // Sliding torque follows the measured tangential impulse.
                    // Rolling torque is opposite on the two spheres and leaves axial spin alone.
                    const pairSlip = sim.particle(0).velocity[1] * options.mass * pairArm / inertia;
                    const wallSlip = -sim.particle(2).velocity[0] * options.mass * wallArm / inertia;
                    const slowSlip = -sim.particle(3).velocity[0] * options.mass * wallArm / inertia;
                    const [a, b, floor, slow] = rollers.map((_, i) => sim.angularVelocity(i));
                    const near = (v, expected) => Math.abs(v - expected) < 1e-5;
                    return (slides ? pairSlip < 0 && wallSlip < 0 : pairSlip === 0 && wallSlip === 0)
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
            function checkValues(name, actual, expected, tolerance = 1e-5) {
                if (actual.length !== expected.length) throw new Error(`${name}: incorrect length`);
                expected.forEach((value, i) => {
                    if (!(Math.abs(actual[i] - value) <= tolerance)) {
                        throw new Error(`${name}[${i}]: ${actual[i]} vs ${value}`);
                    }
                });
            }
            function checkWalls(sim, expected) {
                const forces = sim.wallForces();
                if (!(forces instanceof Float64Array)) throw new Error("Expected Float64Array wall forces");
                checkValues(`${sim.backend} ${sim.integrator} walls`, forces, expected);
            }
            const zeroWalls = new Float64Array(18);
            const dt = 1 / 128;
            // The initial 1/32 m floor overlap produces 32 N and a capped 2 N
            // shear. The resulting accelerations are (-4,0,64) and (0,60,0).
            // At 5 m/s the sphere clears the wall in one step for every scheme.
            const impact = {
                ...options, stiffness: 2048, damping: 0, gravity: [0, 0, 0],
                friction: { coefficient: 1/16, stiffness: 128, damping: 32 },
                particles: [{ position: [0, 0, wallArm], velocity: [1, 0, 5] }],
            };
            const loadedWalls = zeroWalls.slice();
            loadedWalls.set([2, 0, -32], 12);
            // ChDemSMC.cuh integrateSpheres and integrateChung_vel/pos.
            for (const [integrator, beta, gamma] of [
                ["centeredDifference", 1, 1], ["forwardEuler", 0, 1],
                ["extendedTaylor", 0.5, 1], ["chung", 28/27, 1.5],
            ]) {
                const settings = { ...impact, integrator };
                const wasm = await createDem(source, settings);
                const webgpu = await createDem(source, { ...settings, backend: "webgpu", device });
                try {
                    const first = [dt - 4 * beta * dt**2, 0, wallArm + 5 * dt + 64 * beta * dt**2,
                        1 - 4 * gamma * dt, 0, 5 + 64 * gamma * dt, 0, 60 * gamma * dt, 0];
                    for (const sim of [wasm, webgpu]) {
                        if (sim.integrator !== integrator) throw new Error(`Ignored ${integrator}`);
                        checkWalls(sim, zeroWalls);
                        await sim.step(dt);
                        checkValues(`${sim.backend} ${integrator} initial acceleration`, state(sim), first);
                        checkWalls(sim, loadedWalls);
                    }
                    if (integrator === "chung") {
                        // The first trial dispatch clears the contact, the next
                        // overflows. A retry still needs both old accelerations.
                        const before = state(webgpu);
                        const rejected = await webgpu.step(1e12, 2).then(() => false, () => true);
                        if (!rejected || webgpu.time !== dt) throw new Error("Chung rollback failed");
                        checkValues("Chung rollback", state(webgpu), before, 0);
                        checkWalls(webgpu, loadedWalls);
                    }
                    await Promise.all([wasm.step(dt), webgpu.step(dt)]);
                    // The second step sees zero acceleration. Only Chung uses
                    // the old acceleration for the position and velocity updates.
                    const history = integrator === "chung" ? 0.5 - beta : 0;
                    const second = [first[0] + first[3] * dt - 4 * history * dt**2, 0,
                        first[2] + first[5] * dt + 64 * history * dt**2,
                        1 - 4 * dt, 0, 5 + 64 * dt, 0, 60 * dt, 0];
                    for (const sim of [wasm, webgpu]) {
                        checkValues(`${sim.backend} ${integrator} separation`, state(sim), second);
                        checkWalls(sim, zeroWalls);
                    }
                    checkValues(integrator, state(webgpu), state(wasm));
                } finally {
                    wasm.dispose();
                    webgpu.dispose();
                }
            }

            // A two-dispatch batch starts with a load and ends without one.
            const batch = await createDem(source, { ...impact, backend: "webgpu", device });
            try {
                await batch.step(dt, 2);
                checkWalls(batch, zeroWalls);
            } finally {
                batch.dispose();
            }

            // 129 sliding, fixed floor particles span three 64-thread groups.
            // Add one isolated fixed contact on each of the other five walls.
            const fixed = Array.from({ length: 129 }, (_, i) => ({
                fixed: true, position: [i % 13 - 6, Math.floor(i / 13) - 5, wallArm],
                velocity: [1, 0, 0], angularVelocity: [0, 2, 0],
            }));
            const edge = 8 - wallArm;
            for (const position of [[-edge, 0, 4], [edge, 0, 4], [0, -edge, 4],
                                    [0, edge, 4], [0, 0, edge]]) {
                fixed.push({ position, fixed: true });
            }
            // Fixed state is retained at the supplied precision, even on the f32 backend.
            fixed.push({ position: [1.1, -2.2, 3.3], velocity: [0.2, 0.3, 0.4],
                angularVelocity: [1.2, 1.3, 1.4], fixed: true });
            fixed.push({ position: [0, 0, 3], fixed: true, angularVelocity: [0, 0, 2] });
            const mobile = fixed.length;
            const fixedSettings = {
                ...impact, min: [-8, -8, 0], max: [8, 8, 8],
                particles: [...fixed, { position: [2 * pairArm, 0, 3] }],
            };
            const combined = [-32, 0, 0, 32, 0, 0, 0, -32, 0, 0, 32, 0,
                129 * 2, 0, -129 * 32, 0, 0, 32];
            for (const backend of ["wasm", "webgpu"]) {
                const sim = await createDem(source, { ...fixedSettings, backend, device });
                try {
                    checkWalls(sim, zeroWalls);
                    await sim.step(dt);
                    // The fixed neighbor supplies both repulsion and spin-induced shear.
                    const [vx, vy] = sim.particle(mobile).velocity;
                    if (sim.isFixed(mobile) !== false || Math.abs(vx - 64 * dt) > 1e-6 ||
                        !(vy > 0 && sim.angularVelocity(mobile)[2] < 0)) {
                        throw new Error(`${backend}: missing fixed particle impulse`);
                    }
                    checkWalls(sim, combined);
                    await sim.step(dt, 3);
                    checkWalls(sim, combined);
                    fixed.forEach((p, i) => {
                        if (sim.isFixed(i) !== true) throw new Error(`${backend}: missing fixed flag`);
                        const current = sim.particle(i);
                        checkValues("fixed position", current.position, p.position, 0);
                        checkValues("fixed velocity", current.velocity, p.velocity ?? [0, 0, 0], 0);
                        checkValues("fixed spin", sim.angularVelocity(i), p.angularVelocity ?? [0, 0, 0], 0);
                    });
                } finally {
                    sim.dispose();
                }
            }
            // A fixed-fixed pair must bypass contact evaluation entirely.
            // Its tangential speed would overflow a float32 squared norm.
            const skipped = await createDem(source, { ...impact, backend: "webgpu", device,
                particles: [-1, 1].map(sign => ({ fixed: true, position: [sign * pairArm, 0, 1],
                    velocity: [0, sign * 2**70, 0] })) });
            try {
                const before = state(skipped);
                await skipped.step(dt);
                checkValues("fixed pair", state(skipped), before, 0);
                checkWalls(skipped, zeroWalls);
            } finally {
                skipped.dispose();
            }

            // The rotating plane has two stationary contacts at radii 0.5 and
            // 1 m. A third fixed grain touches only the inclined plane.
            const planeOptions = {
                ...impact,
                friction: { coefficient: 0.6, stiffness: 128, damping: 0, mode: "multi" },
                planes: [
                    { position: [0, 0, 1], normal: [0, 0, 2], velocity: [0, 0, 0.125], spin: 1 },
                    { position: [0, 1.75, 1.6328125], normal: [0, -3, 4] },
                ],
                particles: [
                    { position: [0.5, 0, 1 + wallArm], fixed: true },
                    { position: [1, 0, 1 + wallArm], fixed: true },
                    { position: [0, 1.75, 1.75], fixed: true },
                    // Crosses the ceiling on the deliberately oversized trial.
                    { position: [0, -1, 2], velocity: [0, 0, 1] },
                ],
            };
            const planeCpu = await createDem(source, planeOptions);
            const planeGpu = await createDem(source, { ...planeOptions, backend: "webgpu", device });
            function planeState(sim) {
                return [0, 1].flatMap(id => {
                    const p = sim.plane(id);
                    return [...p.position, ...p.normal, ...p.velocity, p.spin, ...p.force];
                });
            }
            try {
                for (const sim of [planeCpu, planeGpu]) {
                    if (sim.planeCount !== 2) throw new Error("Incorrect plane count");
                    for (const id of [-1, 2]) {
                        let rejected = false;
                        try { sim.plane(id); } catch (e) { rejected = e instanceof RangeError; }
                        if (!rejected) throw new Error("Invalid DEM plane index accepted");
                    }
                    for (const id of [0, 1]) checkValues("Initial plane reaction", sim.plane(id).force, [0, 0, 0], 0);
                }
                let steps = 0;
                for (const n of [1, 3, 2]) {
                    await Promise.all([planeCpu.step(dt, n), planeGpu.step(dt, n)]);
                    steps += n;
                    // Sample overlap before translating the plane for the last
                    // step. Uncapped spring extension integrates spin * radius.
                    const depth = options.radius - wallArm + (steps - 1) * dt * 0.125;
                    const scale = Math.sqrt(depth / options.radius);
                    const shear = scale * 128 * steps * dt * (0.5 + 1);
                    const normal = 2 * scale * 2048 * depth;
                    for (const sim of [planeCpu, planeGpu]) {
                        checkValues("Moving and inclined planes", planeState(sim), [
                            0, 0, 1 + steps * dt * 0.125, 0, 0, 1, 0, 0, 0.125, 1, 0, -shear, -normal,
                            0, 1.75, 1.6328125, 0, -0.6, 0.8, 0, 0, 0, 0, 0, 19.2, -25.6,
                        ], 2e-4);
                        checkWalls(sim, zeroWalls);
                    }
                    checkValues("Plane trajectories", state(planeGpu), state(planeCpu));
                    if (n === 3) {
                        // The next accepted batch must resume the plane's
                        // accumulated shear history after this failed trial.
                        const before = planeState(planeGpu);
                        const rejected = await planeGpu.step(1e12, 2).then(() => false, () => true);
                        if (!rejected || planeGpu.time !== steps * dt) throw new Error("Plane rollback failed");
                        checkValues("Plane rollback", planeState(planeGpu), before, 0);
                    }
                }
            } finally {
                planeCpu.dispose();
                planeGpu.dispose();
            }

            const fixedPlaneOptions = {
                ...options, backend: "webgpu", device, radius: 1,
                min: [-8, -8, -8], max: [8, 8, 8], gravity: [0, 0, -10],
            };
            // The initial coordinate rounds to 1 in f32. One increment
            // crosses the halfway mark to the next float, activating adhesion.
            const nearContact = {
                ...fixedPlaneOptions, adhesionRatio: 1,
                particles: [{ position: [2, 0, 0], fixed: true }],
                planes: [{ position: [1 + 4e-8, 0, 0], normal: [1, 0, 0], velocity: [4e-6, 0, 0] }],
            };
            const grouped = await createDem(source, nearContact);
            const split = await createDem(source, nearContact);
            try {
                await grouped.step(0.01, 2);
                await split.step(0.01);
                checkValues("Initial grazing contact", split.plane(0).force, [0, 0, 0], 0);
                await split.step(0.01);
                const a = grouped.plane(0), b = split.plane(0);
                checkValues("Grazing adhesion", a.force, [5, 0, 0]);
                checkValues("Batched plane reaction", a.force, b.force, 0);
                checkValues("Batched plane position", a.position, b.position, 1e-14);
            } finally {
                grouped.dispose();
                split.dispose();
            }

            // Coincident frictionless planes see exactly the same normal
            // speed. Large damping amplifies even a tiny spurious component
            // from projecting a rounded tangential spin velocity.
            const tilted = { position: [0, 0, 0], normal: [1, 2, 3] };
            const spinDamping = await createDem(source, {
                ...fixedPlaneOptions, damping: 10000,
                particles: [{ position: [1, 4, -2], fixed: true }],
                planes: [tilted, { ...tilted, spin: 1000 }],
            });
            try {
                await spinDamping.step(0.01);
                const stationary = spinDamping.plane(0).force;
                const depth = 1 - 3 / Math.sqrt(14);
                const factor = -options.stiffness * depth ** 1.5 / Math.sqrt(14);
                checkValues("Tilted normal load", stationary, tilted.normal.map(x => factor * x), 0.001);
                checkValues("Spin-independent damping", spinDamping.plane(1).force, stationary, 0);
            } finally {
                spinDamping.dispose();
            }

            // With slope 3, independently rounded normal components put
            // a point on the generator slightly below the surface in f32.
            for (const backend of ["wasm", "webgpu"]) {
                const tie = await createDem(source, {
                    ...impact, backend, device, particles: [{ position: [0.5, 0, 1.5], fixed: true }],
                    cones: [3, -3].map(slope => ({
                        tip: [0, 0, 1.5 - slope / 2], slope, hmin: 0, hmax: 3,
                    })),
                });
                try {
                    await tie.step(dt);
                    const f = impact.stiffness * impact.radius / Math.sqrt(10);
                    checkValues("Positive generator tie", tie.cone(0).force, [3 * f, 0, -f], 0.0001);
                    checkValues("Negative generator tie", tie.cone(1).force, [-3 * f, 0, -f], 0.0001);
                } finally {
                    tie.dispose();
                }
            }

            // Independent moving surfaces share the box and contact history
            // storage. Only the first fixed grain touches the plane and cylinder.
            const curvedOptions = {
                ...planeOptions, damping: 8,
                particles: [
                    { position: [1 - wallArm, 0, 1], fixed: true },
                    { position: [0, 0.75, 2], fixed: true },
                    { position: [0, -1.5, 2.75], velocity: [0, 0, 1] },
                ],
                planes: [{ position: [0, 0, 1 - wallArm], normal: [0, 0, 1], velocity: [0, 0, 0.125] }],
                cylinders: [{ center: [0, 0, 1], radius: 1, spin: 0.5, velocity: [-0.125, 0, 0.125] }],
                cones: [
                    { tip: [0, 0, 1.3203125], slope: 0.75, hmin: 1.5, hmax: 2.25, velocity: [0, 0, 0.125] },
                    // At t=0 the second grain is exactly on this excluded limit.
                    { tip: [0, 0, 2.6796875], slope: -0.75, hmin: 2, hmax: 2.5,
                        velocity: [0, 0, -0.125], outward: true },
                ],
            };
            const curvedCpu = await createDem(source, curvedOptions);
            const curvedGpu = await createDem(source, { ...curvedOptions, backend: "webgpu", device });
            function curvedState(sim) {
                const p = sim.plane(0), c = sim.cylinder(0);
                const cones = [0, 1].flatMap(id => {
                    const k = sim.cone(id);
                    return [...k.tip, k.hmin, k.hmax, ...k.force];
                });
                return [...p.position, ...p.force, ...c.center, ...c.force, ...cones];
            }
            try {
                for (const sim of [curvedCpu, curvedGpu]) {
                    if (sim.planeCount !== 1 || sim.cylinderCount !== 1 || sim.coneCount !== 2) {
                        throw new Error("Incorrect mixed boundary counts");
                    }
                }
                let steps = 0;
                for (const n of [1, 2, 4]) {
                    await Promise.all([curvedCpu.step(dt, n), curvedGpu.step(dt, n)]);
                    steps += n;
                    const travel = steps * dt * 0.125, previous = (steps - 1) * dt * 0.125;
                    const load = (depth, approach) => (2048 * depth + 8 * options.mass * approach)
                        * Math.sqrt(depth / options.radius);
                    const depth = overlap + previous;
                    const radialLoad = load(depth, 0.125);
                    // Surface speed at radius 1 is 0.5 along Y, plus axial
                    // translation. Neither component reaches the Coulomb cap.
                    const spring = 128 * steps * dt * Math.sqrt(depth / options.radius);
                    // Both cones approach at 0.1 m/s along their normals.
                    // Outward reverses only the spring, so the damping
                    // subtracts from the second reaction's magnitude.
                    const coneLoad = load(overlap + 0.8 * previous, 0.1);
                    const otherLoad = steps === 1 ? 0 : load(overlap + 0.8 * previous, -0.1);
                    const expected = [
                        0, 0, 1 - wallArm + travel, 0, 0, -radialLoad,
                        -travel, 0, 1 + travel, radialLoad, -0.5 * spring, -0.125 * spring,
                        0, 0, 1.3203125 + travel, 1.5 + travel, 2.25 + travel, 0, 0.6 * coneLoad, -0.8 * coneLoad,
                        0, 0, 2.6796875 - travel, 2 - travel, 2.5 - travel, 0, -0.6 * otherLoad, -0.8 * otherLoad,
                    ];
                    for (const sim of [curvedCpu, curvedGpu]) {
                        checkValues("Combined translating surfaces", curvedState(sim), expected, 0.0005);
                        checkWalls(sim, zeroWalls);
                    }
                    checkValues("Curved surface trajectories", state(curvedGpu), state(curvedCpu));
                    if (n === 2) {
                        const before = curvedState(curvedGpu);
                        const rejected = await curvedGpu.step(1e12, 2).then(() => false, () => true);
                        if (!rejected || curvedGpu.time !== steps * dt) throw new Error("Curved surface rollback failed");
                        checkValues("Curved surface rollback", curvedState(curvedGpu), before, 0);
                    }
                }
            } finally {
                curvedCpu.dispose();
                curvedGpu.dispose();
            }

            // The exterior grain receives a 0.5 N shear at a negative X
            // lever, opposed by rolling resistance from the rotating wall.
            // The second grain lies exactly on the smaller cylinder's axis.
            const exterior = {
                ...impact, friction: curvedOptions.friction, rollingResistance: { wall: 1 / 32 },
                particles: [{ position: [1 + wallArm, 0, 1] }, { position: [0, 0, 2] }],
                cylinders: [
                    { center: [0, 0, 0], radius: 1, outward: true, spin: 1 },
                    { center: [0, 0, 0], radius: wallArm },
                ],
            };
            for (const backend of ["wasm", "webgpu"]) {
                const sim = await createDem(source, { ...exterior, backend, device });
                try {
                    await sim.step(dt);
                    checkValues("Exterior reaction", sim.cylinder(0).force, [-32, -0.5, 0]);
                    checkValues("Axial fallback reaction", sim.cylinder(1).force, [32, 0, 0]);
                    checkValues("Exterior velocity", sim.particle(0).velocity, [64 * dt, dt, 0]);
                    const torque = wallArm * (32 / 32 - 0.5);
                    checkValues("Cylinder spin and rolling", sim.angularVelocity(0), [0, 0, torque * dt / inertia]);
                } finally {
                    sim.dispose();
                }
            }

            // Three contacts, one per workgroup. Gravity stops the sphere's
            // initial upward motion before contact is evaluated. The three
            // grains share its X velocity, so only sphere spin drives shear.
            const sphereGrains = Array.from({ length: 129 }, (_, i) => ({
                fixed: true, position: [(i % 13 - 6) / 4, (Math.floor(i / 13) - 5) / 4, 2.5],
            }));
            const distance = 7 / 16;
            for (const [id, x, y] of [[0, distance, 0], [64, 0, distance], [128, -distance, 0]]) {
                sphereGrains[id] = { fixed: true, position: [0.5 + x, y, 1], velocity: [0.125, 0, 0] };
            }
            // The isolated free grain overflows against the box in the failed trial.
            sphereGrains.push({ position: [0, 0, 2] });
            const sphereSettings = {
                ...curvedOptions, gravity: [0, 0, -8], particles: sphereGrains,
                rollingResistance: { pair: 1 / 256, wall: 1 / 1024 },
                cylinders: [{ center: [0, 0, 0], radius: 1, spin: 0.5 }],
                cones: [{ tip: [0, 0, 0.25], slope: 0.75, hmin: 0.8, hmax: 1.2 }],
                spheres: [{
                    center: [0.5 - dt * 0.125, 0, 1], radius: 0.375, mass: 4,
                    velocity: [0.125, 0, 8 * dt], angularVelocity: [0, 0, 1],
                }],
            };
            function sphereState(sim) {
                const {center, velocity, angularVelocity, force, torque} = sim.sphere(0);
                return [...center, ...velocity, ...angularVelocity, ...force, ...torque,
                    ...sim.plane(0).force, ...sim.cylinder(0).force, ...sim.cone(0).force];
            }
            const sphereCpu = await createDem(source, sphereSettings);
            const sphereBatch = await createDem(source, { ...sphereSettings, backend: "webgpu", device });
            const sphereSingles = await createDem(source, { ...sphereSettings, backend: "webgpu", device });
            try {
                const sims = [sphereCpu, sphereBatch, sphereSingles];
                const grainArm = distance / 4, boundaryArm = 3 * distance / 4;
                const tangent = 0.5 * 128 * dt * boundaryArm;
                const moment = -3 * (boundaryArm * tangent + grainArm * 64 / 1024);
                for (const sim of sims) {
                    if (sim.sphereCount !== 1) throw new Error("Missing moving sphere");
                    checkValues("Initial sphere load", sphereState(sim).slice(9, 15), [0, 0, 0, 0, 0, 0], 0);
                    await sim.step(dt);
                    checkValues("First sphere advance", sphereState(sim).slice(0, 15), [
                        0.5, 0, 1, 0.125, 0, 0, 0, 0, 1, tangent, -64, 0, 0, 0, moment,
                    ]);
                    await sim.step(dt);
                    const vx = 0.125 + dt * tangent / 4, vy = -dt * 64 / 4, vz = -8 * dt;
                    checkValues("Lagged sphere load", sphereState(sim).slice(0, 9), [
                        0.5 + dt * vx, dt * vy, 1 + dt * vz, vx, vy, vz,
                        0, 0, 1 + dt * moment / (0.4 * 4 * 0.375 ** 2),
                    ]);
                }
                for (const n of [3, 4]) {
                    await Promise.all([sphereCpu.step(dt, n), sphereBatch.step(dt, n)]);
                    for (let i = 0; i < n; i++) await sphereSingles.step(dt);
                    checkValues("Sphere parity", sphereState(sphereBatch), sphereState(sphereCpu), 0.001);
                    checkValues("Sphere grouping", sphereState(sphereBatch), sphereState(sphereSingles), 1e-5);
                    if (n === 3) {
                        const before = sphereState(sphereBatch), time = sphereBatch.time;
                        const rejected = await sphereBatch.step(1e12, 2).then(() => false, () => true);
                        if (!rejected || sphereBatch.time !== time) throw new Error("Sphere rollback failed");
                        checkValues("Restored sphere motion and loads", sphereState(sphereBatch), before, 0);
                    }
                }
            } finally {
                sphereCpu.dispose();
                sphereBatch.dispose();
                sphereSingles.dispose();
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
            // A prescribed sphere still contributes its finite mass to the
            // material damper. Outward reverses only the elastic load. The
            // second, concentric contact uses the fallback +X normal.
            const fixedSpheres = [
                { center: [-1, 0, 1], radius: 0.375, mass: 1.5, fixed: true,
                    velocity: [1, 0, 0], angularVelocity: [0, 0, 3], outward: true },
                { center: [1, 0, 1], radius: 0.375, mass: 1.5, fixed: true },
            ];
            const sn = 2 * Math.sqrt(options.radius * overlap) / (compliance(material) + compliance(wallMaterial));
            const logE = Math.log(Math.min(material.restitution, wallMaterial.restitution));
            const beta = logE / Math.hypot(logE, Math.PI);
            const reduced = options.mass * 1.5 / (options.mass + 1.5);
            const materialReaction = hertz(wallMaterial, options.radius) + 2 * beta * Math.sqrt(5 / 6 * reduced * sn);
            const scale = Math.sqrt(2 * overlap / 0.5);
            const coefficientReaction = scale * (2048 * overlap - 8 * options.mass);
            for (const backend of ["wasm", "webgpu"]) {
                for (const useMaterial of [false, true]) {
                    const law = useMaterial ? { material, wallMaterial } : { stiffness: 2048, damping: 8 };
                    const sim = await createDem(source, {
                        ...options, stiffness: undefined, damping: undefined, ...law,
                        gravity: [0, 0, 0], spheres: fixedSpheres, backend, device,
                        particles: [{ position: [-0.5 - overlap, 0, 1] }, { position: [1, 0, 1], fixed: true }],
                    });
                    try {
                        await sim.step(materialDt);
                        if (sim.sphereCount !== 2) throw new Error("Missing prescribed sphere");
                        const a = sim.sphere(0), b = sim.sphere(1);
                        const reaction = useMaterial ? materialReaction : coefficientReaction;
                        const concentric = useMaterial ? 4 / 3 * Math.sqrt(options.radius * 0.5) * 0.5 /
                            (compliance(material) + compliance(wallMaterial)) : Math.SQRT2 * 2048 * 0.5;
                        checkValues("Fixed sphere state", [...a.center, ...a.velocity, ...a.angularVelocity],
                            [-1, 0, 1, 1, 0, 0, 0, 0, 3], 0);
                        checkValues("Outward sphere", a.force, [reaction, 0, 0], 1e-5 * Math.abs(reaction));
                        checkValues("Coincident sphere", b.force, [-concentric, 0, 0], 1e-5 * concentric);
                        checkValues("Sphere momentum", sim.particle(0).velocity,
                            [-reaction * materialDt / options.mass, 0, 0]);
                    } finally {
                        sim.dispose();
                    }
                }
            }

            // Signed face height follows winding on both sides. At an edge
            // the normal instead points from the closest point to the grain.
            const triangle = {
                positions: Float64Array.of(0, 0, 0, 0.5, 0, 0, 0, 0.5, 0),
                indices: Uint32Array.of(0, 1, 2), mass: 1.5,
            };
            function meshLoad(sim, id = 0) {
                const m = sim.mesh(id);
                return [...m.force, ...m.torque];
            }
            const faceLoad = h => 2048 * (options.radius - h) * Math.sqrt(1 - h / options.radius);
            const edgeLoad = faceLoad(5 / 64);
            const faceCases = [
                // Contact offsets, then expected mesh reactions.
                [[0.125, 0.125, wallArm], [0, 0, -32]],
                [[0.125, 0.125, -wallArm], [0, 0, -faceLoad(-wallArm)]],
                [[0.125, -3 / 64, 4 / 64], [0, 0.6 * edgeLoad, -0.8 * edgeLoad]],
                [[0, 0, 0], [0, 0, -faceLoad(0)]],
                [[0.125, 0.125, -options.radius], [0, 0, 0]],
            ];
            const faceMeshes = faceCases.map((_, i) => ({ ...triangle, position: [0.75 * (i - 2), 0, 1] }));
            const faceParticles = faceCases.map(([offset], i) => ({
                position: offset.map((v, j) => v + faceMeshes[i].position[j]), fixed: true,
            }));
            for (const backend of ["wasm", "webgpu"]) {
                const sim = await createDem(source, { ...impact, backend, device, friction: undefined,
                    particles: faceParticles, meshes: faceMeshes });
                try {
                    if (sim.meshCount !== faceCases.length) throw new Error("Incorrect DEM mesh count");
                    await sim.step(dt);
                    faceCases.forEach(([offset, force], i) => {
                        const [x, y] = offset;
                        const qy = Math.max(0, y);
                        checkValues("Face/edge " + i, meshLoad(sim, i),
                            [...force, qy * force[2], -x * force[2], x * force[1]], 0.0002);
                    });
                } finally {
                    sim.dispose();
                }
            }

            // A cyclic rotation takes local +Z to world +X. Mesh rotation
            // samples q - overlap*n/2, grain spin uses the midpoint lever,
            // and sliding torque on the grain uses the full radius.
            const meshPose = {
                position: [0.25, -0.5, 1], rotation: [0.5, 0.5, 0.5, 0.5],
                velocity: [0.75, 0.5, 0], angularVelocity: [0, 0, 2],
            };
            for (const backend of ["wasm", "webgpu"]) {
                for (const coefficient of [0.6, 1 / 256]) {
                    const sim = await createDem(source, {
                        ...impact, backend, device, meshes: [triangle], gravity: [0, 0, -8], adhesionRatio: 1,
                        damping: 8, friction: { coefficient, stiffness: 128, damping: 0 },
                        rollingResistance: coefficient === 0.6 ? { wall: 1 / 64 } : { wall: 1 / 8, mesh: 1 / 64 },
                        particles: [{ position: [0.25 + wallArm, -0.375, 1.125], angularVelocity: [0, 0, 1] }],
                    });
                    try {
                        sim.setMeshMotion(0, meshPose);
                        await sim.step(dt);
                        const m = sim.mesh(0);
                        checkValues("Prescribed mesh", [...m.position, ...m.rotation, ...m.velocity, ...m.angularVelocity],
                            [...meshPose.position, ...meshPose.rotation, ...meshPose.velocity, ...meshPose.angularVelocity]);
                        const load = 0.5 * (2048 * overlap + 8 * reduced * 0.5) - 4;
                        const lever = options.radius - overlap / 2;
                        const slip = lever + 0.5 - overlap;
                        const shear = Math.min(coefficient * load, 0.5 * 128 * dt * slip);
                        checkValues("Moving triangle", meshLoad(sim),
                            [-load, -shear, 0, shear / 8, -load / 8, load / 8]);
                        checkValues("Triangle velocity response", sim.particle(0).velocity,
                            [dt * load / options.mass, dt * shear / options.mass, -8 * dt]);
                        const torque = lever * load / 64 - options.radius * shear;
                        checkValues("Triangle rolling and sliding", sim.angularVelocity(0), [0, 0, 1 + dt * torque / inertia]);
                    } finally {
                        sim.dispose();
                    }
                }
            }

            // Exactly representable diagonal. Both faces hit the same grain,
            // advancing the same tangential spring twice per step.
            const plateMotion = {
                position: [0, 0, 1], rotation: [1, 0, 0, 0],
                velocity: [0.5, 0, 0.125], angularVelocity: [0, 0, 0],
            };
            const plate = {
                ...plateMotion, mass: 1.5,
                positions: Float64Array.of(0, 0, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0.5, 0),
                indices: Uint32Array.of(0, 1, 2, 0, 2, 3),
            };
            function boundaryLoads(sim) {
                return [...meshLoad(sim), ...sim.plane(0).force, ...sim.cylinder(0).force,
                    ...sim.cone(0).force, ...sim.sphere(0).force, ...sim.sphere(0).torque];
            }
            const plateDt = 1 / 4096;
            for (const useMaterial of [false, true]) {
                const law = useMaterial
                    ? { ...materialOptions, wallMaterial, friction: { mode: "multi", coefficient: 0.8 } }
                    : { ...impact, damping: 8, friction: { mode: "multi", coefficient: 0.8, stiffness: 128, damping: 0 } };
                const settings = {
                    ...law, meshes: [plate],
                    particles: [
                        { position: [0.125, 0.125, 1 + wallArm], fixed: true },
                        { position: [-1.5, -1.5, 2], velocity: [0, 0, 1] },
                    ],
                    planes: [{ position: [0, 0, 1], normal: [0, 0, 1] }],
                    cylinders: [{ center: [0.125 - 1 + wallArm, 0.125, 1], radius: 1, spin: 0.5 }],
                    cones: [{ tip: [-0.875, 0.125, 0.25], slope: 0.75, hmin: 0.75, hmax: 1.5 }],
                    spheres: [{ center: [0.125, 0.125 + 0.5 - overlap, 1 + wallArm],
                        radius: 0.375, mass: 1.5, fixed: true }],
                };
                const cpu = await createDem(source, settings);
                const gpu = await createDem(source, { ...settings, backend: "webgpu", device });
                const split = await createDem(source, { ...settings, backend: "webgpu", device });
                const sims = [cpu, gpu, split];
                try {
                    const m = gpu.mesh(0);
                    checkValues("Plate metadata", [m.mass, m.vertexCount, m.triangleCount], [1.5, 4, 2], 0);
                    const normal = useMaterial
                        ? hertz(wallMaterial, options.radius) - 2 * beta * Math.sqrt(5 / 6 * reduced * sn) * 0.125
                        : 0.5 * (2048 * overlap + 8 * reduced * 0.125);
                    let extension = 0;
                    for (const n of [1, 2, 4]) {
                        const motion = n === 4 ? { ...plateMotion, velocity: [0.25, 0, 0.125] } : plateMotion;
                        if (n === 4) {
                            for (const sim of sims) {
                                const before = meshLoad(sim);
                                sim.setMeshMotion(0, motion);
                                checkValues("Last mesh reaction", meshLoad(sim), before, 0);
                            }
                        }
                        const pending = gpu.step(plateDt, n);
                        let rejected = false;
                        try { gpu.setMeshMotion(0, motion); } catch { rejected = true; }
                        await pending;
                        if (!rejected) throw new Error("Mesh motion changed during a batch");
                        await cpu.step(plateDt, n);
                        for (let i = 0; i < n; i++) await split.step(plateDt);
                        const increment = plateDt * motion.velocity[0];
                        extension += 2 * n * increment;
                        for (const sim of sims) {
                            const [fx, fy, fz] = sim.mesh(0).force;
                            checkValues("Double face normal", [fy, fz], [0, -2 * normal], 0.001);
                            if (!(fx < 0)) throw new Error("Missing plate shear");
                            if (!useMaterial) {
                                const force = -0.5 * 128 * (2 * extension - increment);
                                checkValues("Shared tangential spring", [fx], [force]);
                            }
                        }
                        checkValues("Mixed mesh loads", boundaryLoads(gpu), boundaryLoads(cpu), 0.001);
                        checkValues("Grouped mesh loads", boundaryLoads(gpu), boundaryLoads(split));
                        const witness = sim => [sim.particlesKineticEnergy(),
                            ...sim.meshContacts(0, 0).flatMap(c => [c.face, c.overlap, ...c.point])];
                        if (witness(cpu).length < 6) throw new Error("Missing mesh contact");
                        checkValues("Mesh contacts and energy", witness(gpu), witness(cpu));
                        if (n === 2) {
                            const before = boundaryLoads(gpu), time = gpu.time;
                            const failed = await gpu.step(1e12, 2).then(() => false, () => true);
                            if (!failed || gpu.time !== time) throw new Error("Mesh batch rollback failed");
                            checkValues("Mesh rollback", boundaryLoads(gpu), before, 0);
                        }
                    }
                    for (const sim of sims) {
                        sim.setMeshMotion(0, { ...plateMotion, position: [0, 0, 0.5] });
                        await sim.step(plateDt);
                        checkValues("Plate separation", meshLoad(sim), [0, 0, 0, 0, 0, 0], 0);
                        sim.setMeshMotion(0, plateMotion);
                        await sim.step(plateDt);
                        if (!useMaterial) checkValues("New plate spring", [sim.mesh(0).force[0]], [-96 * plateDt]);
                    }
                    checkValues("Renewed mesh contact", meshLoad(gpu), meshLoad(cpu), 0.001);
                } finally {
                    sims.forEach(sim => sim.dispose());
                }
            }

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
    });
})();
