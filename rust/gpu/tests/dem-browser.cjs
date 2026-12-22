// Record four scenes of common/scenes.rs in a browser for dem.rs.
// Run node rust/gpu/tests/dem-browser.cjs RUNTIME_DIR > rust/gpu/tests/dem-browser.csv
// with Playwright and Chromium. Set HARDWARE=1 to record a GPU. Each scene has
// a wasm row and a webgpu row.
const withPage = require("../../tests/webgpu-page.cjs");
(async () => {
    await withPage(process.argv[2], async (page, browser) => {
        const { adapter, rows } = await page.evaluate(async () => {
            const { createDem } = await import("./chrono.mjs");
            const adapter = await navigator.gpu?.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const gap = 0.09375, dt = 1 / 128;
            const box = { radius: 0.125, mass: 0.5, min: [-2, -2, 0], max: [2, 2, 3] };
            const plane = { position: [0, 0, 1], normal: [0, 0, 1] };
            const bed = {
                ...box, stiffness: 2000, damping: 7,
                particles: Array.from({ length: 81 }, (_, i) => ({
                    position: [(i % 9 - 4) * 0.24, (Math.floor(i / 9) - 4) * 0.25, 0.12],
                    velocity: [i % 2 ? 0.1 : -0.1, 0, 0],
                })),
            };
            const grains = Array.from({ length: 129 }, (_, i) => ({
                fixed: true, position: [(i % 13 - 6) / 4, (Math.floor(i / 13) - 5) / 4, 2.5],
            }));
            for (const [id, x, y] of [[0, 0.4375, 0], [64, 0, 0.4375], [128, -0.4375, 0]]) {
                grains[id] = { fixed: true, position: [0.5 + x, y, 1], velocity: [0.125, 0, 0] };
            }
            const shear = coefficient => ({ mode: "multi", coefficient, stiffness: 128, damping: 0 });
            const sphere = {
                ...box, stiffness: 2048, damping: 8, gravity: [0, 0, -8], friction: shear(0.6),
                rollingResistance: { pair: 1 / 256, wall: 1 / 1024 },
                particles: [...grains, { position: [0, 0, 2] }],
                planes: [{ ...plane, position: [0, 0, 1 - gap], velocity: [0, 0, 0.125] }],
                cylinders: [{ center: [0, 0, 0], radius: 1, spin: 0.5 }],
                cones: [{ tip: [0, 0, 0.25], slope: 0.75, hmin: 0.8, hmax: 1.2 }],
                spheres: [{ center: [0.5 - dt * 0.125, 0, 1], radius: 0.375, mass: 4,
                    velocity: [0.125, 0, 8 * dt], angularVelocity: [0, 0, 1] }],
            };
            const boundaries = {
                gravity: [0, 0, 0],
                particles: [
                    { position: [0.125, 0.125, 1 + gap], fixed: true },
                    { position: [-1.5, -1.5, 2], velocity: [0, 0, 1] },
                ],
                planes: [plane],
                cylinders: [{ center: [0.125 - 1 + gap, 0.125, 1], radius: 1, spin: 0.5 }],
                cones: [{ tip: [-0.875, 0.125, 0.25], slope: 0.75, hmin: 0.75, hmax: 1.5 }],
                spheres: [{ center: [0.125, 0.125 + 0.5 - 1 / 32, 1 + gap], radius: 0.375, mass: 1.5, fixed: true }],
                meshes: [{ mass: 1.5, position: [0, 0, 1], velocity: [0.5, 0, 0.125],
                    positions: [0, 0, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0.5, 0], indices: [0, 1, 2, 0, 2, 3] }],
            };
            const mixed = { ...box, ...boundaries, stiffness: 2048, damping: 8, friction: shear(0.8) };
            const material = { ...box, ...boundaries, friction: { coefficient: 0.8 },
                material: { young: 2e5, poisson: 0.25, restitution: 0.8 },
                wallMaterial: { young: 8e5, poisson: 0.3, restitution: 0.6 } };
            // The motion and then the loads, in the order of state! in dem.rs.
            function state(sim, count) {
                const list = (count, read) => Array.from({ length: count }, (_, id) => read(id));
                const planes = list(sim.planeCount, sim.plane), cylinders = list(sim.cylinderCount, sim.cylinder);
                const cones = list(sim.coneCount, sim.cone), spheres = list(sim.sphereCount, sim.sphere);
                const meshes = list(sim.meshCount, sim.mesh);
                return [
                    list(count, i => [sim.particle(i).position, sim.particle(i).velocity, sim.angularVelocity(i)]),
                    planes.map(p => p.position), cylinders.map(c => c.center),
                    cones.map(c => [c.tip, c.hmin, c.hmax, 0]),
                    spheres.map(s => [s.center, s.velocity, s.angularVelocity]),
                    Array.from(sim.wallForces()),
                    [...planes, ...cylinders, ...cones, ...spheres].map(b => b.force), spheres.map(s => s.torque),
                    meshes.map(m => m.force), meshes.map(m => m.torque),
                ].flat(Infinity);
            }
            const rows = [];
            for (const [name, options, step, batches] of [
                ["bed", bed, 0.0005, [1, 8, 15]], ["sphere", sphere, dt, [1, 1, 3, 4]],
                ["mixed", mixed, 1 / 4096, [1, 2, 4]], ["mixed material", material, 1 / 4096, [1, 2, 4]],
            ]) {
                for (const backend of ["wasm", "webgpu"]) {
                    const sim = await createDem(source, { ...options, backend, device });
                    for (const steps of batches) await sim.step(step, steps);
                    rows.push([name, backend, ...state(sim, options.particles.length)]);
                    sim.dispose();
                }
            }
            const { vendor, architecture, isFallbackAdapter } = adapter.info;
            device.destroy();
            return { adapter: { vendor, architecture, isFallbackAdapter }, rows };
        });
        console.error(browser.version(), adapter);
        for (const row of rows) console.log(row.join(","));
    });
})().catch(error => {
    console.error(error);
    process.exitCode = 1;
});
