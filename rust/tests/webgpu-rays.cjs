// Compare the ray-traced sensors of the two backends in a browser.
// The first argument is the directory of the packaged demo, by default dist.
const path = require("node:path");
const withPage = require("./webgpu-page.cjs");

(async () => {
    const directory = process.argv[2] || "dist";
    await withPage(directory, async page => {
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        page.on("console", m => { if (m.type() === "error") errors.push(m.text()); });
        await page.route("**/ray-scene.mjs", route => route.fulfill({
            path: path.join(__dirname, "ray-scene.mjs"), contentType: "text/javascript" }));
        const result = await page.evaluate(async () => {
            const { createSystem } = await import("./chrono.mjs");
            const scene = await import("./ray-scene.mjs");
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const adapter = await navigator.gpu.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const { vendor, architecture, description } = adapter.info;
            const setups = [];
            for (const options of [{}, { backend: "webgpu", device }]) {
                const world = await scene.rayWorld(createSystem, source);
                setups.push({ world, sensors: await world.raySensors({ materials: scene.materials, ...options }) });
            }
            // Bound and rounding of rust/gpu/tests/rays.rs. A ray that hits another
            // surface must graze an edge, which the count of such rays limits.
            const tally = { rays: 0, edges: 0, peak: 0 };
            function lidar(gpu, cpu) {
                for (let i = 0; i < cpu.data.length; i += 6) {
                    const [a, b] = [gpu, cpu].map(frame => frame.data.subarray(i, i + 6));
                    tally.rays++;
                    const cosine = Math.max(b[1] / (scene.materials[b[2]]?.lidarIntensity ?? 1), 1e-3);
                    const error = Math.abs(a[0] - b[0]) * cosine / (1e-6 * Math.max(b[0], 1));
                    if (a[2] !== b[2] || !(error < 1)) tally.edges++;
                    else tally.peak = Math.max(tally.peak, error);
                }
            }
            // Depth or range, then the other values, which a cosine or a unit vector scales.
            function rows(gpu, cpu, stride, same) {
                for (let i = 0; i < cpu.data.length; i += stride) {
                    const [a, b] = [gpu, cpu].map(frame => frame.data.subarray(i, i + stride));
                    tally.rays++;
                    const error = Math.max(...b.map((v, k) => Math.abs(a[k] - v))) / 2e-5;
                    if (!same.every(k => a[k] === b[k]) || !(error < 1)) tally.edges++;
                    else tally.peak = Math.max(tally.peak, error);
                }
            }
            for (const exposure of [false, true]) {
                if (exposure) {
                    for (const { world, sensors } of setups) {
                        world.step(0.125);
                        sensors.advance({ exposure });
                    }
                }
                for (const options of scene.lidars) {
                    // Two images at a time must not mix.
                    const [cpu, gpu] = await Promise.all(setups.map(({ sensors }) =>
                        Promise.all([sensors.lidar(options), sensors.lidar({ ...options, far: 5 })])));
                    lidar(gpu[0], cpu[0]);
                    lidar(gpu[1], cpu[1]);
                }
            }
            for (const [kind, list, stride, same] of [["radar", scene.radars, 9, [1, 2, 7]], ["surfaceCamera", scene.cameras, 6, [4, 5]]]) {
                for (const options of list) {
                    const [cpu, gpu] = await Promise.all(setups.map(({ sensors }) => sensors[kind]({ seed: 5, ...options })));
                    rows(gpu, cpu, stride, same);
                }
            }
            // New vertices of a mesh: the device gets its hierarchy again.
            const { vertices } = scene.sheet();
            for (const { sensors } of setups) await sensors.deformMesh(0, { vertices: vertices.map(([x, y, z]) => [x, y, 1.5 - 2 * z]) });
            for (const options of scene.cameras) {
                const [cpu, gpu] = await Promise.all(setups.map(({ sensors }) => sensors.surfaceCamera({ seed: 5, ...options })));
                rows(gpu, cpu, 6, [4, 5]);
            }
            const { options, ...studio } = scene.photo;
            const photos = [];
            // The mesh, which a metal reflects, has the material of a volume in the last images: its rays end dark.
            const volume = { ...studio, materials: studio.materials.map((m, i) => i === 0 ? { ...m, reflectance: "vdbvol" } : m) };
            for (const more of [{}, { backend: "webgpu", device }]) {
                photos.push([]);
                for (const set of [studio, volume]) {
                    const world = await scene.rayWorld(createSystem, source);
                    const camera = await world.raySensors({ ...set, ...more });
                    for (const integrator of ["legacy", "path"]) photos.at(-1).push(await camera.colorCamera({ ...options, integrator }));
                    camera.dispose();
                }
            }
            // The bound of rust/gpu/tests/camera.rs, without the turned images.
            const colors = { pixels: 0, edges: 0, peak: 0, dark: 0 };
            for (const [i, cpu] of photos[0].entries()) {
                const gpu = photos[1][i];
                for (let k = 0; k < cpu.data.length; k += 10) {
                    const [a, b] = [gpu, cpu].map(frame => frame.data.subarray(k, k + 10));
                    const error = Math.max(...b.map((v, c) => Math.abs(a[c] - v) / Math.max(Math.abs(v), 1))) / 2e-4;
                    colors.pixels++;
                    if (b[3] > 0 && b.every((v, c) => c === 3 || v === 0)) colors.dark++;
                    if (error < 1) colors.peak = Math.max(colors.peak, error);
                    else colors.edges++;
                }
            }
            for (const { sensors } of setups) sensors.dispose();
            return { adapter: [vendor, architecture, description].join(" ").trim(), ...tally, colors };
        });
        if (errors.length) throw new Error(errors.join("\n"));
        console.log(JSON.stringify(result));
        if (result.edges > result.rays / 500 || result.rays < 9000 || result.colors.edges * 100 > result.colors.pixels || result.colors.dark < 100) throw new Error("Too many differences");
    });
})().catch(error => { console.error(error); process.exitCode = 1; });
