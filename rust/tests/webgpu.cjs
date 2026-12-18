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
            device.destroy();
            return { maxError, fallback: adapter.info.isFallbackAdapter };
        });
        console.log(result);
        assert.ok(result.maxError < 0.0001);
        assert.deepEqual(errors, []);
    } finally {
        await browser.close();
    }
})();
