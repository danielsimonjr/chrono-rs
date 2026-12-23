// Compare the SCM contact kernel of scm.wgsl in a browser (WebGPU, SwiftShader by default) with
// stepMany, the f64 Wasm form of chrono_rs::soil::Node::step, on the same hits.
// The first argument is the directory of the packaged runtime (with scm-gpu.mjs and scm-shader.mjs).
// Tolerance: for each output quantity, |gpu - cpu| <= 1e-5 times the largest |cpu| of that quantity,
// as in rust/gpu/tests/scm.rs. The inputs are f32 values, so both sides read the same numbers.
const withPage = require("./webgpu-page.cjs");
const assert = require("node:assert/strict");

(async () => {
    const result = await withPage(process.argv[2] || "dist", async page => {
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        const out = await page.evaluate(async () => {
            const { createSoilNode } = await import("./chrono.mjs");
            const { gpuSoilContact } = await import("./scm-gpu.mjs");
            const adapter = await navigator.gpu.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const module = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const host = await createSoilNode(module, { kPhi: 8e5, kC: 2e4, n: 0.8, cohesion: 900,
                frictionDegrees: 31, janosi: 0.02, elastic: 2e8, damping: 3e4 });
            const f = Math.fround, hits = [];
            for (let k = 0; k < 3000; k++) {
                const sinkage = 0.002 + 0.06 * Math.abs(Math.sin(0.37 * k));
                const bekker = 8e5 * sinkage ** 0.8;
                const [plastic, yieldPressure, s] = [[0, 0, -0.01 * sinkage], [sinkage + 0.001, 2 * bekker, sinkage],
                    [sinkage - 0.3 * bekker / 2e8, 2 * bekker, sinkage], [sinkage - 0.3 * bekker / 2e8, 2 * bekker, sinkage],
                    [0.5 * sinkage, 0.1 * bekker, sinkage], [0.5 * sinkage, 0.1 * bekker, sinkage]][k % 6];
                hits.push({ sinkage: f(s), normalSpeed: f([-0.2, 0, 0.15][k % 3]), slipSpeed: f([0, 1e-4, 0.3, 2][k % 4]),
                    patchArea: f(k % 5 ? 0.02 + 0.01 * Math.cos(0.1 * k) : 5e-7), patchPerimeter: f(k % 5 ? 0.6 : 0.01),
                    plasticSinkage: f(plastic), yieldPressure: f(yieldPressure),
                    shearDisplacement: f([0, 1e-5, 0.004, 0.08][(k >> 2) % 4]) });
            }
            const dt = f(2.5e-3);
            const gpu = await gpuSoilContact(host, dt, hits, device);
            const cpu = host.stepMany(dt, hits);
            return { gpu, cpu };
        });
        assert.deepEqual(errors, []);
        return out;
    });
    const keys = Object.keys(result.cpu[0]);
    assert.equal(result.gpu.length, 3000);
    const worst = {};
    for (const key of keys) {
        const scale = Math.max(...result.cpu.map(r => Math.abs(r[key])));
        worst[key] = 0;
        result.gpu.forEach((g, i) => {
            const err = Math.abs(g[key] - result.cpu[i][key]) / scale;
            assert.ok(err <= 1e-5, `hit ${i} ${key}: ${g[key]} vs ${result.cpu[i][key]}`);
            worst[key] = Math.max(worst[key], err);
        });
    }
    assert.equal(result.cpu.filter(r => r.pressure === 0 && r.shear === 0).length, 1000);
    console.log("SCM contact WebGPU: 3000 hits, largest relative errors", worst);
})().catch(e => { console.error(e); process.exit(1); });
