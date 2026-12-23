// CHROMIUM_PATH=/usr/bin/chromium node rust/tests/runtime-browser.cjs RUNTIME_DIR rust/README.md
// Local Playwright routing isolates the example from the source checkout and network.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { chromium } = require("playwright");

const modules = ["chrono.mjs", "loads.mjs", "image.mjs", "chrono_rs.wasm"];
const lazy = ["emitter.mjs", "dem-gpu.mjs", "dem-shader.mjs", "matrix-gpu.mjs", "matrix-shader.mjs"];
const files = new Set([...modules, ...lazy]);
const base = "http://runtime.test/examples/spring/";

function quickStart(readme) {
    const text = fs.readFileSync(readme, "utf8").replaceAll("\r\n", "\n");
    const section = text.split(/^## JavaScript users *$/m)[1]?.split(/^## /m, 1)[0];
    const code = section?.match(/^```(?:js|javascript) *\n([\s\S]*?)^``` *$/m)?.[1];
    assert.ok(code?.includes("import.meta.url"), "Expected the browser example in ## JavaScript users");
    return code;
}

async function main(folder, readme) {
    assert.ok(folder && readme, "Usage: node rust/tests/runtime-browser.cjs RUNTIME_DIR README.md");
    const html = '<!doctype html><link rel="icon" href="data:,"><script type="module">\n' +
        quickStart(readme) + "\n</script>";
    for (const file of files) assert.ok(fs.statSync(path.join(folder, file)).isFile(), file);

    const browser = await chromium.launch({
        headless: true, executablePath: process.env.CHROMIUM_PATH,
        args: ["--disable-gpu", "--disable-webgl", "--disable-software-rasterizer",
            "--disable-features=WebGPU,WebGPUService"],
    });
    try {
        const page = await browser.newPage({ serviceWorkers: "block" });
        const served = new Set(), errors = [];
        page.on("pageerror", error => errors.push(error.message));
        await page.route("**/*", route => {
            const url = route.request().url();
            if (url === base) return route.fulfill({ contentType: "text/html", body: html });
            const name = url.slice(base.length);
            if (!url.startsWith(base) || !files.has(name)) {
                errors.push("Unexpected request " + url);
                return route.abort();
            }
            served.add(name);
            return route.fulfill({ path: path.join(folder, name),
                contentType: name.endsWith(".wasm") ? "application/wasm" : "text/javascript" });
        });

        // Capture the actual console.log from the unmodified module in the README.
        const [message] = await Promise.all([
            page.waitForEvent("console", { predicate: m => m.type() === "log", timeout: 10000 }),
            page.goto(base),
        ]);
        const [time, position] = await Promise.all(message.args().map(arg => arg.jsonValue()));
        assert.deepEqual(errors, []);
        assert.deepEqual(served, new Set(modules));
        // Independent scalar integration of the 2 kg bob with gravity, spring and damping.
        let y = -1, v = 0;
        for (let i = 0; i < 1000; i++) {
            v += 0.001 * (-9.81 - 50 * (y + 1) - 2 * v);
            y += 0.001 * v;
        }
        assert.ok(Math.abs(time - 1) < 1e-12);
        assert.deepEqual([position.length, position[0], position[2]], [3, 0, 0]);
        assert.ok(Math.abs(position[1] - y) < 1e-12);

        const result = await page.evaluate(async () => {
            const { createEmitter, createImageFilters, createDem, createRectangularBatch, drawSensorImage } =
                await import("./chrono.mjs");
            const wasm = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const filters = await createImageFilters(wasm);
            const gray = filters.grayscale(new Uint8Array([240, 120, 30, 255, 0, 0, 0, 255]));
            // A gray sensor image of 1 by 2 pixels: the first row lands at the bottom of the canvas.
            const canvas = document.createElement("canvas");
            drawSensorImage(canvas, filters.view("R8", { width: 1, height: 2, data: new Uint8Array([10, 200]) }), 1, 2);
            const drawn = [canvas.width, canvas.height, ...canvas.getContext("2d").getImageData(0, 0, 1, 2).data];
            const emitter = await createEmitter(wasm, {
                gravity: [0, 0, 0], rate: 8, velocity: [0, 1, 0],
                families: [{ shape: "box", size: [1, 1, 1], density: 3 }],
            });
            const { totalCount, totalMass, particles } = emitter.step(0.125);
            // Resolve both optional DEM modules and check their no-device error.
            let gpuError;
            try {
                const dem = await createDem(wasm, {
                    backend: "webgpu", radius: 1, mass: 2, stiffness: 200, damping: 4,
                    min: [-10, -10, -10], max: [10, 10, 10], particles: [{ position: [0, 0, 0] }],
                });
                dem.dispose();
            } catch (error) {
                gpuError = error.message;
            }
            let matrixError;
            try {
                await createRectangularBatch(null, { backend: "webgpu" });
            } catch (error) {
                matrixError = error.message;
            }
            return { gray: [...gray], drawn, totalCount, totalMass, particle: particles[0].position, matrixError,
                gpuError, webgpu: !!navigator.gpu, webgl: !!document.createElement("canvas").getContext("webgl2") };
        });
        assert.deepEqual(errors, []);
        assert.deepEqual(served, files);
        assert.deepEqual(result, { gray: [130, 0], drawn: [1, 2, 200, 200, 200, 255, 10, 10, 10, 255], totalCount: 1, totalMass: 3, particle: [0, 0.125, 0],
            matrixError: "WebGPU unavailable. Provide a GPUDevice or select the wasm backend.",
            gpuError: "WebGPU unavailable. Use the wasm backend or provide a GPUDevice.", webgpu: false, webgl: false });
        console.log(JSON.stringify({ time, position, ...result, served: [...served].sort() }));
    } finally {
        await browser.close();
    }
}

main(process.argv[2], process.argv[3]).catch(error => {
    console.error(error);
    process.exitCode = 1;
});
