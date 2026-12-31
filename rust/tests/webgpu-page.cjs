// Open a page with WebGPU on a secure local origin that serves one directory.
// CHROMIUM_PATH selects the browser. HARDWARE=1 uses its default adapter
// instead of SwiftShader. Chrome on Linux shows a WebGPU canvas only when it
// composes the page with Vulkan too; without that its GPU process stops.
// CHROMIUM_FLAGS adds arguments, for example the Vulkan ones of headless
// Chrome on a GPU. HARDWARE=1 fails when WebGPU or WebGL still runs on the CPU.
const { chromium } = require("playwright");
const path = require("node:path");

module.exports = async function withPage(directory, work) {
    const software = process.env.HARDWARE === "1" ? []
        : ["--enable-unsafe-swiftshader", "--use-webgpu-adapter=swiftshader", "--use-angle=swiftshader",
            ...process.platform === "linux" ? ["--enable-features=Vulkan", "--use-vulkan=swiftshader"] : []];
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--enable-unsafe-webgpu", ...software, ...(process.env.CHROMIUM_FLAGS ?? "").split(" ").filter(Boolean)],
    });
    try {
        const page = await browser.newPage();
        await page.route("http://localhost/**", route => {
            const file = path.basename(new URL(route.request().url()).pathname);
            if (!file) return route.fulfill({ body: "DEM test", contentType: "text/html" });
            return route.fulfill({ path: path.join(directory, file),
                contentType: file.endsWith(".wasm") ? "application/wasm" : "text/javascript" });
        });
        await page.goto("http://localhost/");
        if (process.env.HARDWARE === "1") {
            const gpu = await page.evaluate(async () => {
                // Headless Chrome with Vulkan can return null on the first requestAdapter()
                // while the GPU process finishes starting; retry briefly before failing.
                let adapter = null;
                for (let attempt = 0; attempt < 10 && !adapter; attempt++) {
                    if (attempt) await new Promise(resolve => setTimeout(resolve, 100));
                    adapter = await navigator.gpu?.requestAdapter();
                }
                const gl = document.createElement("canvas").getContext("webgl2");
                const info = gl?.getExtension("WEBGL_debug_renderer_info");
                return {
                    webgpu: adapter ? [adapter.info.vendor, adapter.info.architecture, adapter.info.description].join(" ") : "none",
                    fallback: !adapter || !!(adapter.info.isFallbackAdapter ?? adapter.isFallbackAdapter),
                    webgl: gl ? gl.getParameter(info ? info.UNMASKED_RENDERER_WEBGL : gl.RENDERER) : "none",
                };
            });
            console.log(`WebGPU: ${gpu.webgpu}, WebGL: ${gpu.webgl}`);
            if (gpu.fallback || /none|swiftshader|llvmpipe|software/i.test(`${gpu.webgpu} ${gpu.webgl}`))
                throw new Error("HARDWARE=1 requires a GPU for WebGPU and WebGL");
        }
        return await work(page, browser);
    } finally {
        await browser.close();
    }
};
