// Open a page with WebGPU on a secure local origin that serves one directory.
// CHROMIUM_PATH selects the browser. HARDWARE=1 uses its default adapter
// instead of SwiftShader.
const { chromium } = require("playwright");
const path = require("node:path");

module.exports = async function withPage(directory, work) {
    const software = process.env.HARDWARE === "1" ? []
        : ["--enable-unsafe-swiftshader", "--use-webgpu-adapter=swiftshader"];
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--enable-unsafe-webgpu", ...software],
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
        return await work(page, browser);
    } finally {
        await browser.close();
    }
};
