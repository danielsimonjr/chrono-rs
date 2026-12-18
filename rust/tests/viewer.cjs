// Run with node, Playwright and Chromium against the packaged distribution.
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const path = require("node:path");
const fs = require("node:fs");
(async () => {
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--enable-unsafe-swiftshader"],
    });
    try {
        const page = await browser.newPage({viewport: {width: 1150, height: 830}});
        const errors = [];
        page.on("pageerror", error => errors.push(error.message));
        await page.route("http://viewer.test/**", route => {
            const file = path.basename(new URL(route.request().url()).pathname) || "index.html";
            const mime = { ".mjs": "text/javascript", ".wasm": "application/wasm", ".html": "text/html" };
            const local = path.join(process.argv[2] || "dist", file);
            return fs.existsSync(local) ? route.fulfill({path: local, contentType: mime[path.extname(file)]}) : route.abort();
        });
        await page.goto("http://viewer.test/");
        await page.waitForFunction(() => document.querySelector("#time").value !== "—" || document.querySelector("#error").textContent);
        assert.equal(await page.locator("#error").textContent(), "");
        const time = page.locator("#time");
        assert.equal(await time.textContent(), "0.220 s");
        const canvas = page.locator("canvas");
        const before = await canvas.screenshot();
        if (process.env.SCREENSHOT) await page.screenshot({path: process.env.SCREENSHOT});
        await page.getByText("Step 1 ms").click();
        assert.equal(await time.textContent(), "0.221 s");
        await page.locator("select").selectOption("Inferno");
        assert.ok(!before.equals(await canvas.screenshot()));
        await canvas.press("ArrowLeft");
        await page.getByText("Play").click();
        await page.waitForFunction(() => parseFloat(document.querySelector("#time").value) > 0.23);
        await page.getByText("Pause").click();
        await page.getByText("Reset").click();
        await page.getByText("0.000 s").waitFor();
        await page.setViewportSize({width: 375, height: 760});
        assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 375);
        await page.getByText("Step 1 ms").click();
        assert.equal(await time.textContent(), "0.001 s");
        assert.deepEqual(errors, []);
        console.log("Viewer passed on desktop and mobile layouts");
    } finally {
        await browser.close();
    }
})();
