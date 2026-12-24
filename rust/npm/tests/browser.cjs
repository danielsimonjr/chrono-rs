// node rust/npm/tests/browser.cjs APP_DIR, where APP_DIR/node_modules holds the installed package (tarball.sh
// leaves one in WORK_DIR/app). Serves APP_DIR over HTTP and runs, in Chromium without a GPU, the browser example
// of the packed README on a page and the loader in a module worker. Set CHROMIUM_PATH to use a system Chromium,
// and BROWSER=firefox or BROWSER=webkit for the other Playwright engines (after npx playwright install ENGINE).
const assert = require("node:assert/strict");
const fs = require("node:fs");
const http = require("node:http");
const path = require("node:path");
const playwright = require("playwright");

const TYPES = { ".html": "text/html", ".mjs": "text/javascript", ".js": "text/javascript", ".wasm": "application/wasm" };

async function main(app) {
    assert.ok(app, "Usage: node rust/npm/tests/browser.cjs APP_DIR");
    const root = path.resolve(app);
    const pkg = path.join(root, "node_modules", "@danielsimonjr", "chronojs");
    const readme = fs.readFileSync(path.join(pkg, "README.md"), "utf8");
    const section = readme.split(/^## In a browser *$/m)[1]?.split(/^## /m, 1)[0];
    const example = section?.match(/^```html *\n([\s\S]*?)^``` *$/m)?.[1];
    assert.ok(example?.includes("./node_modules/@danielsimonjr/chronojs/index.mjs"), "the README has a browser example");
    const pages = {
        "/index.html": `<!doctype html><link rel="icon" href="data:,">\n${example}`,
        "/worker.html": '<!doctype html><link rel="icon" href="data:,">',
        "/worker.mjs": `import { load, createSystem } from "./node_modules/@danielsimonjr/chronojs/index.mjs";
            const system = await createSystem(await load(), [0, -9.81, 0]);
            const bob = system.addBody({ mass: 2 });
            system.step(0.01);
            postMessage(system.state(bob).position);`,
    };
    const served = [];
    const server = http.createServer((request, response) => {
        const url = new URL(request.url, "http://localhost");
        served.push(url.pathname);
        if (pages[url.pathname]) {
            response.writeHead(200, { "content-type": TYPES[path.extname(url.pathname)] });
            return response.end(pages[url.pathname]);
        }
        const file = path.join(root, decodeURIComponent(url.pathname));
        if (!file.startsWith(pkg + path.sep) || !fs.existsSync(file)) return response.writeHead(404).end();
        response.writeHead(200, { "content-type": TYPES[path.extname(file)] ?? "application/octet-stream" });
        fs.createReadStream(file).pipe(response);
    });
    await new Promise(done => server.listen(0, "127.0.0.1", done));
    const base = `http://127.0.0.1:${server.address().port}`;
    const engine = process.env.BROWSER ?? "chromium";
    assert.ok(["chromium", "firefox", "webkit"].includes(engine), `Unknown BROWSER ${engine}`);
    const browser = await playwright[engine].launch(engine === "chromium" ? {
        headless: true, executablePath: process.env.CHROMIUM_PATH,
        args: ["--disable-gpu", "--disable-features=WebGPU,WebGPUService"],
    } : { headless: true });
    try {
        const page = await browser.newPage();
        const errors = [];
        page.on("pageerror", error => errors.push(error.message));
        const [message] = await Promise.all([
            page.waitForEvent("console", { predicate: m => m.type() === "log", timeout: 30000 }),
            page.goto(`${base}/index.html`),
        ]);
        const position = await message.args()[0].jsonValue();
        assert.deepEqual(errors, []);
        // One explicit Euler step of 0.01 s from rest: v = -0.0981 m/s, y = v dt.
        assert.equal(position.length, 3);
        assert.ok(Math.abs(position[1] + 9.81e-4) < 1e-15, String(position));
        assert.ok(served.includes("/node_modules/@danielsimonjr/chronojs/chrono_rs.wasm"));

        await page.goto(`${base}/worker.html`);
        const fromWorker = await page.evaluate(() => new Promise((done, fail) => {
            const worker = new Worker("./worker.mjs", { type: "module" });
            worker.onmessage = event => done(event.data);
            worker.onerror = event => fail(new Error(event.message));
        }));
        assert.deepEqual(fromWorker, position);
        assert.deepEqual(errors, []);
        // The optional WebGPU modules stay unloaded when nothing asks for them.
        assert.ok(!served.some(p => /(dem|sph|scm|matrix)-gpu|ray-tracer|render/.test(p)), served.join(" "));
    } finally {
        await browser.close();
        server.close();
    }
    console.log(`${engine}: the browser page and a module worker loaded the installed package.`);
}

main(...process.argv.slice(2)).catch(error => {
    console.error(error);
    process.exit(1);
});
