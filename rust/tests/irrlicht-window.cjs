// CHROMIUM_PATH=/usr/bin/chromium node rust/tests/irrlicht-window.cjs [path/to/chrono_rs.wasm [runtime-dir]]
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");

function read(name) {
    return fs.readFileSync(path.join(__dirname, name), "utf8").trim().split("\n")
        .map(line => line.split(",").map(Number));
}

async function main() {
    const wasm = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
    const runtime = process.argv[3] ?? path.join(__dirname, "../web");
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--disable-gpu", "--disable-webgl"],
    });
    try {
        const page = await browser.newPage();
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        await page.route("**/*", route => {
            const file = new URL(route.request().url()).pathname.slice(1);
            if (file === "") return route.fulfill({ contentType: "text/html",
                body: '<!doctype html><link rel="icon" href="data:,"><canvas></canvas>' });
            if (file === "chrono_rs.wasm") return route.fulfill({ path: wasm, contentType: "application/wasm" });
            if (!["chrono.mjs", "image.mjs", "loads.mjs"].includes(file)) return route.abort();
            return route.fulfill({ path: path.join(runtime, file), contentType: "text/javascript" });
        });
        await page.goto("http://markers.test/");
        await page.evaluate(async rows => {
            const { createPathView } = await import("./chrono.mjs");
            const module = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const frames = rows.map(row => [2, 15, 28].map(i => ({
                position: row.slice(i, i + 3), rotation: row.slice(i + 3, i + 7),
            })));
            const view = await createPathView(module, { frames, dt: .01 });
            const markers = [
                { body: 0, local: [.5,-.5,0], color: [255,0,0] },
                { body: 1, local: [0,.5,0], color: [0,255,0] },
                { body: 2, local: [0,.5,0], color: [0,0,255] },
            ];
            const canvas = document.querySelector("canvas");
            const old = view.bindCanvas(canvas, markers);
            old();
            canvas.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyN" }));
            if (view.state().index !== 0 || canvas.hasAttribute("tabindex")) throw Error("detach");
            view.bindCanvas(canvas, markers);
            old(); // a stale detach cannot remove a new listener
            canvas.focus();
            window.readFrame = tick => {
                const { index, paused } = tick ? view.tick() : view.state();
                const { width, height } = canvas;
                const pixels = canvas.getContext("2d").getImageData(0, 0, width, height).data;
                const totals = Array(9).fill(0);
                for (let p = 0; p < pixels.length; p += 4) {
                    if (pixels[p + 3] !== 255) throw Error("alpha");
                    if (!pixels[p] && !pixels[p+1] && !pixels[p+2]) continue;
                    const k = pixels[p] ? 0 : pixels[p+1] ? 3 : 6;
                    totals[k]++;
                    totals[k+1] += (p / 4) % width;
                    totals[k+2] += Math.floor(p / 4 / width);
                }
                return [width, height, index, +paused, ...totals];
            };
            window.closedView = () => {
                const released = canvas.dispatchEvent(new KeyboardEvent("keyup", { code: "Space", cancelable: true }));
                if (!released || canvas.hasAttribute("tabindex")) return false;
                try { view.state(); } catch (e) { return e instanceof RangeError; }
                return false;
            };
        }, read("irrlicht-paths.csv"));
        const keys = ["", "Space", "n", "r", "Escape"];
        for (const row of read("irrlicht-window.csv")) {
            const op = row[0];
            if (op < 0) await page.keyboard.down(keys[-op]);
            if (op > 0) await page.keyboard.up(keys[op]);
            if (op === 4) assert.ok(await page.evaluate(() => window.closedView()));
            else assert.deepEqual(await page.evaluate(tick => window.readFrame(tick), op === 0),
                [800, 600, row[1], row[2], ...row.slice(11)]);
        }
        assert.deepEqual(errors, []);
    } finally {
        await browser.close();
    }
}
main().catch(error => { console.error(error); process.exitCode = 1; });
