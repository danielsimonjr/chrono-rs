// Draw the example scenes of render.mjs with WebGPU and WebGL2 and compare the pixels.
// node rust/tests/render-gpu.cjs DIRECTORY [NATIVE] [IMAGES]
// DIRECTORY holds the runtime package. NATIVE holds the images of rust/gpu/tests/render.rs with
// CHRONO_FRAMES. IMAGES receives PNG files.
const withPage = require("./webgpu-page.cjs");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");

const SIZE = [320, 240];
// A rasterizer rounds vertices to a grid of 1/16 to 1/256 pixel, so pixels at an outline can
// differ. Elsewhere the colors agree within this many levels of 255.
const LEVELS = 2;
// Smallest contrast of an outline. The grid of the line scene has 14 levels on its background.
const OUTLINE = 12;

/** Largest difference of the flat pixels, and the counts of different flat and edge pixels. */
function compare(a, b) {
    const [width, height] = SIZE;
    const result = { flat: 0, edge: 0, largest: 0 };
    const at = (p, x, y, c) => p[4 * (y * width + x) + c];
    for (let y = 0; y < height; y++) for (let x = 0; x < width; x++) {
        let difference = 0, contrast = 0;
        for (let c = 0; c < 3; c++) {
            difference = Math.max(difference, Math.abs(at(a, x, y, c) - at(b, x, y, c)));
            // The contrast inside one image. A surface with another color in the second image is not an outline.
            for (const p of [a, b]) {
                let low = 255, high = 0;
                for (let v = Math.max(0, y - 1); v <= Math.min(height - 1, y + 1); v++)
                    for (let u = Math.max(0, x - 1); u <= Math.min(width - 1, x + 1); u++) {
                        low = Math.min(low, at(p, u, v, c));
                        high = Math.max(high, at(p, u, v, c));
                    }
                contrast = Math.max(contrast, high - low);
            }
        }
        if (contrast > OUTLINE) result.edge += difference > LEVELS;
        else {
            result.largest = Math.max(result.largest, difference);
            result.flat += difference > LEVELS;
        }
    }
    return result;
}

(async () => {
    const [directory = "dist-runtime", native, images] = process.argv.slice(2);
    await withPage(directory, async page => {
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        page.on("console", m => { if (["error", "warning"].includes(m.type())) errors.push(m.text()); });
        const names = await page.evaluate(async () => {
            const { createRenderScene } = await import("./render.mjs");
            globalThis.source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const { createRenderer } = await import("./render-gpu.mjs");
            globalThis.draw = async (name, width, height, options, png) => {
                const scene = await createRenderScene(source);
                const settings = scene.gallery(name, width, height);
                const renderer = await createRenderer(scene, options);
                // The second image uses the buffers of the first.
                await renderer.render(settings, { read: true });
                const { data } = await renderer.render(settings, { read: true });
                let url, shown;
                const surface = options.canvas ?? document.createElement("canvas");
                const flat = document.createElement("canvas");
                Object.assign(flat, { width, height });
                const context = flat.getContext("2d");
                if (options.canvas) {
                    renderer.render(settings);
                    // Read the canvas via lossless PNG: headless Chrome on Linux Vulkan
                    // draws zeros for direct 2D drawImage(webgpuCanvas).
                    const image = new Image();
                    image.src = surface.toDataURL();
                    await image.decode();
                    context.drawImage(image, 0, 0);
                    shown = Array.from(context.getImageData(0, 0, width, height).data);
                }
                if (png) {
                    context.putImageData(new ImageData(data, width, height), 0, 0);
                    url = flat.toDataURL("image/png");
                }
                renderer.dispose();
                return { data: Array.from(data), adapter: `${renderer.backend}: ${renderer.adapter}`, url, shown };
            };
            return (await createRenderScene(source)).layout.gallery;
        });
        const draw = (name, options, png) => page.evaluate(
            ([name, size, options, png]) => draw(name, ...size, options, png), [name, SIZE, options, !!png]);
        const problems = [];
        for (const name of names) for (const samples of [1, 4]) {
            const a = await draw(name, { backend: "webgpu", samples }, images && samples === 4);
            const b = await draw(name, { backend: "webgl2", samples }, images && samples === 4);
            if (name === names[0] && samples === 1) console.log(a.adapter + "\n" + b.adapter);
            const pairs = [["webgpu webgl2", a.data, b.data]];
            const file = native && path.join(native, `${name}-${samples}.rgba`);
            if (file) {
                const frame = fs.readFileSync(file);
                assert.equal(frame.length, a.data.length);
                pairs.push(["native webgpu", frame, a.data], ["native webgl2", frame, b.data]);
            }
            for (const [what, p, q] of pairs) {
                const r = compare(p, q);
                console.log(`${name}, ${samples} samples, ${what}: ${r.flat} flat and ${r.edge} edge pixels differ, largest flat ${r.largest}`);
                if (r.flat || r.edge > 0.02 * SIZE[0] * SIZE[1]) problems.push(`${name} ${samples} ${what}`);
            }
            for (const { url, adapter } of [a, b])
                if (url) fs.writeFileSync(path.join(images, `${name}-${adapter.split(":")[0]}.png`), Buffer.from(url.split(",")[1], "base64"));
        }
        // A canvas shows the same pixels, the top row first.
        for (const backend of ["webgpu", "webgl2"]) {
            const { data, shown } = await page.evaluate(([name, size, backend]) =>
                draw(name, ...size, { backend, canvas: document.createElement("canvas") }), [names[0], SIZE, backend]);
            const largest = data.reduce((m, v, i) => Math.max(m, Math.abs(v - shown[i])), 0);
            console.log(`canvas ${backend}: largest difference ${largest}`);
            if (largest > 1) problems.push(`canvas ${backend}`);
        }
        // A lost context gives a message and an error, not a blank image. `dispose` gives neither.
        const lost = await page.evaluate(async ([name, size]) => {
            const { createRenderScene } = await import("./render.mjs"), { createRenderer } = await import("./render-gpu.mjs");
            const scene = await createRenderScene(source), settings = scene.gallery(name, ...size), results = {};
            const outcome = render => { try { render(); return "drawn"; } catch (error) { return error.message; } };
            const wait = (promise, time) => Promise.race([promise, new Promise(resolve => setTimeout(resolve, time, "no message"))]);
            for (const backend of ["webgpu", "webgl2"]) {
                const canvas = document.createElement("canvas");
                const device = backend === "webgpu" ? await (await navigator.gpu.requestAdapter()).requestDevice() : undefined;
                const renderer = await createRenderer(scene, { backend, canvas, device });
                const { data: before } = await renderer.render(settings, { read: true });
                if (device) device.destroy();
                else canvas.getContext("webgl2").getExtension("WEBGL_lose_context").loseContext();
                const message = await wait(renderer.lost, 5000);
                // The same scene draws the same image with a new renderer.
                const next = await createRenderer(scene, { backend, canvas: document.createElement("canvas") });
                const { data: again } = await next.render(settings, { read: true });
                next.dispose();
                results[backend] = {
                    message, after: outcome(() => renderer.render(settings)), closed: await wait(next.lost, 200),
                    colors: new Set(before).size, different: before.reduce((n, v, i) => n + (v !== again[i]), 0),
                };
            }
            return results;
        }, [names[0], SIZE]);
        for (const [backend, { message, after, closed, colors, different }] of Object.entries(lost)) {
            console.log(`lost ${backend}: ${message}`);
            assert.notEqual(message, "no message");
            assert.equal(after, `the GPU context is lost: ${message}`);
            assert.equal(closed, "no message");
            assert.ok(colors > 10 && different === 0, `${backend}: ${colors} colors, ${different} values differ`);
        }
        assert.deepEqual(errors, []);
        assert.deepEqual(problems, []);
    });
})().catch(error => {
    console.error(error);
    process.exitCode = 1;
});
