// Use the panels, keys and mouse input of controls.mjs in a page.
// node rust/tests/controls.cjs DIRECTORY [IMAGES]
// DIRECTORY holds the runtime package. IMAGES receives a PNG file.
const withPage = require("./webgpu-page.cjs");
const assert = require("node:assert/strict");
const path = require("node:path");

withPage(process.argv[2] ?? "dist-runtime", async page => {
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    await page.setContent(`<!doctype html><body style="margin:0;font:13px sans-serif">
        <div style="position:relative"><canvas width="640" height="400" style="display:block;width:640px;height:400px"></canvas></div>`);
    const backend = await page.evaluate(async () => {
        const { createControls, symbolOptions, modesPanel, flexiblePanel, recorder } = await import("./controls.mjs");
        const { createRenderScene } = await import("./render.mjs");
        const { createRenderer } = await import("./render-gpu.mjs");
        const module = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
        const scene = await createRenderScene(module);
        const canvas = document.querySelector("canvas");
        const renderer = await createRenderer(scene, { canvas });
        const blue = scene.material({ diffuse: [.3, .5, .8] });
        const box = scene.shape("box", [1, 1, 1], blue);
        const camera = scene.orbitCamera({ eye: [0, -5, 1], target: [0, 0, 0] });
        const calls = [], state = { box, scene, camera, calls, position: [0, 0, 0] };
        const action = name => (...args) => { calls.push([name, ...args]); };
        const system = {
            bodies: [{ pose: {} }], links: [{ frames: [{}, { position: [1, 0, 0] }], force: [1, 0, 0] }],
            contacts: [{ points: [[0, 0, -.5], [0, 0, -.5]], force: [2, 0, 0] }],
        };
        state.controls = createControls({
            parent: document.body, canvas, scene, camera,
            actions: Object.fromEntries(["quit", "flag", "matrices", "archive", "image", "record"].map(name => [name, action(name)])),
            moved(object, particle, point) {
                calls.push(["moved", object, point]);
                if (point) { state.position = point; scene.setObject(object, { pose: { position: point } }); }
            },
            changed() { scene.symbols(system, symbolOptions(state.controls.options)); },
        });
        state.draw = () => {
            const view = state.controls.update();
            renderer.render({ width: 640, height: 400, camera: view, background: [1, 1, 1] });
            state.controls.labels([{ position: state.position, text: scene.label(12.5), color: "#cc1a1a", scale: 2 }, { position: [0, -99, 0], text: "behind" }]);
            return view;
        };
        state.instances = () => { state.draw(); return scene.buffer(2, Float32Array).length / 16; };
        const modes = [{ frequency: 1.23456, real: [1, 0, 0, 0, 0, 0], damping: .05 }, { frequency: 2, real: [0, 1, 0, 0, 0, 0] }];
        // The scene takes a damping ratio for all modes or for none; the panel shows the ratio of each mode that has one.
        state.modes = modesPanel(document.body, scene.modes(modes.map(({ frequency, real }) => ({ frequency, real }))), modes);
        modesPanel(document.body, undefined, []);
        state.flexible = flexiblePanel(document.body, scene, () => calls.push(["flexible"]));
        state.flexible.showRange([-1, 1]);
        state.recorder = recorder(canvas);
        window.state = state;
        state.draw();
        return renderer.backend;
    });
    const read = work => page.evaluate(work);
    const calls = () => read(() => state.calls.splice(0));
    const canvas = page.locator("canvas");
    const press = async (...keys) => { for (const key of keys) await canvas.press(key); };

    // Keys of the panels and of the simulation.
    const shown = title => page.locator(`section[aria-label="${title}"]`).isVisible();
    assert.ok(await shown("Simulation") && await shown("Camera"));
    await press("n");
    assert.ok(await shown("Simulation") && !await shown("Camera"));
    await press("m");
    assert.ok(!await shown("Simulation"));
    await press("M", "n", "Space", "F6", "F7", "F7", "F8", "Escape");
    assert.ok(await shown("Simulation") && await shown("Camera"));
    assert.deepEqual(await calls(), [["flag"], ["matrices", false], ["matrices", true], ["matrices", false], ["archive"], ["quit"]]);
    await page.getByRole("button", { name: "Save image" }).click();
    assert.deepEqual(await calls(), [["image"]]);

    // Statistics.
    await read(() => state.controls.show({ time: 1.23456, contacts: 7, stepTime: .5 }));
    assert.equal(await page.locator("dl").innerText(), "Model time\n1.235 s\nCPU step\n0.500 ms\nContacts\n7");

    // Check boxes, lists and scales change the scene.
    const count = await read(() => state.instances());
    await page.getByText("Frames", { exact: true }).click();
    await page.getByLabel("Global frame").check();
    await page.getByLabel("Link frames").check();
    assert.equal(await read(() => state.instances()), count + 3);
    await page.getByText("Collision and contact").click();
    await page.getByLabel("Contact vectors").selectOption("force");
    await page.getByLabel("Link loads").selectOption("force");
    assert.equal(await read(() => state.instances()), count + 5);
    await read(() => { state.controls.set("contacts", "none"); state.controls.set("worldFrame", false); });
    assert.equal(await read(() => state.instances()), count + 3);
    assert.equal(await page.getByLabel("Global frame").isChecked(), false);

    // Mouse: a drag rotates, the wheel changes the distance and F4 turns the camera.
    const view = () => read(() => state.draw());
    const distance = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
    const start = await view();
    await page.mouse.move(320, 380);
    await page.mouse.down();
    await view();
    await page.mouse.move(400, 340, { steps: 2 });
    const turned = await view();
    await page.mouse.up();
    await view();
    assert.ok(distance(turned.eye, start.eye) > .5);
    assert.ok(Math.abs(distance(turned.eye, turned.target) - distance(start.eye, start.target)) < 1e-9);
    await page.mouse.wheel(0, 100);
    await page.waitForFunction(d => { const v = state.draw(); return Math.hypot(...v.eye) > d; }, distance(turned.eye, turned.target) + 1e-6);
    const still = await view();
    assert.deepEqual(await view(), still);
    await press("F4");
    assert.ok(distance((await view()).eye, still.eye) > .01);
    await press("F3");
    assert.deepEqual(await view(), await view());

    // Shift and the left button pick the box and move it to the pixel.
    const project = async p => page.evaluate(p => state.scene.project(state.draw(), [p], 640, 400)[0], p);
    const [x, y] = await project([0, 0, 0]);
    await calls();
    await page.keyboard.down("Shift");
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 60, y - 40);
    await page.mouse.up();
    await page.keyboard.up("Shift");
    const drag = (await calls()).filter(c => c[0] === "moved");
    assert.ok(drag.length === 3 && drag.every(c => c[1] === drag[0][1]) && drag[2][2] == null);
    const [u, v] = await project(drag[1][2]);
    assert.ok(Math.abs(u - x - 60) < 1e-6 && Math.abs(v - y + 40) < 1e-6);

    // A label is at the pixel of its point. A point behind the camera has none.
    const label = page.locator(".labels span");
    assert.equal(await label.count(), 1);
    assert.equal(await label.textContent(), "  12.5");
    const at = await label.boundingBox();
    assert.ok(Math.abs(at.x - u) < 1 && Math.abs(at.y - v) < 1);

    // Panels of the plugins.
    const modes = page.locator('section[aria-label="Modes"]');
    assert.equal(await modes.nth(1).innerText(), "Modes\n\nNo modes");
    assert.equal(await modes.first().locator("output").first().textContent(), "1.235");
    await modes.first().getByLabel("Mode", { exact: true }).fill("2");
    assert.deepEqual(await modes.first().locator("output").allTextContents(), ["2", "—"]);
    assert.equal(await read(() => state.modes.options.mode), 2);
    const flexible = page.locator('section[aria-label="Flexible bodies"]');
    const bar = flexible.locator(".color-bar"), note = flexible.locator("p");
    assert.ok(!await bar.isVisible() && !await note.isVisible());
    await flexible.getByLabel("Quantity").selectOption("vonMises");
    await flexible.getByLabel("Deformation scale").fill("5");
    await flexible.getByLabel("Automatic range").uncheck();
    await flexible.getByLabel("Minimum").fill("-2");
    assert.deepEqual(await read(() => state.flexible.options), { quantity: "vonMises", scale: 5, range: [-2, 1] });
    await read(() => state.flexible.showRange([-2, 1]));
    assert.ok(await bar.isVisible() && await note.isVisible());
    assert.deepEqual(await bar.locator("span").allTextContents(), ["-2.00", "-1.25", "-0.50", "0.25", "1.00"]);

    // A video of the canvas.
    const video = await read(async () => {
        await state.recorder.toggle();
        for (let i = 0; i < 10; i++) {
            state.draw();
            await new Promise(requestAnimationFrame);
        }
        const blob = await state.recorder.toggle();
        return [blob.size, blob.type];
    });
    assert.ok(video[0] > 100 && video[1].startsWith("video/"), String(video));
    if (process.argv[3]) await page.screenshot({ path: path.join(process.argv[3], "controls.png"), fullPage: true });

    // The keys of a vehicle camera.
    const vehicle = await page.evaluate(async () => {
        const { createControls } = await import("./controls.mjs");
        state.controls.dispose();
        const canvas = document.querySelector("canvas");
        const camera = state.scene.chaseCamera({ distance: 6, height: 1.5 });
        const controls = createControls({ parent: document.body, canvas, scene: state.scene, camera });
        const key = key => canvas.dispatchEvent(new KeyboardEvent("keydown", { key, bubbles: true }));
        const settle = () => { for (let i = 0; i < 400; i++) controls.update({}, .02); return controls.update({}, 0); };
        const views = [settle()];
        for (const keys of [["ArrowDown"], ["ArrowLeft"], ["4"], ["9"]]) { keys.forEach(key); views.push(settle()); }
        controls.dispose();
        return { views, panels: document.querySelectorAll(".controls,.labels").length };
    });
    const [first, zoomed, left, inside, same] = vehicle.views;
    assert.deepEqual([first.mode, inside.mode, vehicle.panels], ["chase", "inside", 0]);
    assert.ok(distance(zoomed.eye, zoomed.target) > distance(first.eye, first.target) + .01);
    assert.ok(Math.abs(left.eye[1]) > .1);
    assert.deepEqual(same, inside);
    assert.deepEqual(errors, []);
    console.log(`controls passed with ${backend}`);
}).catch(error => { console.error(error); process.exitCode = 1; });
