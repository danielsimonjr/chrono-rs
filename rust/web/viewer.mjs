import { colorBar, createControls, recorder, symbolOptions } from "./controls.mjs";
import { panel } from "./panel.mjs";
import { createRenderer } from "./render-gpu.mjs";
import { createRenderScene } from "./render.mjs";

const $ = name => document.querySelector(name);
const canvas = $("canvas");
const error = e => { $("#error").textContent = e.message; };
const HOME = { eye: [1.6, -2.5, 1.5], target: [0, 0, -.12] };
/** Vertical displacement in m of the last color. */
const LIMIT = .3;

function download(blob, name) {
    const link = Object.assign(document.createElement("a"), { href: URL.createObjectURL(blob), download: name });
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 10000);
}

async function start() {
    const response = await fetch("./chrono_rs.wasm");
    if (!response.ok) throw new Error("Place chrono_rs.wasm next to index.html and serve over HTTP.");
    const module = await WebAssembly.compile(await response.arrayBuffer());
    const scene = await createRenderScene(module);
    const renderer = await createRenderer(scene, { canvas, samples: 4 });
    renderer.lost.then(message => error(new Error(`The GPU context is lost. Reload the page. ${message}`)));
    let { shell, vertices, indices } = await panel(module);
    const triangles = Array.from({ length: indices.length / 3 }, (_, i) => indices.slice(3 * i, 3 * i + 3));

    // An inner edge belongs to two triangles, one for each direction.
    const directed = new Set(triangles.flatMap(([a, b, c]) => [`${a} ${b}`, `${b} ${c}`, `${c} ${a}`]));
    const boundary = (a, b) => !directed.has(`${b} ${a}`);

    // The surface has the colors of the palette without light, so they agree with the color bar.
    let surface, edges, object, lines;
    const palette = $("#palette"), bar = colorBar($("#scale"), scene);
    for (const name of scene.layout.colormaps) palette.add(new Option(name, name));
    palette.value = "Viridis";
    function shape() {
        const nodes = vertices.map((_, i) => shell.node(i).position);
        const rgb = nodes.map(p => scene.color(palette.value, Math.min(1, Math.abs(p[2]) / LIMIT))
            .match(/[0-9a-f]{2}/g).map(v => parseInt(v, 16) / 255));
        const positions = new Float32Array(nodes.flat());
        const normals = new Float32Array(positions.map((_, i) => Number(i % 3 === 2)));
        const colors = new Float32Array(rgb.flatMap(c => [...c, 1]));
        const segments = triangles.flatMap(t => t.flatMap((a, i) => {
            const b = t[(i + 1) % 3];
            return a < b || boundary(a, b) ? [...nodes[a], ...nodes[b], ...rgb[a].map(v => .56 * v), ...rgb[b].map(v => .56 * v)] : [];
        }));
        if (surface === undefined) {
            surface = scene.mesh({ positions, normals, colors, indices: new Uint32Array(indices) });
            edges = scene.lines(segments);
            object = scene.object(surface, scene.material({ shading: "unlit" }), { doubleSided: true });
            lines = scene.object(edges, scene.material({ shading: "unlit" }));
        } else {
            scene.updateMesh(surface, { positions, normals, colors });
            scene.updateLines(edges, segments);
        }
        $("#time").value = shell.time.toFixed(3) + " s";
        $("#height").value = (1000 * nodes[(nodes.length - 1) / 2][2]).toFixed(2) + " mm";
        dirty = true;
    }

    let dirty = true, running = false, last = "", images = 0, frames = 0, since = performance.now(), wall = 0, simulated = 0;
    const camera = scene.orbitCamera(HOME), video = recorder(canvas);
    const settings = view => ({
        width: canvas.width, height: canvas.height, camera: view, background: [.957, .965, .973],
    });
    const controls = createControls({
        parent: $("#panels"), canvas, scene, camera,
        actions: {
            quit: () => toggle(false),
            flag: () => toggle(!running),
            async image() {
                const image = await renderer.render(settings(controls.update()), { read: true });
                download(new Blob([scene.png(image)], { type: "image/png" }), `img_${String(images++).padStart(5, "0")}.png`);
            },
            async record() {
                const blob = await video.toggle();
                if (blob) download(blob, "chrono.webm");
            },
        },
        changed() {
            const { meshes } = controls.options;
            scene.setObject(object, { visible: meshes });
            scene.setObject(lines, { visible: meshes });
            scene.symbols({}, symbolOptions(controls.options, .5));
            dirty = true;
        },
    });
    controls.element.hidden = true;

    function toggle(on) {
        running = on;
        $("#play").textContent = on ? "Pause" : "Play";
        $("#step").disabled = on;
    }
    function advance(n) {
        try {
            for (let i = 0; i < n; i++) shell.step(.001);
            simulated += .001 * n;
            shape();
        } catch (e) { toggle(false); error(e); }
    }
    function draw() {
        const ratio = Math.min(devicePixelRatio, 2);
        const width = Math.round(canvas.clientWidth * ratio), height = Math.round(canvas.clientHeight * ratio);
        const view = controls.update(), next = JSON.stringify([view, width, height]);
        if (!dirty && next === last) return;
        Object.assign(canvas, canvas.width !== width || canvas.height !== height ? { width, height } : {});
        renderer.render(settings(view));
        [dirty, last] = [false, next];
        frames++;
    }
    palette.onchange = () => {
        bar.show({ low: 0, high: 100 * LIMIT, colormap: palette.value });
        shape();
    };
    $("#play").onclick = () => toggle(!running);
    $("#step").onclick = () => advance(1);
    $("#reset").onclick = async () => {
        toggle(false);
        shell = (await panel(module)).shell;
        $("#error").textContent = "";
        shape();
    };
    $("#view").onclick = () => camera.set(HOME.eye, HOME.target);
    $("#show").onclick = () => { controls.element.hidden = !controls.element.hidden; };
    // Start paused near maximum deflection so the initial surface is inspectable.
    advance(220);
    palette.onchange();
    $("#backend").textContent = `WebAssembly · ${renderer.backend === "webgpu" ? "WebGPU" : "WebGL 2"}`;
    simulated = 0;
    function frame(now) {
        if (running) advance(3);
        draw();
        const elapsed = (now - since) / 1000;
        if (elapsed > .5) {
            wall += elapsed;
            controls.show({
                time: shell.time, wallTime: wall, realTimeFactor: simulated ? elapsed / simulated : 0,
                fps: frames / elapsed, meshes: 1, states: 6 * vertices.length,
            });
            [frames, simulated, since] = [0, 0, now];
        }
        requestAnimationFrame(frame);
    }
    requestAnimationFrame(frame);
}
start().catch(error);
