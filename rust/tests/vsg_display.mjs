// Cameras, symbols and element meshes of the Wasm module against vsg-display.csv.
// node rust/tests/vsg_display.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const text = await readFile(new URL("vsg-display.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
const scene = await createRenderScene(module);
const distance = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
const pose = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
let largest = 0;

// The camera of a vehicle.
const half = .05, driver = { position: [.4, .3, .9], rotation: [Math.cos(half), 0, 0, Math.sin(half)] };
const chase = scene.chaseCamera({ target: [.2, 0, .5], driver, distance: 6, height: 1.5 });
const modes = ["chase", "follow", "track", "inside", "free", "fixed"];
for (const r of rows.filter(r => r[0] === 0)) {
    const operations = [() => {}, chase.zoom, chase.turn, chase.raise, i => chase.mode(modes[i]), chase.angle];
    operations[r[1]](r[2]);
    const c = chase.update(pose(r.slice(3)), .02);
    largest = Math.max(largest, distance(c.eye, r.slice(10, 13)), distance(c.target, r.slice(13)));
}
console.log(`chase camera: ${largest} m`);
assert.ok(largest < 1e-12);
chase.fix([1, 2, 3], [0, 0, 0]);
assert.deepEqual(chase.update(undefined, 0), { eye: [1, 2, 3], target: [0, 0, 0], up: [0, 0, 1], mode: "fixed" });
assert.throws(() => chase.mode("side"));
assert.throws(() => chase.update(undefined, -1));
// SetMultLimits: with the upper limit 1.015 five zoom steps end where two steps of the default
// limits end; a third step moves the camera. The module holds one chase camera at a time.
{
    const eye = (limits, steps) => {
        const camera = scene.chaseCamera({ target: [.2, 0, .5], driver, distance: 6, height: 1.5 });
        if (limits) camera.setMultLimits(...limits);
        for (let i = 0; i < steps; ++i) camera.zoom(1);
        let c;
        for (let i = 0; i < 400; ++i) c = camera.update(pose([0, 0, 0, 1, 0, 0, 0]), .02);
        return c.eye;
    };
    const [a, b, c] = [eye([.5, 1.015], 5), eye(undefined, 2), eye(undefined, 3)];
    assert.deepEqual(a, b);
    assert.ok(distance(b, c) > 1e-3);
    // The lower limit 0.985 ends at the inside view after two steps, as 1 / 1.01^2 is below it.
    const near = limits => {
        const camera = scene.chaseCamera({ target: [.2, 0, .5], driver, distance: 6, height: 1.5 });
        if (limits) camera.setMultLimits(...limits);
        camera.zoom(-1);
        camera.zoom(-1);
        let c;
        for (let i = 0; i < 400; ++i) c = camera.update(pose([0, 0, 0, 1, 0, 0, 0]), .02);
        return c.eye;
    };
    assert.ok(distance(near([.985, 10]), near()) > 1);
    const camera = scene.chaseCamera({ target: [.2, 0, .5], driver, distance: 6, height: 1.5 });
    assert.throws(() => camera.setMultLimits(NaN, 1));
}

// The camera of the mouse.
largest = 0;
const keys = ["ArrowUp", "ArrowDown", "ArrowRight", "ArrowLeft", "PageUp", "PageDown"];
let orbit;
for (const [kind, operation, a, b, ...expected] of rows) {
    if (kind !== 1) continue;
    if (operation === 0) orbit.pointer(a, b);
    if (operation === 1) orbit.button(a, b);
    if (operation === 2) orbit.wheel(a);
    if (operation === 3) orbit.key(keys[a], b);
    if (operation === 4) orbit = scene.orbitCamera({ eye: a ? [3, 2, -4] : [3, -4, 2], target: [.5, .2, .3], yUp: !!a, moveSpeed: .05 });
    const c = orbit.update();
    largest = Math.max(largest, distance([...c.eye, ...c.target, ...c.up], expected));
}
console.log(`mouse camera: ${largest} m`);
assert.ok(largest < 2e-5);
assert.equal(orbit.key("KeyA", true), false);
assert.throws(() => scene.orbitCamera({ eye: [0, 0, 0] }));

// Segments between points: the instance matrix takes the unit segment to both points.
const white = scene.material({ shading: "unlit" });
const unit = scene.lines([0, -.5, 0, 0, .5, 0, 1, 1, 1, 1, 1, 1]);
const object = scene.object(unit, white);
for (const r of rows.filter(r => r[0] === 2)) {
    const from = r.slice(1, 4), to = r.slice(4, 7);
    scene.segments(object, [{ from, to, radius: .5 }]);
    scene.pack({ width: 64, height: 64, camera: { eye: [0, -1, 0] } });
    // Three rows of a matrix.
    const m = scene.buffer(2, Float32Array);
    const end = s => [0, 1, 2].map(i => m[4 * i + 3] + s * m[4 * i + 1]);
    const error = Math.max(distance(end(-.5), from), distance(end(.5), to));
    assert.ok(error < 1e-6, `segment ${from} ${to}: ${error}`);
}

// Element meshes. A scene mesh has three vertices for each triangle.
const names = ["none", "surface", "contactSurfaces", "loadSurfaces", "displacement", "displacementX", "displacementY", "displacementZ",
    "speed", "speedX", "speedY", "speedZ", "acceleration", "accelerationX", "accelerationY", "accelerationZ",
    "strainVonMises", "stressVonMises", "strainHydrostatic", "stressHydrostatic", "beamMx", "beamMy", "beamMz", "beamTx", "beamTy", "beamTz"];
const nodes = rows.filter(r => r[0] === 11).map(r => ({
    position: r.slice(1, 4), reference: r.slice(4, 7), speed: r.slice(7, 10), acceleration: r.slice(10, 13), field: r[13],
}));
const cases = [];
for (const [kind, ...v] of rows) {
    const c = cases.at(-1), last = c?.elements.at(-1);
    if (kind === 10) cases.push({ settings: v, elements: [], vertices: [], triangles: [] });
    if (kind === 12) c.elements.push({ type: "tetrahedron", nodes: v.slice(0, 4), values: v.slice(4) });
    if (kind === 13) c.elements.push({ type: "hexahedron", nodes: v });
    if (kind === 14) c.elements.push({ type: "beam", frames: [], values: [], section: v[0] ? { size: [v[1], v[2]] } : { radius: v[1], resolution: v[2] } });
    if (kind === 15) { last.frames.push(pose(v)); last.values.push(v[7]); }
    if (kind === 16) c.elements.push({ type: "shell", triangle: !!v[0], resolution: v[1], points: [], values: [] });
    if (kind === 17) { last.points.push(v.slice(0, 3)); last.values.push(v[3]); }
    if (kind === 20) c.vertices.push(v);
    if (kind === 21) c.triangles.push(v);
}
assert.equal(cases.length, 23);
const error = [0, 0];
let triangles = 0;
for (const { settings: s, elements, vertices, triangles: faces } of cases) {
    const target = await createRenderScene(module);
    const options = {
        nodes, elements, data: names[s[0]], smooth: !!s[1], shrink: s[2], undeformed: !!s[3], range: [s[4], s[5]],
        colormap: target.layout.colormaps[s[6]], color: s.slice(7),
    };
    const mesh = target.elements(options);
    assert.equal(target.elements(options, mesh), mesh);
    const data = target.buffer(6, Float32Array);
    assert.equal(data.length, 36 * faces.length);
    faces.forEach((t, k) => [0, 1, 2].forEach(j => {
        const at = 12 * (3 * k + j), v = vertices[t[j]];
        error[0] = Math.max(error[0], distance(Array.from(data.subarray(at, at + 3)), v.slice(0, 3)));
        error[1] = Math.max(error[1], distance(Array.from(data.subarray(at + 8, at + 11)), v.slice(3)));
    }));
    triangles += faces.length;
}
console.log(`elements: ${triangles} triangles, position ${error[0]} m, color ${error[1]}`);
assert.ok(error[0] < 2e-6 && error[1] < 2e-7);
assert.throws(() => scene.elements({ nodes, elements: [{ type: "tetrahedron", nodes: [0, 1, 2, 99] }] }));
assert.throws(() => scene.elements({ nodes, elements: [], data: "color" }));

// Symbols, labels and image files.
const contact = { points: [[0, 0, 0], [0, 0, .1]], distance: -.1, force: [10, 3, 4], torque: [1, 0, 2] };
const link = { frames: [{}, { position: [1, 0, 0] }], force: [3, 0, 4], torque: [0, -2, 0] };
const system = { bodies: [{ pose: {} }, { pose: {}, fixed: true }], links: [link], contacts: [contact] };
const count = () => { scene.pack({ width: 64, height: 64 }); return scene.buffer(2, Float32Array).length / 16; };
const before = count();
scene.symbols(system, { frames: { world: 1, body: 1, com: 1, link1: 1, link2: 1 }, comSymbol: .1, contacts: "force", linkScale: 1 });
assert.equal(count() - before, 8);
scene.symbols(system);
assert.equal(count(), before);
assert.throws(() => scene.symbols(system, { frames: { wheel: 1 } }));
assert.deepEqual(scene.contactValues([contact], "tangentForce"), [5]);
assert.deepEqual(scene.linkValues([link, link], "torqueY"), [-2, -2]);
assert.throws(() => scene.linkValues([link], "torqueW"));
assert.equal(scene.label(123456), " 1.23e+05");
assert.deepEqual(scene.legend(-4, 1000, true), ["-4.00", "-2.00", "0.00", "5.0e+02", "1.0e+03"]);
assert.throws(() => scene.legend(1, 1));
const png = scene.png({ width: 1, height: 1, data: [255, 0, 0, 255] });
assert.equal(Buffer.from(png).toString("latin1", 1, 4), "PNG");
assert.throws(() => scene.png({ width: 2, height: 1, data: [0, 0, 0, 0] }));
// The largest image (4 MiB of RGBA8) encodes below 96 MiB of memory; one row more is refused.
{
    const noise = new Uint8Array(1 << 22).map((_, i) => (i * 2654435761) >>> 24);
    const file = scene.png({ width: 1024, height: 1024, data: noise });
    assert.equal(Buffer.from(file).toString("latin1", 1, 4), "PNG");
    assert.throws(() => scene.png({ width: 1024, height: 1025, data: new Uint8Array(1024 * 1025 * 4) }));
    assert.throws(() => scene.png({ width: 1, height: (1 << 20) + 1, data: new Uint8Array(4 * ((1 << 20) + 1)) }));
    assert.ok(scene.memoryBytes() < 96 << 20, `${scene.memoryBytes()}`);
}
const camera = { eye: [0, -5, 0] };
const [[x, y]] = scene.project(camera, [[.5, 0, .3]], 200, 100);
assert.ok(distance(scene.dragPoint(camera, x, y, 200, 100, [0, 0, 0]), [.5, 0, .3]) < 1e-12);
console.log("vsg_display passed");
