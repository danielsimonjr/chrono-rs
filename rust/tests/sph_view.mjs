// sphView and createSphRun().view through Wasm against sph-view.csv (src/tests/rust/sph-view.sh), the replay of
// sph_view.rs. Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphRun, fluidViewSettings, palettes, sphView } from "../web/chrono.mjs";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("./sph-view.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const kinds = ["sph", "wall", "rigid", "flex"];
// Bounds, with the largest measured error beside each.
const bounds = { position: 0, box: 1e-15, color: 5e-7 }; // 0, 8.9e-16, 1.5e-7
const errors = { position: 0, box: 0, color: 0 };
function near(kind, a, b) {
    assert.equal(a.length, b.length);
    a.forEach((v, i) => {
        errors[kind] = Math.max(errors[kind], Math.abs(v - b[i]));
        assert.ok(Math.abs(v - b[i]) <= bounds[kind], `${kind} ${v} ${b[i]}`);
    });
}
const compiled = { rigid: [.1, 1, .3], flex: [1, 1, .4] };
let markers = 0, boxes = 0, first;
for (let id = 0; id < 9; id++) {
    const own = rows.filter(r => r[0] === id), of = code => own.filter(r => r[1] === code).map(r => r.slice(2));
    const [s] = of(0);
    const state = { spacing: s[0], time: s[20], freeFlowDuration: s[21], domain: { min: s.slice(22, 25), max: s.slice(25, 28) },
        markers: Object.fromEntries(kinds.map((k, i) => [k, of(1).filter(r => r[0] === i).map(r => ({ position: r.slice(1, 4),
            velocity: r.slice(4, 7), density: r[7], pressure: r[8], viscosity: r[9] }))])),
        bodies: of(2).map(r => ({ position: r.slice(0, 3), min: r.slice(7, 10), max: r.slice(10, 13), tag: r[13] })) };
    const by = [null, "height", ["velocityX", "velocityY", "velocityZ", "velocity"][s[7]], "density", "pressure"][s[1]];
    const planes = of(3).map(r => ({ point: r.slice(0, 3), normal: r.slice(3, 6) }));
    const filter = k => s[k] === 0 ? null : { planes, mode: s[k] === 1 ? "any" : "all" };
    const options = { show: Object.fromEntries(kinds.map((k, i) => [k, s[32 + i] === 1])), colormap: palettes[s[9]],
        colors: id === 1 ? { wall: [.1, .2, .3], rigid: [.4, .5, .6], flex: [.7, .8, .9] } : compiled,
        color: by && { by, range: s.slice(2, 4), up: s.slice(4, 7), bimodal: s[8] === 1 },
        frame: s[12] ? { pos: s.slice(13, 16), rot: s.slice(16, 20) } : null, boxes: s[36] === 1 };
    // One mode for all planes: the SPH particles and the walls of a scene may need two images.
    const image = async (k, more = {}) => sphView(module, state, { ...options, ...more,
        visible: filter(k) && { ...filter(k), sph: k === 10, wall: k === 11 } });
    const [particles, walls] = [await image(10), await image(11)];
    first ??= { state, options };
    const clouds = [particles.clouds[0], walls.clouds[1], particles.clouds[2], particles.clouds[3]];
    for (const [k, count, radius, r, g, b, visible] of of(10)) {
        assert.deepEqual([clouds[k].kind, clouds[k].particles.length, clouds[k].radius, clouds[k].visible], [kinds[k], count, radius, visible === 1]);
        if (k > 0 || !by) for (const p of clouds[k].particles) assert.deepEqual(p.color, [r, g, b]);
    }
    for (const r of of(12)) {
        const p = clouds[r[0]].particles[r[1]];
        near("position", p.pose.position, r.slice(2, 5));
        assert.equal(p.visible, r[5] === 1);
        if (r[6] >= 0) near("color", p.color, r.slice(6, 9));
        markers++;
    }
    const [bar] = of(11);
    assert.deepEqual(particles.colorBar, bar ? { range: bar.slice(0, 2), colormap: palettes[bar[2]], bimodal: bar[3] === 1,
        title: String.fromCharCode(...bar.slice(4)) } : null);
    const stages = [[0, { frame: null }], [1, {}], [2, { boxVisibility: [{ tag: 8, visible: false }] }],
        [3, { boxVisibility: [{ tag: 8, visible: false }, { tag: -1, visible: true }] }]];
    for (const [stage, more] of stages) {
        const list = (await image(10, more)).boxes, expected = of(14).filter(r => r[0] === stage);
        assert.equal(list.length, expected.length);
        list.forEach((b, i) => {
            const r = expected[i];
            assert.deepEqual([b.tag, b.visible, b.color], [r[1], r[15] === 1, r.slice(12, 15)]);
            near("box", [...b.pose.position, ...b.scale, ...b.pose.rotation], r.slice(2, 12));
            boxes++;
        });
    }
}
assert.deepEqual([markers, boxes], [319, 108]);

// The documented defaults, callbacks of the caller, and rejected input.
const plain = await sphView(module, first.state);
assert.deepEqual(plain.clouds.map(c => [c.visible, c.particles[0].color.map(v => Math.round(100 * v))]),
    [[true, [10, 40, 65]], [false, [65, 30, 3]], [true, [10, 60, 30]], [true, [40, 10, 65]]]);
assert.ok(plain.boxes.every(b => !b.visible) && plain.colorBar === null);
const own = await sphView(module, first.state, { color: n => [n % 2, 0, 0], visible: { sph: n => n > 1, wall: (n, p) => p[0] > 0 } });
assert.deepEqual(own.clouds[0].particles[3].color, [1, 0, 0]);
assert.deepEqual(own.clouds[0].particles.slice(0, 3).map(p => p.visible), [false, false, true]);
assert.ok(own.clouds[1].particles.every(p => p.visible === p.pose.position[0] > 0));
const plane = { point: [0, 0, 0], normal: [0, 0, 1] };
for (const options of [{ color: { by: "speed" } }, { color: { by: "pressure", range: [0, 1], bimodal: true } }, { color: { by: "density", range: [0, NaN] } },
    { colormap: "None" }, { visible: { planes: Array(65).fill(plane) } }, { visible: { planes: [{ ...plane, normal: [0, 1] }] } }, { show: { fluid: true } },
    { frame: { pos: [NaN, 0, 0] } }, { visible: { planes: [plane], mode: "none" } }, { color: { by: "height", range: [0, 1], up: [1e300, 0, 0] } }]) {
    await assert.rejects(sphView(module, first.state, options), JSON.stringify(options));
}
assert.ok(await sphView(module, first.state, { visible: { planes: Array(64).fill(plane) } }));
for (const change of [{ spacing: 0 }, { time: NaN }, { domain: { min: [0, 0, 0], max: [-1, 1, 1] } }]) {
    await assert.rejects(sphView(module, { ...first.state, ...change }));
}
// The largest set of markers of a Wasm instance.
const many = Array.from({ length: 2 ** 15 }, (_, i) => ({ position: [i, 0, 0] }));
const full = await sphView(module, { ...first.state, markers: { sph: many } });
assert.equal(full.clouds[0].particles.length, 2 ** 15);
assert.ok(full.memoryBytes < 96 * 2 ** 20, `${full.memoryBytes}`);
await assert.rejects(sphView(module, { ...first.state, markers: { sph: [...many, many[0]] } }));
// The counts of planes and box settings against the values that are there: 6 n and 2 n would wrap to a small number.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const call = (planes, settings, more = []) => {
        const values = new Float64Array([...Array(41).fill(0), ...more, 1, ...Array(13).fill(0)]);
        values.set([1], 22);
        values.set([1], 25);
        values.set([1], 32);
        values.set([planes, settings], 39);
        const at = w.mesh_values(values.length) >>> 0;
        new Float64Array(w.memory.buffer, at, values.length).set(values);
        return w.sph_view(false);
    };
    assert.equal(call(0, 0), 9 + 15);
    assert.equal(call(0, 1, [3, 1]), 9 + 15);
    for (const [planes, settings] of [[0, 2 ** 31], [2 ** 32, 0], [715827883, 0], [0, 2 ** 31 + 1], [2 ** 31, 0], [0, 1], [1, 0]]) {
        assert.equal(call(planes, settings, planes === 715827883 || settings === 2 ** 31 + 1 ? [0, 0] : []), 0, `${planes} ${settings}`);
    }
    const settings = Array.from({ length: 2 ** 18 }, (_, i) => [i, i % 2]).flat();
    assert.equal(call(0, 2 ** 18, settings), 9 + 15);
}

// Settings of a simulation file against Settings and PrintInfo of the C++.
const model = "chrono-version: 11.0\nmodel:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  fluid_domain:\n    dimensions: [1, 1, 1]\n";
const catalog = { "m.yaml": model, "s.yaml": "chrono-version: 11.0\n" };
const simulation = block => `chrono-version: 11.0\ntype: SPH\nmodel: m.yaml\nsolver: s.yaml\n${block && "visualization:\n" + block.replace(/^(?=.)/gm, "  ")}`;
const chars = r => String.fromCharCode(...r.slice(2));
const settingsOf = (code, id) => rows.find(r => r[0] === code && r[1] === id);
for (let id = 0; id < 6; id++) {
    const { options, text } = await fluidViewSettings(module, "sph", "x/sim.yaml", simulation(chars(settingsOf(23, id))), catalog);
    const r = settingsOf(21, id).slice(2);
    // The schema documents walls that are shown and the map JET; the C++ hides the walls and takes FAST.
    if (id !== 1) assert.equal(options.show.wall, true);
    assert.deepEqual([options.show.sph, id !== 1 ? false : options.show.wall, options.show.rigid, options.show.flex, options.boxes].map(Number), r.slice(0, 5));
    assert.equal(options.colormap, id < 2 ? "Jet" : palettes[r[5]]);
    const printed = chars(settingsOf(22, id));
    assert.equal(id === 1 ? text : text.replace(/(BCE boundary: +)1/, "$10"), printed);
    assert.equal(options.color.by, ["none", "none", "height", "velocity", "density", "pressure"][id]);
    assert.equal(options.visible?.planes.length ?? 0, [0, 0, 0, 1, 2, 1][id]);
    assert.equal((await sphView(module, first.state, options)).clouds.length, 4);
}
await assert.rejects(fluidViewSettings(module, "sph", "x/sim.yaml", simulation("color_map:\n  type: SPEED\n"), catalog), Error);
await assert.rejects(fluidViewSettings(module, "vsg", "x/sim.yaml", simulation(""), catalog), RangeError);

// The view of a running system goes into the scene of the renderer.
const run = await createSphRun(module, { spacing: 0.05, h: 0.06, integrator: "rk2", box: { size: [0.2, 0.2, 0.2], sides: 47 },
    bodies: [{ pos: [0, 0, 0.5], shapes: [{ kind: "sphere", radius: 0.1 }] }] });
run.setActiveDomainBody(0, { min: [-0.5, -0.5, -0.6], max: [0.5, 0.5, 0.4] });
run.setFreeFlowDuration(1.5e-4);
const { markers: all, fluid, wall } = run.state();
const drawn = run.view({ show: { wall: true }, boxes: true, color: { by: "pressure", range: [0, 2000] } });
assert.deepEqual(drawn.clouds.map(c => c.particles.length), [fluid, wall, all.length - fluid - wall, 0]);
drawn.clouds.flatMap(c => c.particles).forEach((p, i) => assert.deepEqual(p.pose.position, all[i].position.map(Math.fround)));
assert.deepEqual(drawn.boxes.map(b => [b.tag, b.visible]), [[-1, true], [0, false]]);
near("box", drawn.boxes[1].pose.position, [0, 0, 0.4]);
near("box", drawn.boxes[1].scale, [0.5, 0.5, 0.5]);
run.step(1e-4);
run.step(1e-4);
assert.ok(run.view({ boxes: true }).boxes.every(b => b.visible));
assert.throws(() => run.view({ colormap: "None" }), RangeError);
const scene = await createRenderScene(module);
const material = scene.material({});
for (const { particles, radius } of drawn.clouds.filter(c => c.particles.length)) {
    assert.ok(radius > 0);
    scene.setParticles(scene.shape("sphere", [1], material, {}), particles);
}

console.log(`sph view: ${markers} markers, ${boxes} boxes, errors ${JSON.stringify(errors)}, ${(full.memoryBytes / 2 ** 20).toFixed(1)} MiB`);
