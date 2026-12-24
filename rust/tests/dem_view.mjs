// dem.view through Wasm: the network of a real step follows the rules of
// UpdateNetwork (replayed natively against dem-view.csv) for the contacts of
// the step, and its result feeds createRenderScene.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createColormap, createDem } from "../web/chrono.mjs";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const f = Math.fround, single = v => v.map(f);
const norm = v => { const [x, y, z] = single(v); return f(Math.sqrt(f(f(f(x * x) + f(y * y)) + f(z * z)))); };
const material = { young: 1e6, poisson: 0.3, restitution: 0.5 };
const particles = [];
for (let i = 0; i < 27; i++) {
    particles.push({ position: [i % 3, Math.floor(i / 3) % 3, Math.floor(i / 9)].map(k => 0.49 + 0.985 * k),
        velocity: [0.1 * (i % 4), -0.2 * (i % 3), 0.05 * i] });
}
const sim = await createDem(module, { radius: 0.5, mass: 2, min: [0, 0, 0], max: [5, 5, 5],
    material, friction: { coefficient: 0.4, mode: "multi" }, particles });
const missing = sim.view({ network: {} }).network;
assert.deepEqual([missing.available, missing.contacts, missing.segments.length], [false, 0, 0]);
assert.deepEqual(missing.options.range, [0, 1]);
sim.setRecordingContactInfo(true);
await sim.step(1e-5, 20);

const contacts = sim.contacts().sort((a, b) => a.particle - b.particle || a.boundary - b.boundary || a.partner - b.partner);
const position = i => single(sim.particle(i).position);
const forces = contacts.map(c => norm(c.normalForce));
const mean = forces.reduce((a, b) => a + b) / forces.length;
let compared = 0;
for (const coloring of ["normalForce", "coulombRatio", "tangentialDisplacement"]) {
    const { network, particles } = sim.view({ particles: null, network: { coloring, threshold: 0.9, relativeThreshold: true,
        radiusScale: { radius: [0.01, 0.1], force: [mean, 2 * mean] } } });
    assert.deepEqual(particles, []);
    const kept = contacts.filter((_, i) => forces[i] > 0 && forces[i] > 0.9 * mean);
    assert.ok(kept.length > 10 && kept.length < contacts.length);
    assert.deepEqual([network.contacts, network.drawn, network.dropped, network.available], [contacts.length, kept.length, 0, true]);
    kept.forEach((c, i) => {
        const s = network.segments[i], n = norm(c.normalForce), p = position(c.particle);
        const scale = f(0.5 / n);
        const end = c.boundary ? p.map((x, k) => f(x - f(f(c.normalForce[k]) * scale))) : position(c.partner);
        assert.deepEqual([s.from, s.to], [p, end]);
        const value = { normalForce: n, coulombRatio: norm(c.tangentialForce) / (f(0.4) * n),
            tangentialDisplacement: norm(c.tangentialDisplacement) }[coloring];
        assert.equal(s.value, f(value));
        assert.equal(s.radius, f(0.01 + Math.min(1, Math.max(0, (n - mean) / (2 * mean - mean))) * (0.1 - 0.01)));
        compared++;
    });
    assert.equal(f(network.options.range[1]), coloring === "coulombRatio" ? 1 : Math.max(...network.segments.map(s => s.value)));
}
assert.ok(compared > 100);
assert.equal(sim.view({ network: { capacity: 5 } }).network.dropped, contacts.length - 5);
assert.equal(sim.view({ network: { visible: false } }).network.contacts, 0);

// Grains: colors, visibility and region.
const jet = await createColormap(module);
const speeds = sim.view({ particles: { color: { by: "velocity", range: [0, 2] } } }).particles;
const hex = c => c.reduce((n, v) => 256 * n + Math.round(255 * v), 0);
speeds.forEach((p, i) => {
    assert.deepEqual(p.pose.position, position(i));
    assert.equal(hex(p.color), jet("Jet", norm(sim.particle(i).velocity) / 2));
    assert.ok(p.visible);
});
const heights = sim.view({ particles: { color: { by: "height", range: [0, 3] }, colormap: "Viridis" } }).particles;
heights.forEach((p, i) => assert.equal(hex(p.color), jet("Viridis", position(i)[2] / 3)));
const slab = { point: [0, 0, 0.5], normal: [0, 0, 3], halfThickness: 0.4 };
const some = sim.view({ particles: { color: n => [n / 27, 0, 0], visible: n => n !== 4 }, region: { slab, particles: true } }).particles;
some.forEach((p, i) => {
    assert.equal(p.visible, i < 9 && i !== 4);
    assert.deepEqual(p.color, [i / 27, 0, 0]);
});
const open = sim.view({ region: { slab } }).particles;
assert.ok(open.every(p => p.visible && p.color.every((v, k) => v === f([.1, .4, .65][k]))));
const cut = sim.view({ network: {}, region: { slab, box: { min: [0, 0, 0], max: [1, 1, 1] } } }).network;
assert.ok(cut.drawn > 0 && cut.drawn < contacts.length);

// The result goes into a scene.
const scene = await createRenderScene(module);
const both = sim.view({ network: { ramp: [[0, 0, 1], [1, 0, 0]], lines: true } });
const net = scene.forceNetwork({ capacity: 1000 });
const shown = net.set(both.network.segments, both.network.options);
assert.deepEqual(shown, { shown: contacts.length, dropped: 0, totalDropped: 0 });

for (const bad of [{ network: { coloring: "x" } }, { network: { colormap: "x" } }, { network: { threshold: NaN } },
    { network: { range: [0] } }, { network: { capacity: -1 } }, { region: { slab: { ...slab, normal: [0, 0, 0] } } },
    { particles: { color: { by: "x" } } }, { particles: { colormap: "x" } }, { particles: { visible: 1 } },
    { particles: { color: { by: "velocity", range: [0, 1], component: "w" } } }, { region: { particles: 1 } }]) {
    assert.throws(() => sim.view(bad), RangeError, JSON.stringify(bad));
}
console.log(`dem_view.mjs: ${compared} segments`);
