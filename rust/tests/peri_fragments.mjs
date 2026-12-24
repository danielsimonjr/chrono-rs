// Replay ChMatterPeriBB breakage and each subsequent loaded contact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-fragments.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
function scene(kind) {
    const base = kind === 1 ? 0.25 + 1 / 256 : 0.25;
    const nodes = (kind === 2 ? [-5 / 64, 5 / 64] : [0]).flatMap(x => [0, 1].map(i => ({
        position: [x, base + i * 5 / 32, 0], velocity: [0, i - 2, 0],
        volume: 1 / 512, boundary: true,
    })));
    return { nodes, horizon: 3 / 16, density: 512, young: 128, damping: 0, maxStretch: 0.02,
        contact: { radius: 1 / 16, friction: 0, restitution: 0.75, bounceThreshold: dt,
            recovery: 0, fragmentEnvelopes: [1 / 32, 1 / 128, 1 / 256], compiledQuirks: true },
        obstacles: [{ type: "box", position: [0, -1 / 8, 0], lengths: [2, 1 / 4, 2] }] };
}
let peak = 0;
for (const kind of [0, 1, 2]) {
    const sim = await createPeridynamics(wasm, scene(kind));
    const events = [];
    for (let step = 0; step <= 64; ++step) {
        const [id, i, mask, n, ...reference] = rows.shift();
        assert.equal(kind, id);
        assert.equal(step, i);
        if (step) assert.equal(sim.step(dt), step === 2 ? n / 2 : 0);
        const { nodes, bonds } = sim.state();
        assert.equal(nodes.length, n);
        assert.equal(bonds.reduce((bits, b) => b.broken ? bits : bits | (1 << (4 * b.a + b.b)), 0), mask);
        const hits = sim.impacts().sort((a, b) => a.a - b.a || a.b - b.b);
        if (hits.length) events.push(step);
        if (step === 19) {
            const state = sim.state();
            assert.throws(() => sim.step(dt, new Float64Array(3 * n).fill(1e50)), RangeError);
            assert.deepEqual(sim.state(), state);
            assert.deepEqual(sim.impacts(), hits);
        }
        const computed = [...nodes.flatMap(p => [...p.position, ...p.velocity]), hits.length,
            ...hits.flatMap(h => [h.a, h.b, -h.penetration, ...h.normal, ...h.impulse])];
        assert.equal(computed.length, reference.length, `scene ${kind}, step ${i}`);
        computed.forEach((v, j) => {
            peak = Math.max(peak, Math.abs(v - reference[j]));
            assert.ok(Math.abs(v - reference[j]) < 1e-10,
                `scene ${kind}, step ${i}, component ${j}, ${v} vs ${reference[j]}`);
        });
    }
    assert.deepEqual(events, kind === 1 ? [13, 19, 32, 33] : [13, 19, 32]);
}
assert.equal(rows.length, 0);
for (const bad of [null, [], [0, 0], [-1, 0, 0], [0, NaN, 0], [0, 0, 1 / 8], [1e30, 0, 0]]) {
    const options = scene(0);
    options.contact.fragmentEnvelopes = bad;
    await assert.rejects(createPeridynamics(wasm, options), RangeError);
}
console.log(`Peridynamic fragment replay, maximum absolute error ${peak}`);
