// Replay rust/tests/tdpf-state-space.csv through Wasm with the scenes, samples and tolerances of
// tdpf_state_space.rs: the fitted pairs (R² to 1e-10) and the loads to 1e-11 of the largest load
// of the body and step, with compiledQuirks (every fit kept, as compiled). Then the documented
// threshold, the rejections and the memory of the largest fit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const file = async name => new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${name}`)));
const sphere = await file("sphere_5.0/sphere.h5");
const oswec = await file("oswec/oswec.h5");
const rows = (await readFile(here("tdpf-state-space.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const R2 = 1e-10, LOAD = 1e-11;

const scenes = [
    [sphere, 1, { radiation: { method: "state_space" } }],
    [sphere, 1, { seaState: { type: "regular", amplitude: 1.5, omega: 2 * Math.PI / 5 },
        radiation: { method: "state_space", maxOrder: 6, maxHankelSize: 120, r2NumSamples: 30 } }],
    [oswec, 2, { radiation: { method: "state_space" } }],
];
const withQuirks = (o, quirks) => ({ ...o, compiledQuirks: quirks });

// ChQuaternion::SetFromCardanAnglesXYZ.
function cardan([x, y, z]) {
    const [t0, t1, t2, t3, t4, t5] = [Math.cos(z / 2), Math.sin(z / 2), Math.cos(x / 2), Math.sin(x / 2), Math.cos(y / 2), Math.sin(y / 2)];
    return [t0 * t2 * t4 + t1 * t3 * t5, t0 * t3 * t4 - t1 * t2 * t5, t0 * t2 * t5 + t1 * t3 * t4, t1 * t2 * t4 - t0 * t3 * t5];
}
function prescribed(cg, body, t) {
    const p = 0.7 * body;
    return {
        position: [cg[0] + 0.3 * Math.sin(0.7 * t + p), cg[1] + 0.2 * Math.sin(0.5 * t + 0.3), cg[2] + 0.5 * Math.sin(1.1 * t + p)],
        rotation: cardan([0.05 * Math.sin(0.9 * t + p), 0.04 * Math.sin(0.6 * t + 0.2 + p), 0.1 * Math.sin(0.3 * t)]),
        velocity: [0.21 * Math.cos(0.7 * t + p), 0.1 * Math.cos(0.5 * t + 0.3), 0.55 * Math.cos(1.1 * t + p)],
        angularVelocity: [0.045 * Math.cos(0.9 * t + p), 0.024 * Math.cos(0.6 * t + 0.2 + p), 0.03 * Math.cos(0.3 * t)],
    };
}

let worstR2 = 0, worstLoad = 0, fits = 0, loads = 0, memory = 0;
for (const [index, [bytes, bodies, options]] of scenes.entries()) {
    const m = await createTdpfHydro(module, bytes, bodies, withQuirks(options, true));
    memory = Math.max(memory, m.memoryBytes());
    const mine = rows.filter(r => r[1] === index);
    const fitted = mine.filter(r => r[0] === 0);
    const pairs = m.stateSpacePairs();
    assert.equal(pairs.length, fitted.length, `scene ${index} pairs`);
    fitted.forEach((r, k) => {
        assert.deepEqual([pairs[k].i, pairs[k].j], [r[2], r[3]], `scene ${index} pair ${k}`);
        assert.ok(pairs[k].modes >= 1 && pairs[k].modes <= r[4], `scene ${index} pair ${k} modes`);
        worstR2 = Math.max(worstR2, Math.abs(pairs[k].r2 - r[5]));
        assert.ok(Math.abs(pairs[k].r2 - r[5]) <= R2, `scene ${index} pair ${k}: r2 ${pairs[k].r2} vs ${r[5]}`);
        fits++;
    });
    const printed = mine.filter(r => r[0] === 1);
    const last = printed.at(-1)[2];
    const cg = m.equilibrium();
    for (let step = 0; step <= last; step++) {
        const t = step * 0.1;
        const at = printed.filter(r => r[2] === step);
        const states = at.length === bodies
            ? at.map(r => ({ position: r.slice(5, 8), rotation: r.slice(8, 12), velocity: r.slice(12, 15), angularVelocity: r.slice(15, 18) }))
            : cg.map((c, b) => prescribed(c, b, t));
        const out = m.evaluate(states, t);
        for (const r of at) {
            const f = out[r[4]], got = [...f.force, ...f.torque], expected = r.slice(18, 24);
            const scale = expected.reduce((a, v) => Math.max(a, Math.abs(v)), 1);
            got.forEach((g, k) => {
                worstLoad = Math.max(worstLoad, Math.abs(g - expected[k]) / scale);
                assert.ok(Math.abs(g - expected[k]) <= LOAD * scale, `scene ${index} step ${step} body ${r[4]} load ${k}: ${g} vs ${expected[k]}`);
            });
            loads++;
        }
    }
    // The documented default drops the fits with R² below the threshold of 0.95.
    const documented = await createTdpfHydro(module, bytes, bodies, withQuirks(options, false));
    assert.equal(documented.stateSpacePairs().length, fitted.filter(r => r[5] >= 0.95).length, `scene ${index} documented pairs`);
}

// A stricter threshold keeps only the heave kernel of the sphere; RIRF models have no pairs.
const strict = await createTdpfHydro(module, sphere, 1, { radiation: { method: "state_space", r2Threshold: 0.997 } });
assert.deepEqual(strict.stateSpacePairs().map(p => [p.i, p.j]), [[2, 2]]);
assert.deepEqual((await createTdpfHydro(module, sphere, 1, {})).stateSpacePairs(), []);
assert.deepEqual((await createTdpfHydro(module, sphere, 1, { radiation: { method: "state_space", r2Threshold: 1 } })).stateSpacePairs(), []);

// Rejections: order above 32, nonpositive Hankel size or sample count, smoothing or taper
// with the state space, an unknown method, and the work limit of the fit.
for (const radiation of [{ maxOrder: 33 }, { maxHankelSize: 0 }, { maxHankelSize: -4 }, { r2NumSamples: 0 }, { r2NumSamples: -1 },
    { smoothing: "sg" }, { taper: true }, { maxHankelSize: 2000, bytes: oswec }]) {
    const { bytes = sphere, ...rest } = radiation;
    await assert.rejects(createTdpfHydro(module, bytes, bytes === oswec ? 2 : 1, { radiation: { method: "state_space", ...rest } }), JSON.stringify(rest));
}
await assert.rejects(createTdpfHydro(module, sphere, 1, { radiation: { method: "convolution" } }));

// A reset clears the mode states; a repeated time is refused with the states unchanged.
const m = await createTdpfHydro(module, sphere, 1, withQuirks(scenes[1][2], true));
const s = m.equilibrium().map((c, b) => prescribed(c, b, 0));
const first = m.evaluate(s, 0), second = m.evaluate(s, 0.1);
m.reset();
assert.deepEqual(m.evaluate(s, 0), first);
assert.deepEqual(m.evaluate(s, 0.1), second);
assert.throws(() => m.evaluate(s, 0.1));
const third = m.evaluate(s, 0.2);
m.reset();
m.evaluate(s, 0);
m.evaluate(s, 0.1);
assert.deepEqual(m.evaluate(s, 0.2), third);
assert.ok(memory < 96 * 2 ** 20, `memory ${memory}`);

console.log(`tdpf_state_space: ${fits} fits (R² ${worstR2.toExponential(1)}), ${loads} load samples (${worstLoad.toExponential(1)}), memory ${(memory / 2 ** 20).toFixed(0)} MiB`);
