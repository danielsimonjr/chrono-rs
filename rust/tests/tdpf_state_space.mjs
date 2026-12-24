// Replay rust/tests/tdpf-state-space.csv through Wasm with the scenes, samples and tolerances of
// tdpf_state_space.rs: the fitted pairs (R² to 1e-10) and the loads to 1e-11 of the largest load
// of the body and step, with compiledQuirks (every fit kept, as compiled). Then the documented
// threshold, the rejections and the memory of the largest fit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro, fitTdpfKernel } from "../web/chrono.mjs";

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
    [sphere, 1, { radiation: { method: "state_space", maxHankelSize: 500, r2NumSamples: 800 } }],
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
    const mine = rows.filter(r => r[0] !== 2 && r[1] === index);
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
    // The default keeps every fit too: r2Threshold drops no pair, as compiled.
    const documented = await createTdpfHydro(module, bytes, bodies, withQuirks(options, false));
    assert.equal(documented.stateSpacePairs().length, fitted.length, `scene ${index} default pairs`);
}

// The synthetic kernels of the generator (event 2): the singular-value cutoff, a Hankel size above
// the sample count, R² subsamples above the 301 samples and a coarse subsampling.
let worstKernel = 0;
const synthetic = rows.filter(r => r[0] === 2);
assert.equal(synthetic.length, 9);
for (const r of synthetic) {
    const kind = Math.floor(r[1] / 3);
    const kernel = Array.from({ length: 301 }, (_, i) => {
        const t = i * 0.05;
        return kind === 0 ? 3 * Math.exp(-0.8 * t)
            : kind === 1 ? Math.exp(-0.3 * t) * Math.cos(1.7 * t)
            : Math.exp(-0.5 * t) * (Math.cos(2.3 * t) + 0.4 * Math.sin(2.3 * t)) + 0.7 * Math.exp(-0.2 * t) * Math.cos(0.6 * t) - 0.2 * Math.exp(-2 * t);
    });
    const [maxHankelSize, r2NumSamples] = [[120, 50], [500, 1000], [40, 7]][r[1] % 3];
    const fit = await fitTdpfKernel(module, kernel, 0.05, { maxOrder: 10, maxHankelSize, r2NumSamples }, [0, 0.3, 1, 2.5, 6]);
    assert.equal(fit.order, r[2], `case ${r[1]} order`);
    assert.ok(Math.abs(fit.r2 - r[3]) <= R2, `case ${r[1]}: r2 ${fit.r2} vs ${r[3]}`);
    worstR2 = Math.max(worstR2, Math.abs(fit.r2 - r[3]));
    const scale = kernel.reduce((a, v) => Math.max(a, Math.abs(v)), 0);
    fit.values.forEach((v, k) => {
        worstKernel = Math.max(worstKernel, Math.abs(v - r[4 + k]) / scale);
        assert.ok(Math.abs(v - r[4 + k]) <= 1e-10 * scale, `case ${r[1]} time ${k}: ${v} vs ${r[4 + k]}`);
    });
    fits++;
}
// The fitter refuses invalid input and a fit above the work bound of one kernel.
const ramp = Array.from({ length: 301 }, (_, i) => Math.exp(-0.05 * i));
for (const [kernel, dt, options, times] of [[[], 0.05, {}, []], [ramp, 0, {}, []], [ramp, 0.05, { maxOrder: 0 }, []],
    [ramp, 0.05, { maxOrder: 33 }, []], [ramp, 0.05, { maxHankelSize: 0 }, []], [ramp, 0.05, { r2NumSamples: 0 }, []],
    [[...ramp.slice(0, 300), NaN], 0.05, {}, []], [ramp, 0.05, {}, new Array(1001).fill(0)],
    [Array.from({ length: 2001 }, (_, i) => Math.exp(-0.01 * i)), 0.01, { maxHankelSize: 2000 }, []]]) {
    await assert.rejects(fitTdpfKernel(module, kernel, dt, options, times));
}
const none = await fitTdpfKernel(module, [0, 0, 0, 0, 0], 0.1, {}, [1]);
assert.deepEqual([none.order, none.r2, none.values], [0, 0, []]);
assert.equal((await fitTdpfKernel(module, ramp, 0.05, {}, new Array(1000).fill(1))).values.length, 1000);
// The largest accepted call: 100000 samples, a Hankel matrix of 860 (at the work bound of one kernel)
// and 1000 times; one sample more, or a Hankel matrix of 880, is refused.
{
    const long = Array.from({ length: 100000 }, (_, i) => Math.exp(-0.002 * i) * Math.cos(0.01 * i));
    const big = await fitTdpfKernel(module, long, 0.01, { maxOrder: 10, maxHankelSize: 860 }, new Array(1000).fill(0.5));
    assert.ok(big.order > 0 && big.values.length === 1000);
    assert.ok(big.memoryBytes < 96 * 2 ** 20, `memory ${big.memoryBytes}`);
    memory = Math.max(memory, big.memoryBytes);
    await assert.rejects(fitTdpfKernel(module, [...long, 0], 0.01, { maxOrder: 10, maxHankelSize: 860 }, []));
    await assert.rejects(fitTdpfKernel(module, long, 0.01, { maxOrder: 10, maxHankelSize: 880 }, []));
}

// A Hankel matrix of 700 is within the bound of one kernel but not for all 144 OSWEC kernels.
await assert.rejects(createTdpfHydro(module, oswec, 2, { radiation: { method: "state_space", maxHankelSize: 700 } }));

// max_hankel_size 500, as the SEA-Stack guide suggests, on the hundred OSWEC kernels: each kernel is
// within the bound of one fit, so the model is built (the time is printed).
{
    const start = performance.now();
    const big = await createTdpfHydro(module, oswec, 2, { radiation: { method: "state_space", maxHankelSize: 500 } });
    const pairs = big.stateSpacePairs().length;
    assert.equal(pairs, rows.filter(r => r[0] === 0 && r[1] === 2).length);
    memory = Math.max(memory, big.memoryBytes());
    console.log(`OSWEC with max_hankel_size 500: ${pairs} fits in ${((performance.now() - start) / 1000).toFixed(1)} s`);
}

// A threshold of 0.997 or 1 drops no pair; RIRF models have no pairs.
for (const r2Threshold of [0.997, 1]) {
    const strict = await createTdpfHydro(module, sphere, 1, { radiation: { method: "state_space", r2Threshold } });
    assert.equal(strict.stateSpacePairs().length, 10);
}
assert.deepEqual((await createTdpfHydro(module, sphere, 1, {})).stateSpacePairs(), []);

// The first evaluation integrates over the step of setStep (1 ms with compiledQuirks): the
// radiation load at rest is 0, so the load difference to a body at rest is the radiation.
{
    const v = [0.3, -0.2, 0.5], w = [0.04, -0.03, 0.02];
    const radiation = async (quirks, h) => {
        const moving = await createTdpfHydro(module, sphere, 1, withQuirks(scenes[0][2], quirks));
        const still = await createTdpfHydro(module, sphere, 1, withQuirks(scenes[0][2], quirks));
        if (h) { moving.setStep(h); still.setStep(h); }
        const [c] = moving.equilibrium();
        const a = moving.evaluate([{ position: c, rotation: [1, 0, 0, 0], velocity: v, angularVelocity: w }], 0)[0];
        const b = still.evaluate([{ position: c, rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] }], 0)[0];
        return a.force[2] - b.force[2];
    };
    const [none, quirky, fast, slow] = [await radiation(false, 0), await radiation(true, 0.1), await radiation(false, 0.001), await radiation(false, 0.1)];
    assert.equal(quirky, none);
    assert.equal(fast, none);
    assert.ok(Math.abs(slow) > 10 * Math.abs(fast), `${slow} vs ${fast}`);
    const m = await createTdpfHydro(module, sphere, 1, scenes[0][2]);
    for (const h of [0, -1, NaN, Infinity]) assert.throws(() => m.setStep(h));
}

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

console.log(`tdpf_state_space: ${fits} fits (R² ${worstR2.toExponential(1)}, synthetic kernel ${worstKernel.toExponential(1)}), ${loads} load samples (${worstLoad.toExponential(1)}), memory ${(memory / 2 ** 20).toFixed(0)} MiB`);
