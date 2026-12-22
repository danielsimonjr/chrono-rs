// Replay rust/tests/tdpf-hydro.csv through Wasm with the same scenes, samples and tolerances
// as tdpf_hydro.rs: loads to 1e-11 of the largest load of the body and step, wave elevation and
// velocity to 1e-11 m and m/s. Then rejections, limits and the memory of the largest input.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const file = async name => new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${name}`)));
const sphere = await file("sphere_5.0/sphere.h5");
const oswec = await file("oswec/oswec.h5");
const rows = (await readFile(here("tdpf-hydro.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const RELATIVE = 1e-11, KINEMATICS = 1e-11;

const record = rows.filter(r => r[0] === 3).map(r => [r[2], r[3]]);
const scenes = [
    [sphere, 1, { seaState: { type: "regular", amplitude: 1.5, omega: 2 * Math.PI / 5 } }],
    [sphere, 1, { gravity: [0.1, -0.2, -9.81], radiation: { truncationTime: 12, taper: true, taperStart: 0.3, taperEnd: 0.6, taperFinal: 0.25 } }],
    [sphere, 1, { seaState: { type: "irregular", nOmega: 150, seed: 7, partitions: [{ hs: 2.5, tp: 8, gamma: 2.1, meanDirectionDeg: 20 }] },
        rampDuration: 4, excitationTruncationTime: 15, radiation: { smoothing: "sg" } }],
    [sphere, 1, { seaState: { type: "irregular", nOmega: 20, nTheta: 5, omegaMin: 0.3, omegaMax: 2.2, depth: 40, seed: 1234, partitions: [
        { spectrum: "pierson_moskowitz", hs: 1.5, tp: 6, spreading: "cos2s", meanDirectionDeg: -30, s: 4 },
        { hs: 1, tp: 11, spreading: "cos2s", meanDirectionDeg: 75, s: 180 }] },
        interpolation: "polar", radiation: { smoothing: "moving_average", window: 4 }, rampDuration: 2.5 }],
    [oswec, 2, { seaState: { type: "regular", amplitude: 0.8, omega: 0.9, directionDeg: 30, phaseRad: -0.4 } }],
    [oswec, 2, { seaState: { type: "irregular", nOmega: 40, nTheta: 3, partitions: [{ hs: 1.2, tp: 9, spreading: "cos2s", meanDirectionDeg: 200, s: 6 }] },
        excitationMethod: "fd" }],
    [sphere, 1, { seaState: { type: "irregular", etaRecord: record, nOmega: 30, omegaMin: 0.4, omegaMax: 2.5, directionDeg: 10, g: 9.5, depth: 25 },
        excitationMethod: "fd", compiledQuirks: true }],
];

// ChQuaternion::SetFromCardanAnglesXYZ.
function cardan([x, y, z]) {
    const [t0, t1, t2, t3, t4, t5] = [Math.cos(z / 2), Math.sin(z / 2), Math.cos(x / 2), Math.sin(x / 2), Math.cos(y / 2), Math.sin(y / 2)];
    return [t0 * t2 * t4 + t1 * t3 * t5, t0 * t3 * t4 - t1 * t2 * t5, t0 * t2 * t5 + t1 * t3 * t4, t1 * t2 * t4 - t0 * t3 * t5];
}
function prescribed(cg, body, t, m) {
    const p = 0.7 * body;
    return {
        position: [cg[0] + m * 0.3 * Math.sin(0.7 * t + p), cg[1] + m * 0.2 * Math.sin(0.5 * t + 0.3), cg[2] + m * 0.5 * Math.sin(1.1 * t + p)],
        rotation: cardan([0.05 * m * Math.sin(0.9 * t + p), 0.04 * m * Math.sin(0.6 * t + 0.2 + p), 0.1 * m * Math.sin(0.3 * t)]),
        velocity: [m * 0.21 * Math.cos(0.7 * t + p), m * 0.1 * Math.cos(0.5 * t + 0.3), m * 0.55 * Math.cos(1.1 * t + p)],
        angularVelocity: [m * 0.045 * Math.cos(0.9 * t + p), m * 0.024 * Math.cos(0.6 * t + 0.2 + p), m * 0.03 * Math.cos(0.3 * t)],
    };
}

let worstLoad = 0, worstWave = 0, loads = 0, waves = 0;
for (const [index, [bytes, bodies, options]] of scenes.entries()) {
    const m = await createTdpfHydro(module, bytes, bodies, options);
    const mine = rows.filter(r => r[1] === index);
    for (const r of mine.filter(r => r[0] === 0)) assert.deepEqual(m.addedMass()[r[2]].flat(), r.slice(3), `scene ${index} added mass`);
    const printed = mine.filter(r => r[0] === 1);
    const last = printed.at(-1)[2];
    const dt = index === 2 ? 0.08 : 0.1, motion = [1, 1, 1, 1, 0.3, 0.2, 1][index];
    const cg = m.equilibrium();
    for (let step = 0; step <= last; step++) {
        const t = step * dt;
        const at = printed.filter(r => r[2] === step);
        const states = at.length ? at.map(r => ({ position: r.slice(5, 8), rotation: r.slice(8, 12), velocity: r.slice(12, 15), angularVelocity: r.slice(15, 18) }))
            : cg.map((c, b) => prescribed(c, b, t, motion));
        const out = m.evaluate(states, t);
        for (const r of at) {
            const f = out[r[4]], got = [...f.force, ...f.torque], expected = r.slice(18, 24);
            const scale = expected.reduce((a, v) => Math.max(a, Math.abs(v)), 1);
            got.forEach((g, k) => {
                worstLoad = Math.max(worstLoad, Math.abs(g - expected[k]) / scale);
                assert.ok(Math.abs(g - expected[k]) <= RELATIVE * scale, `scene ${index} step ${step} dof ${k}: ${g} vs ${expected[k]}`);
            });
            loads++;
        }
        const w = mine.find(r => r[0] === 2 && r[2] === step);
        if (w) {
            const { elevation, velocity } = m.wave([1.5, -2, -1], t);
            [elevation, ...velocity].forEach((g, k) => {
                worstWave = Math.max(worstWave, Math.abs(g - w[4 + k]));
                assert.ok(Math.abs(g - w[4 + k]) <= KINEMATICS, `scene ${index} step ${step} wave ${k}`);
            });
            waves++;
        }
    }
}
assert.equal(loads, 535);
assert.equal(waves, 445);

// Rejections leave the model unchanged: the next result equals that of an untouched model.
const options = scenes[2][2];
const [a, b] = [await createTdpfHydro(module, sphere, 1, options), await createTdpfHydro(module, sphere, 1, options)];
const cg = a.equilibrium()[0];
const s = t => prescribed(cg, 0, t, 1);
for (const t of [0, 0.1]) assert.deepEqual(a.evaluate([s(t)], t), b.evaluate([s(t)], t));
assert.throws(() => b.evaluate([s(0.2), s(0.2)], 0.2));
assert.throws(() => b.evaluate([s(0.1)], 0.1));
assert.throws(() => b.evaluate([{ ...s(0.2), velocity: [NaN, 0, 0] }], 0.2));
assert.throws(() => b.evaluate([s(0.2)], Infinity));
assert.deepEqual(a.evaluate([s(0.2)], 0.2), b.evaluate([s(0.2)], 0.2));
b.reset();
const c = await createTdpfHydro(module, sphere, 1, options);
assert.deepEqual(b.evaluate([s(0)], 0), c.evaluate([s(0)], 0));

// Invalid options and limits: 65 bodies, 65 partitions, 65,537 components, state space.
const reject = (o, n = 1, bytes = sphere) => assert.rejects(createTdpfHydro(module, bytes, n, o));
await reject({}, 65);
await reject({}, 2);
await reject({ seaState: { type: "irregular", partitions: Array(65).fill({ hs: 1, tp: 5 }) } });
await reject({ seaState: { type: "irregular", nOmega: 65537, partitions: [{ hs: 1, tp: 5 }] } });
await reject({ seaState: { type: "irregular", nOmega: -1, partitions: [{ hs: 1, tp: 5 }] } });
await reject({ seaState: { type: "regular", omega: 1 } });
await reject({ seaState: { type: "swell" } });
await reject({ seaState: { type: "irregular", etaRecord: [[0, 1]] } });

// The largest accepted sea state (65,536 components in the frequency domain) and the
// two-body OSWEC stay below 96 MiB.
// 65,536 components through the excitation IRF exceed its 2,000,000-entry tables and are refused.
const largest = { type: "irregular", nOmega: 65536 / 4, nTheta: 4, partitions: [{ hs: 2, tp: 8, spreading: "cos2s" }] };
await reject({ seaState: largest, excitationMethod: "irf" });
await reject({ seaState: { ...largest, nOmega: 65536 / 4 + 1 } });
const big = await createTdpfHydro(module, sphere, 1, { seaState: largest, excitationMethod: "fd" });
assert.ok(big.components > 50000, `${big.components}`);
big.evaluate([s(0)], 0);
const MiB = 1 << 20;
assert.ok(big.memoryBytes() < 96 * MiB, `${big.memoryBytes() / MiB} MiB`);
const twin = await createTdpfHydro(module, oswec, 2, scenes[4][2]);
twin.evaluate(twin.equilibrium().map((c, i) => prescribed(c, i, 0, 0.3)), 0);
assert.ok(twin.memoryBytes() < 96 * MiB, `${twin.memoryBytes() / MiB} MiB`);
console.log(`tdpf-hydro: ${loads} load and ${waves} wave samples, largest relative load error ${worstLoad.toExponential(2)}, largest wave error ${worstWave.toExponential(2)}`);
