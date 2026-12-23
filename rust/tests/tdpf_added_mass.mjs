// Replay rust/tests/tdpf-added-mass.csv through Wasm with the scenes and tolerances of
// tdpf_added_mass.rs (states to 1e-11, loads to 1e-11 of the largest load), then rejected blocks.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const file = async name => new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${name}`)));
const rows = (await readFile(here("tdpf-added-mass.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const STATE = 1e-11, LOAD = 1e-11;
const diag = ([a, b, c]) => [[a, 0, 0], [0, b, 0], [0, 0, c]];
const gravity = [0, 0, -9.81];
const K = 1 / Math.SQRT2;
const pair = [4, 3, 5, 1, 0, 2];
// The blocks of the generator, per body 6 rows of 6N values.
const blocks = (d, s, x) => d.map((di, i) => Array.from({ length: 6 }, (_, r) => {
    const row = new Array(6 * d.length).fill(0);
    row[6 * i + r] = di * (1 + 0.15 * r);
    row[6 * i + pair[r]] = s[i];
    d.forEach((_, j) => { if (j !== i) row[6 * j + r] = x; });
    return row;
}));
const hinge = { position: [0, 0, -8.9], rotation: [K, K, 0, 0] }, origin = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const scenes = [
    ["sphere_5.0/sphere.h5", [[261.8e3, diag([2.6e6, 2.8e6, 3.0e6])]], {}, [[0.4, -0.3, 0.5]], [], 0.015, 120, 60, blocks([1.5e5], [1e4], 0)],
    ["oswec/oswec.h5", [[1.27e5, diag([0.65e6, 1.85e6, 0.31e6])], [1e6, diag([1e6, 1e6, 1e6])]],
        { seaState: { type: "regular", amplitude: 0.5, omega: 2 * Math.PI / 8 } }, [],
        [{ kind: "lock", body1: 1, body2: null, frame1: origin, frame2: origin },
            { kind: "revolute", body1: 1, body2: 0, frame1: hinge, frame2: hinge }],
        0.02, 200, 100, blocks([6e4, 2e5], [5e3, 1e4], -8e3)],
];

async function system(index) {
    const [name, masses, options, refs, links] = scenes[index];
    const start = rows.filter(r => r[0] === index && r[1] === 0);
    const hydro = await createTdpfHydro(module, await file(name), masses.length, { ...options, gravity });
    const bodies = start.map((r, i) => ({ mass: masses[i][0], inertia: masses[i][1], position: r.slice(4, 7), rotation: r.slice(7, 11),
        velocity: r.slice(11, 14), angularVelocity: r.slice(14, 17) }));
    const sys = hydro.float(bodies, gravity, refs);
    sys.links(links);
    return Object.assign(sys, { memoryBytes: hydro.memoryBytes });
}

function replay(index, sys, next = scenes[index][8]) {
    const [, , , , , dt, steps, change] = scenes[index];
    let worstState = 0, worstLoad = 0, checked = 0;
    const mine = rows.filter(r => r[0] === index);
    for (let step = 1; step <= steps; step++) {
        const out = sys.step(dt);
        if (step === change) sys.setAddedMassBlocks(next);
        for (const r of mine.filter(r => r[1] === step)) {
            const b = out.bodies[r[3]], l = out.loads[r[3]];
            [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity].forEach((g, k) => {
                worstState = Math.max(worstState, Math.abs(g - r[4 + k]));
                assert.ok(Math.abs(g - r[4 + k]) <= STATE, `scene ${index} step ${step} value ${k}: ${g} vs ${r[4 + k]}`);
            });
            const expected = r.slice(17, 23), scale = expected.reduce((a, v) => Math.max(a, Math.abs(v)), 1);
            [...l.force, ...l.torque].forEach((g, k) => {
                worstLoad = Math.max(worstLoad, Math.abs(g - expected[k]) / scale);
                assert.ok(Math.abs(g - expected[k]) <= LOAD * scale, `scene ${index} step ${step} load ${k}`);
            });
            checked++;
        }
    }
    return [worstState, worstLoad, checked];
}

let worstState = 0, worstLoad = 0, checked = 0;
for (let index = 0; index < 2; index++) {
    const [s, l, n] = replay(index, await system(index));
    worstState = Math.max(worstState, s);
    worstLoad = Math.max(worstLoad, l);
    checked += n;
}
assert.equal(checked, rows.length - 3);
const other = await system(0);
assert.throws(() => replay(0, other, blocks([1.4e5], [1e4], 0)));

// Rejected blocks keep the added mass.
const sys = await system(1);
const before = sys.massMatrix();
const good = scenes[1][8];
const nan = structuredClone(good);
nan[1][2][7] = NaN;
const short = structuredClone(good);
short[0][5].pop();
for (const bad of [good.slice(0, 1), [good[0], good[0], good[0]], nan, short, [[[1]], [[1]]]]) {
    assert.throws(() => sys.setAddedMassBlocks(bad));
    assert.deepEqual(sys.massMatrix(), before);
}
sys.setAddedMassBlocks(good);
assert.notDeepEqual(sys.massMatrix(), before);
assert.ok(sys.memoryBytes() < 96 * 2 ** 20);
console.log(`tdpf-added-mass: ${checked} samples, largest state error ${worstState.toExponential(2)}, largest relative load error ${worstLoad.toExponential(2)}`);
