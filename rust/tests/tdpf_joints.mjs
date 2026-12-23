// Replay rust/tests/tdpf-joints.csv through Wasm with the scenes and tolerances of
// tdpf_joints.rs (states to 1e-11, loads to 1e-11 of the largest load), then rejected links.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const file = async name => new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${name}`)));
const rows = (await readFile(here("tdpf-joints.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const STATE = 1e-11, LOAD = 1e-11, DT = 0.02;
const diag = ([a, b, c]) => [[a, 0, 0], [0, b, 0], [0, 0, c]];
const gravity = [0, 0, -9.81];
const I = [1, 0, 0, 0], K = 1 / Math.SQRT2;
// SetFromCardanAnglesXYZ(0.01, 0, 0.02) as compiled.
const off = [0.99993750106770041, 0.0049997291698176908, 4.9998958341232602e-05, 0.0099997083365103989];
const frame = (position, rotation = I) => ({ position, rotation });
const scenes = [
    ["oswec/oswec.h5", [[1.27e5, diag([0.65e6, 1.85e6, 0.31e6])], [1e6, diag([1e6, 1e6, 1e6])]],
        { seaState: { type: "regular", amplitude: 0.5, omega: 2 * Math.PI / 8 } },
        [{ kind: "lock", body1: 1, body2: null, frame1: frame([0, 0, 0]), frame2: frame([0.02, -0.01, 0.015], off) },
            { kind: "revolute", body1: 1, body2: 0, frame1: frame([0, 0, -8.9], [K, K, 0, 0]), frame2: frame([0, 0, -8.9], [K, K, 0, 0]) }]],
    ["rm3/rm3.h5", [[725834, diag([20907301.0, 21306090.66, 37085481.11])], [886691, diag([94419614.57, 94407091.24, 28542224.82])]],
        { seaState: { type: "regular", amplitude: 0.8, omega: 2 * Math.PI / 6, directionDeg: 20 } },
        [{ kind: "prismatic", body1: 0, body2: 1, frame1: frame([0, 0, -0.72]), frame2: frame([0, 0, -21.29]) },
            { kind: "spring", body1: 0, body2: 1, point1: [0, 0, -0.72], point2: [0, 0, -21.29], stiffness: 5e5, damping: 1.2e6 }]],
    ["sphere_5.0/sphere.h5", [[261.8e3, diag([2.6e6, 2.8e6, 3.0e6])]], {},
        [{ kind: "revolute", body1: null, body2: 0, frame1: frame([0, 4, -0.5], [K, 0, K, 0]), frame2: frame([0, 4, -0.5], [K, 0, K, 0]) },
            { kind: "spring", body1: null, body2: 0, point1: [0, 0, -30], point2: [1.0, 0.5, -2.0], stiffness: 2e4, damping: 5e3 }]],
    ["sphere_5.0/sphere.h5", [[261.8e3, diag([2.6e6, 2.8e6, 3.0e6])]], {},
        [{ kind: "spring", body1: null, body2: 0, point1: [0, 0, -30], point2: [1.0, 0.5, -2.0], stiffness: 2e4, damping: 5e3 },
            { kind: "spring", body1: 0, body2: null, point1: [-1.5, 0.8, -1.0], point2: [10, -5, -30], stiffness: 3e4, damping: 2e3 }]],
];

async function system(index, links = scenes[index][3], recovery = 0.6) {
    const [name, masses, options] = scenes[index];
    const start = rows.filter(r => r[0] === index && r[1] === 0);
    const hydro = await createTdpfHydro(module, await file(name), masses.length, { ...options, gravity });
    const bodies = start.map((r, i) => ({ mass: masses[i][0], inertia: masses[i][1], position: r.slice(4, 7), rotation: r.slice(7, 11),
        velocity: r.slice(11, 14), angularVelocity: r.slice(14, 17) }));
    const sys = hydro.float(bodies, gravity);
    sys.links(links, recovery);
    return Object.assign(sys, { memoryBytes: hydro.memoryBytes });
}

// Largest errors of a replay of scene `index`, or the first value beyond the tolerance as a thrown error.
function replay(index, sys) {
    let worstState = 0, worstLoad = 0, checked = 0;
    const mine = rows.filter(r => r[0] === index);
    for (let step = 1; step <= 200; step++) {
        const out = sys.step(DT);
        for (const r of mine.filter(r => r[1] === step)) {
            const b = out.bodies[r[3]], l = out.loads[r[3]];
            assert.ok(Math.abs(out.time - r[2]) < 1e-12);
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
for (let index = 0; index < 4; index++) {
    const [s, l, n] = replay(index, await system(index));
    worstState = Math.max(worstState, s);
    worstLoad = Math.max(worstLoad, l);
    checked += n;
}
assert.equal(checked, rows.length - 6);

// Without the clamp, without the links or without the spring, the replay fails.
for (let index = 0; index < 4; index++) {
    const sys = await system(index, []);
    assert.throws(() => replay(index, sys), `scene ${index}`);
}
const unclamped = await system(0, scenes[0][3], 1e3);
assert.throws(() => replay(0, unclamped));
const noSpring = await system(1, scenes[1][3].slice(0, 1));
assert.throws(() => replay(1, noSpring));

// Rejected links keep the links set before; after the first step links are refused until a reset.
const sys = await system(0);
const lock = (body1, body2, rotation = I) => ({ kind: "revolute", body1, body2, frame1: frame([0, 0, 0]), frame2: frame([0, 0, 0], rotation) });
const spring = (point2, stiffness = 1) => ({ kind: "spring", body1: 0, body2: null, point1: [0, 0, 0], point2, stiffness, damping: 0 });
for (const bad of [[lock(2, null)], [lock(null, null)], [lock(1, 1)], [lock(1, null, [1, 0.1, 0, 0])], [lock(1, null, [NaN, 0, 0, 0])],
    [{ ...lock(1, null), kind: "hinge" }], [lock(1.5, null)], [spring([0, 0, 0])], [spring([1, 0, 0], Infinity)],
    Array(65).fill(spring([1, 0, 0]))]) {
    assert.throws(() => sys.links(bad));
}
for (const recovery of [0, -1, NaN, Infinity]) assert.throws(() => sys.links(scenes[0][3], recovery));
replay(0, sys);
assert.throws(() => sys.links([]));
sys.reset();
sys.links(Array(64).fill(spring([1, 0, 0])));
const memory = sys.memoryBytes();
assert.ok(memory < 96 * 2 ** 20);
sys.links(scenes[0][3]);
replay(0, sys);
console.log(`tdpf-joints: ${checked} samples, largest state error ${worstState.toExponential(2)}, largest relative load error ${worstLoad.toExponential(2)}, memory ${memory} bytes`);
