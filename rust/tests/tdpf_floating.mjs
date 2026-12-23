// Replay rust/tests/tdpf-floating.csv through Wasm with the scenes and tolerances of
// tdpf_floating.rs (states to 1e-10, loads to 1e-10 of the largest load), then rejected steps.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const file = async name => new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${name}`)));
const rows = (await readFile(here("tdpf-floating.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const STATE = 1e-10, LOAD = 1e-10;
const inertia = ([a, b, c], [d, e, f]) => [[a, d, e], [d, b, f], [e, f, c]];
const gravity = [0, 0, -9.81];
const scenes = [
    ["sphere_5.0/sphere.h5", [[261.8e3, inertia([2.6e6, 2.8e6, 3.0e6], [1e4, -2e4, 5e3])]], 0.015, {}, []],
    ["sphere_5.0/sphere.h5", [[261.8e3, inertia([2.7e6, 2.7e6, 2.9e6], [0, 0, 0])]], 0.02,
        { seaState: { type: "regular", amplitude: 1.5, omega: 2 * Math.PI / 5, directionDeg: 25 }, rampDuration: 5 }, [[0.4, -0.3, 0.5]]],
    ["oswec/oswec.h5", [[127e3, inertia([1.85e6, 1.9e6, 1.7e5], [0, 0, 0])], [999e3, inertia([1e7, 1e7, 1e7], [0, 0, 0])]], 0.02,
        { seaState: { type: "regular", amplitude: 0.5, omega: 2 * Math.PI / 8 } }, []],
];

async function system(index) {
    const [name, masses, dt, options, refs] = scenes[index];
    const start = rows.filter(r => r[0] === index && r[1] === 0);
    const hydro = await createTdpfHydro(module, await file(name), masses.length, { ...options, gravity });
    const bodies = start.map((r, i) => ({ mass: masses[i][0], inertia: masses[i][1], position: r.slice(4, 7), rotation: r.slice(7, 11),
        velocity: r.slice(11, 14), angularVelocity: r.slice(14, 17) }));
    return [hydro.float(bodies, gravity, refs), dt];
}

let worstState = 0, worstLoad = 0, checked = 0;
for (let index = 0; index < 3; index++) {
    const [sys, dt] = await system(index);
    const mine = rows.filter(r => r[0] === index);
    const last = mine.at(-1)[1];
    for (let step = 1; step <= last; step++) {
        const out = sys.step(dt);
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
}
assert.equal(checked, 180);

// A rejected step leaves the system unchanged; reset returns to the initial state.
const [[a, dt], [b]] = [await system(0), await system(0)];
assert.deepEqual(a.step(dt), b.step(dt));
for (const h of [0, -dt, NaN, Infinity]) assert.throws(() => b.step(h));
assert.deepEqual(a.step(dt), b.step(dt));
assert.equal(a.massMatrix().length, 6);
const first = b.reset();
assert.equal(first.time, 0);
const [c] = await system(0);
assert.deepEqual(b.step(dt), c.step(dt));
// Invalid bodies are refused and keep the hydrodynamic model.
const hydro = await createTdpfHydro(module, await file("sphere_5.0/sphere.h5"), 1, { gravity });
const body = { mass: 1e5, inertia: inertia([1, 1, 1], [0, 0, 0]), position: [0, 0, -2], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] };
for (const bad of [{ mass: 0 }, { inertia: inertia([1, 1, -1], [0, 0, 0]) }, { rotation: [2, 0, 0, 0] }]) {
    assert.throws(() => hydro.float([{ ...body, ...bad }], gravity));
}
assert.throws(() => hydro.float([body], gravity, [[0, 0, 0], [1, 0, 0]]));
assert.ok(hydro.float([body], gravity).step(0.01).loads.length === 1);
console.log(`tdpf-floating: ${checked} samples, largest state error ${worstState.toExponential(2)}, largest relative load error ${worstLoad.toExponential(2)}`);
