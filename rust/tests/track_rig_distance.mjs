// The solved ChTrackTestRig with a distance idler replayed through Wasm: the same table as the native
// test (track_rig_distance.rs), the M113_RS single-pin left assembly with ChDistanceIdler, three steps of
// 2 ms in a row with the contacts of each C++ step. Tolerances, as in the native test, per step (m, m/s,
// rad/s): 6e-13, 3e-10, 3e-9; 4e-10, 2e-7, 4e-6; 2e-8, 1e-5, 2e-4. The tensioner record holds the
// distance of the actuator points, its rate and the actuator force (minus the C++ reaction on marker 2).
// Tightened to about three to five times the largest native or Wasm error with the arm springs in the
// convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see TrackAssembly::install) and shoe 0
// on Joint::lock_spherical: step 1 8.8e-11, step 2 5.3e-8 m/s. With the angle in the plane of rotation instead,
// step 1 differs by 6e-9 m/s, because the arm revolutes tilt by the error that the solver leaves. Per step:
// step 1 2e-12, 5e-10, 4e-9, step 2 5e-10, 3e-7, 5e-6.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const rows = (await readFile(new URL("track-rig-distance.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = [[6e-13, 3e-10, 3e-9], [2e-12, 5e-10, 4e-9], [5e-10, 3e-7, 5e-6]];

async function catalog(text, parts = {}) {
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(parts[name], parts);
        }
    }
    return parts;
}

const json = await data("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json");
const parts = await catalog(json);
assert.ok("M113_RS/idler/M113_DoubleIdler_Distance_Left.json" in parts);
const steps = [0, 1, 2].map(s => {
    const info = rows.find(r => r[0] === 2 && r[1] === s);
    const n = (info.length - 12) / 3;
    const contacts = rows.filter(r => r[0] === 3 && r[1] === s).map(r => ({ a: r[2], b: r[3],
        pointA: r.slice(4, 7), pointB: r.slice(7, 10), normal: r.slice(10, 13), distance: r[19], radius: r[20] }));
    assert.equal(contacts.length, info[11]);
    return { info, setpoint: Array.from({ length: n }, (_, i) => info[12 + 3 * i]),
        setpointSpeed: Array.from({ length: n }, (_, i) => info[13 + 3 * i]), axleLoad: info[4], contacts };
});
const options = { rideHeight: 0.55, limit: 0.15, delay: 0.02, maxTorque: 5000, dt: 2e-3, axleSpeed: 0, compiledQuirks: true, steps };
const result = world.trackRigStep(json, parts, options);
assert.equal(result.steps.length, 3);
const norm = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
for (const s of steps.keys()) {
    const got = result.steps[s];
    const info = steps[s].info;
    const after = rows.filter(r => r[0] === 1 && r[1] === s);
    assert.equal(got.bodies.length, after.length);
    let dp = Math.abs(got.tensioner.length - info[6]);
    let dv = Math.max(Math.abs(got.tensioner.rate - info[7]), Math.abs(got.axleSpeed - info[5])), dw = 0;
    for (const r of after) {
        const b = got.bodies[r[2]];
        dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
        dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
        dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
    }
    const [tp, tv, tw] = TOLERANCE[s];
    assert.ok(dp <= tp && dv <= tv && dw <= tw, `step ${s}: ${dp} ${dv} ${dw}`);
    if (s === 0)
        assert.ok(Math.abs(got.tensioner.force + info[8]) <= 1e-8 * Math.abs(info[8]), `${got.tensioner.force}`);
    console.log(`step ${s}: dp ${dp} dv ${dv} dw ${dw}`);
}
// Without the compiled offset the actuator follows the ramp; the compiled one pushes 0.1 m beyond it.
const documented = world.trackRigStep(json, parts, { ...options, compiledQuirks: false, steps: steps.slice(0, 1) });
assert.ok(Math.abs(documented.tensioner.length - result.steps[0].tensioner.length) > 1e-4);
// The idler file missing from the catalog is refused.
const { ["M113_RS/idler/M113_DoubleIdler_Distance_Left.json"]: _, ...short } = parts;
assert.throws(() => world.trackRigStep(json, short, options));
console.log(`track rig distance: ${result.bodies.length} bodies`);
