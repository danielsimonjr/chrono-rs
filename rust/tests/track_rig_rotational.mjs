// The solved ChTrackTestRig with rotational damper suspensions replayed through Wasm: the same table as the
// native test (track_rig_rotational.rs), the M113 single-pin left assembly with ChRotationalDamperSuspension
// (track-rig-rotational.json), three steps of 2 ms in a row with the contacts of each C++ step. Tolerances, as
// in the native test, per step (m, m/s, rad/s): 1e-13, 1e-11, 1e-10; 4e-10, 2e-7, 4e-6; 2e-8, 1e-5, 2e-4.
// Tightened to about three to five times the largest native or Wasm error with the arm springs in the
// convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see TrackAssembly::install) and shoe 0
// on Joint::lock_spherical: step 1 4.4e-13, step 2 2.2e-11 m/s. With the angle in the plane of rotation
// instead, step 1 differs by 6e-9 m/s, because the arm revolutes tilt by the error that the solver leaves. Per
// step: step 1 1e-14, 3e-12, 3e-11, step 2 2e-13, 1e-10, 6e-10.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const rows = (await readFile(new URL("track-rig-rotational.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = [[1e-13, 1e-11, 1e-10], [1e-14, 3e-12, 3e-11], [2e-13, 1e-10, 6e-10]];

async function catalog(text, parts = {}) {
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(parts[name], parts);
        }
    }
    return parts;
}

const json = await readFile(new URL("track-rig-rotational.json", import.meta.url), "utf8");
const parts = await catalog(json);
assert.ok("../../rust/tests/track-rig-rotational-suspension.json" in parts);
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
function errors(got, s) {
    const info = steps[s].info;
    const after = rows.filter(r => r[0] === 1 && r[1] === s);
    assert.equal(got.bodies.length, after.length);
    let dp = 0, dv = Math.max(Math.abs(got.tensioner.rate - info[7]), Math.abs(got.axleSpeed - info[5])), dw = 0;
    for (const r of after) {
        const b = got.bodies[r[2]];
        dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
        dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
        dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
    }
    return [dp, dv, dw];
}
for (const s of steps.keys()) {
    const [dp, dv, dw] = errors(result.steps[s], s);
    const [tp, tv, tw] = TOLERANCE[s];
    assert.ok(dp <= tp && dv <= tv && dw <= tw, `step ${s}: ${dp} ${dv} ${dw}`);
    console.log(`step ${s}: dp ${dp} dv ${dv} dw ${dw}`);
}

// The rotational shocks act from step 1 on: without their damping step 1 differs.
const SUSPENSION = "../../rust/tests/track-rig-rotational-suspension.json";
const undamped = { ...parts, [SUSPENSION]: parts[SUSPENSION].replace('"Damping Coefficient":        5e3', '"Damping Coefficient":        0') };
assert.notEqual(undamped[SUSPENSION], parts[SUSPENSION]);
const free = world.trackRigStep(json, undamped, { ...options, steps: steps.slice(0, 2) });
assert.ok(errors(free.steps[1], 1)[2] > 1e3 * TOLERANCE[1][2]);
// A curve damper law is refused.
const curve = { ...parts, [SUSPENSION]: parts[SUSPENSION].replace('"Damping Coefficient":        5e3', '"Curve Data": [[0, 0], [1, 1]]') };
assert.throws(() => world.trackRigStep(json, curve, options));
console.log(`track rig rotational: ${result.bodies.length} bodies`);
