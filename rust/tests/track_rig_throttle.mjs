// The solved ChTrackTestRig under throttle replayed through Wasm: the same table as the native test
// (track_rig_throttle.rs), the M113 single-pin rig without the displacement delay, three steps of 2 ms in a
// row with the axle load, the post setpoints and the contacts of each C++ step. Tolerances, declared before
// the comparison and as in the native test, per step (m, m/s, rad/s): 1e-13, 1e-11, 1e-10; 4e-10, 2e-7, 4e-6;
// 2e-8, 1e-5, 2e-4. The axle speed enters the velocity error. Steps 1 and 2 are tightened to about five times the largest
// native or Wasm error, as in the native test.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILE = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";
const rows = (await readFile(new URL("track-rig-throttle.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = [[1e-13, 1e-11, 1e-10], [2e-12, 1e-9, 5e-9], [1e-9, 5e-7, 5e-6]];

async function catalog(path, parts = {}) {
    const text = await data(path);
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(name, parts);
        }
    }
    return parts;
}

const json = await data(FILE);
const parts = await catalog(FILE);
const steps = [0, 1, 2].map(s => {
    const info = rows.find(r => r[0] === 2 && r[1] === s);
    const n = (info.length - 12) / 3;
    const contacts = rows.filter(r => r[0] === 3 && r[1] === s).map(r => ({ a: r[2], b: r[3],
        pointA: r.slice(4, 7), pointB: r.slice(7, 10), normal: r.slice(10, 13), distance: r[19], radius: r[20] }));
    assert.equal(contacts.length, info[11]);
    return { info, setpoint: Array.from({ length: n }, (_, i) => info[12 + 3 * i]),
        setpointSpeed: Array.from({ length: n }, (_, i) => info[13 + 3 * i]), axleLoad: info[4], contacts };
});
assert.ok(steps[1].axleLoad < -1e3 && steps[2].axleLoad < -1e3);
const options = { rideHeight: 0.55, limit: 0.15, delay: 0, maxTorque: 5000, dt: 2e-3, axleSpeed: 0,
    compiledQuirks: true, steps };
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
// Without the axle load the axle speed of step 1 is far from the table.
const free = world.trackRigStep(json, parts, { ...options, steps: steps.map(s => ({ ...s, axleLoad: 0 })) });
assert.ok(errors(free.steps[1], 1)[1] > 1e3 * TOLERANCE[1][1]);
console.log(`track rig throttle: ${result.bodies.length} bodies`);
