// The solved ChTrackTestRig with a band track replayed through Wasm: the table of the native test (track_rig_band.rs),
// 105 shoes of the M113 with a bushing at each of 210 pins, a tread and a web segment that start in motion, four steps
// of 2 ms without contacts, each with the setpoints of the row before, and the tension of every shoe. Tolerances, as in
// the native test, per step (m, m/s, rad/s): 2e-7, 1e-4, 2.5e-3 in step 0 and 5e-7, 3e-4, 8e-3 later; the tension 400 N
// in step 0 and 1100 N later.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
async function catalog(text, parts = {}) {
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(parts[name], parts);
        }
    }
    return parts;
}

const norm = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));

const json = await data("M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json");
const parts = await catalog(json);
const rows = await table("track-rig-band.csv");
const velocities = rows.filter(r => r[0] === 1 && r[1] === -1 && r.slice(20, 26).some(v => v !== 0))
    .map(r => ({ body: r[2], velocity: r.slice(20, 23), angularVelocity: r.slice(23, 26) }));
assert.deepEqual(velocities.map(v => v.body), [14, 117]);
const infos = [0, 1, 2, 3].map(s => rows.find(r => r[0] === 2 && r[1] === s));
const steps = infos.map((info, s) => ({ axleLoad: info[4], contacts: [],
    setpoint: [0, 1, 2, 3, 4].map(i => s ? infos[s - 1][12 + 3 * i] : 0),
    setpointSpeed: [0, 1, 2, 3, 4].map(i => info[13 + 3 * i]) }));
const options = { rideHeight: 0.55, limit: 0.15, delay: 0.02, maxTorque: 5000, dt: 2e-3, compiledQuirks: true, velocities,
    steps };
const result = world.trackRigStep(json, parts, options);
result.steps.forEach((got, s) => {
    let dp = 0, dv = Math.abs(got.tensioner.rate - infos[s][7]), dw = 0;
    const after = rows.filter(r => r[0] === 1 && r[1] === s);
    assert.equal(got.bodies.length, after.length);
    for (const r of after) {
        const b = got.bodies[r[2]];
        dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
        dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
        dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
    }
    const pull = Math.max(...rows.filter(r => r[0] === 6 && r[1] === s)
        .map(r => norm(got.tensions[r[2]], r.slice(3, 6))));
    console.log(`step ${s}: dp ${dp} dv ${dv} dw ${dw} tension ${pull}`);
    const [tp, tv, tw, tf] = s === 0 ? [2e-7, 1e-4, 2.5e-3, 400] : [5e-7, 3e-4, 8e-3, 1100];
    assert.ok(dp <= tp && dv <= tv && dw <= tw && pull <= tf, `step ${s}: ${dp} ${dv} ${dw} ${pull}`);
});
assert.equal(result.steps[0].tensions.length, 105);
// Mass, centre and inertia of every shoe with its web segment.
const shoes = world.trackRigInertia(json, parts, { compiledQuirks: true }).filter(p => p.kind === "shoe");
const table7 = rows.filter(r => r[0] === 5 && r[2] === 7);
assert.equal(shoes.length, table7.length);
for (const r of table7) {
    const p = shoes[r[3]];
    assert.ok(Math.abs(p.mass - r[4]) <= 1e-14 && norm(p.com.position, r.slice(12, 15)) <= 1e-12);
    assert.ok(norm(p.inertia.flat(), r.slice(19, 28)) <= 1e-12);
}
// A velocity that is not finite, or of a body that does not exist, is refused.
for (const bad of [{ ...velocities[0], body: 1e4 }, { ...velocities[0], body: 0.5 },
    { ...velocities[0], velocity: [0, NaN, 0] }, { ...velocities[0], velocity: [0, 0] }])
    assert.throws(() => world.trackRigStep(json, parts, { ...options, velocities: [bad] }));
console.log("track rig band: 105 shoes");
