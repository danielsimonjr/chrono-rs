// The solved ChTrackTestRig replayed through Wasm: the same table as the native test (track_rig_dynamics.rs),
// one step from rest of the M113 single-pin rig with the contacts of the C++ step. Tolerances, as in the native
// test: 1e-13 m, 1e-11 m/s and 1e-10 rad/s; the tensioner to 1e-11 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the Wasm memory to read its size.
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILE = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";
const rows = (await readFile(new URL("track-rig-dynamics.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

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
const info = rows.find(r => r[0] === 2 && r[1] === 0);
const n = (info.length - 12) / 3;
const contacts = rows.filter(r => r[0] === 3 && r[1] === 0).map(r => ({ a: r[2], b: r[3], pointA: r.slice(4, 7),
    pointB: r.slice(7, 10), normal: r.slice(10, 13), distance: r[19], radius: r[20] }));
assert.equal(contacts.length, info[11]);
const options = { rideHeight: 0.55, limit: 0.15, delay: 0.02, maxTorque: 5000, dt: 2e-3, axleSpeed: 0, compiledQuirks: true,
    setpoint: Array.from({ length: n }, (_, i) => info[12 + 3 * i]),
    setpointSpeed: Array.from({ length: n }, (_, i) => info[13 + 3 * i]), axleLoad: info[4], contacts };
const result = world.trackRigStep(json, parts, options);
const after = rows.filter(r => r[0] === 1 && r[1] === 0);
assert.equal(result.bodies.length, after.length);
const norm = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
let dp = 0, dv = 0, dw = 0;
for (const r of after) {
    const b = result.bodies[r[2]];
    dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
    dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
    dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
}
assert.ok(dp <= 1e-13 && dv <= 1e-11 && dw <= 1e-10, `${dp} ${dv} ${dw}`);
for (const [got, want] of [[result.tensioner.length, info[6]], [result.tensioner.rate, info[7]],
    [result.tensioner.force, info[8]]]) {
    assert.ok(Math.abs(got - want) <= 1e-11 * Math.max(1, Math.abs(want)), `${got} vs ${want}`);
}
assert.equal(result.axleSpeed, info[5]);

// Rejections: a contact with an unknown body, a post count that differs from the rig, a step of zero.
const reject = extra => assert.throws(() => world.trackRigStep(json, parts, { ...options, ...extra }));
reject({ contacts: [{ ...contacts[0], b: after.length }] });
reject({ setpoint: options.setpoint.slice(1), setpointSpeed: options.setpointSpeed.slice(1) });
reject({ dt: 0 });
// The largest contact count (4,096) is accepted, one more is refused before the Wasm call; one call keeps
// the memory below 96 MiB.
const many = Array(4096).fill(contacts[0]);
assert.equal(world.trackRigStep(json, parts, { ...options, contacts: many }).bodies.length, after.length);
reject({ contacts: [...many, contacts[0]] });
const bytes = memory.buffer.byteLength;
assert.ok(bytes <= 96 << 20, `${bytes >> 20} MiB`);
console.log(`track rig dynamics: ${after.length} bodies, ${contacts.length} contacts, dp ${dp} dv ${dv} dw ${dw}`
    + `, memory ${bytes}`);
