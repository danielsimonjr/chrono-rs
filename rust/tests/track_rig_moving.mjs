// The solved ChTrackTestRig on a moving state replayed through Wasm: the same table as the native test
// (track_rig_moving.rs), three steps of 2 ms in a row of the M113 single-pin rig with the contacts of each C++
// step. Tolerances, as in the native test, per step (m, m/s, rad/s): 1e-13, 1e-11, 1e-10; 4e-10, 2e-7, 4e-6;
// 2e-8, 1e-5, 2e-4. The raw export refuses counts that would wrap a 32-bit length and more than 4,096
// contacts in one call.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the Wasm exports to call the raw export and read the memory size.
let raw;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    raw = result.exports ?? result.instance.exports;
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILE = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";
const rows = (await readFile(new URL("track-rig-moving.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = [[1e-13, 1e-11, 1e-10], [4e-10, 2e-7, 4e-6], [2e-8, 1e-5, 2e-4]];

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
const options = { rideHeight: 0.55, limit: 0.15, delay: 0.02, maxTorque: 5000, dt: 2e-3, axleSpeed: 0, steps };
const result = world.trackRigStep(json, parts, options);
assert.equal(result.steps.length, 3);
const norm = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
for (const [s, { info }] of steps.entries()) {
    const got = result.steps[s];
    const after = rows.filter(r => r[0] === 1 && r[1] === s);
    assert.equal(got.bodies.length, after.length);
    let dp = 0, dv = Math.max(Math.abs(got.tensioner.rate - info[7]), Math.abs(got.axleSpeed - info[5])), dw = 0;
    for (const r of after) {
        const b = got.bodies[r[2]];
        dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
        dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
        dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
    }
    const [tp, tv, tw] = TOLERANCE[s];
    assert.ok(dp <= tp && dv <= tv && dw <= tw, `step ${s}: ${dp} ${dv} ${dw}`);
    console.log(`step ${s}: dp ${dp} dv ${dv} dw ${dw}`);
}
assert.deepEqual(result.bodies, result.steps[2].bodies);

// Rejections through JavaScript: an unknown body, a post count that differs between steps, no step, 65
// steps, 4,097 contacts in all.
const reject = extra => assert.throws(() => world.trackRigStep(json, parts, { ...options, ...extra }));
reject({ steps: [{ ...steps[0], contacts: [{ ...steps[0].contacts[0], b: 82 }] }] });
reject({ steps: [steps[0], { ...steps[1], setpoint: steps[1].setpoint.slice(1) }] });
reject({ steps: [] });
reject({ steps: Array(65).fill({ ...steps[0], contacts: [] }) });
const many = Array(2048).fill(steps[0].contacts[0]);
reject({ steps: [{ ...steps[0], contacts: many }, { ...steps[1], contacts: [...many, many[0]] }] });
// 4,096 contacts in all are accepted.
assert.equal(world.trackRigStep(json, parts, { ...options, steps: [{ ...steps[0], contacts: many },
    { ...steps[1], contacts: many }] }).steps.length, 2);

// Rejections of the raw export, with the catalog of the last call in place: counts of 2^32 - 1 for the
// posts, the steps and the contacts (a 32-bit product would wrap), 4,097 contacts in one step or in two,
// and input that is too short or too long.
const call = values => {
    const offset = raw.mesh_values(values.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, values.length).set(values);
    return raw.track_rig_step();
};
const head = [0.55, 0.15, 0.02, 5000, 2e-3, 0];
const contact = [0, 14, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0];
const block = (count, rows = count) => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, count,
    ...Array.from({ length: rows }, () => contact).flat()];
const M = 4294967295;
assert.notEqual(call([...head, 5, 1, ...block(1)]), 0);
for (const values of [
    [...head, M, 1, ...block(1)],
    [...head, 5, M, ...block(1)],
    [...head, 5, 1, ...block(M, 1)],
    [...head, 5, 1, ...block(4097)],
    [...head, 5, 2, ...block(2048), ...block(2049)],
    [...head, 5, 1, ...block(2, 1)],
    [...head, 5, 1, ...block(1), 0],
    [...head, 5],
]) {
    assert.equal(call(values), 0);
}
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes <= 96 << 20, `${bytes >> 20} MiB`);
console.log(`track rig moving: ${result.bodies.length} bodies, memory ${bytes}`);
