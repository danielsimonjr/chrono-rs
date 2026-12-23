// The solved ChTrackTestRig with double-pin shoes replayed through Wasm: the tables of the native test
// (track_rig_double.rs). track-rig-double.csv: one connector per shoe, a ChLinkRSDA at every pin, three steps of 2 ms
// with the contacts of each C++ step, 60 solver iterations. track-rig-double-two.csv: two connectors per shoe and a
// bushing at every pin (track-rig-double-two.json), four steps without contacts, each with the setpoints of the row
// before, and the tension of every shoe. Tolerances, as in the native test, per step (m, m/s, rad/s).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const ONE = [[2e-13, 1e-10, 1e-9], [2e-12, 1e-9, 1e-8], [4e-9, 2e-6, 2e-5]];
const TWO = [[1e-8, 5e-6, 2e-5], [1e-6, 4e-4, 1.5e-3], [1e-6, 4e-4, 1.5e-3], [1e-6, 4e-4, 1.5e-3]];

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

for (const [name, file, tolerance, maxIterations] of [
    ["one connector", "track-rig-double.csv", ONE, 60], ["two connectors", "track-rig-double-two.csv", TWO, 150]]) {
    const two = tolerance === TWO;
    const json = two ? await readFile(new URL("track-rig-double-two.json", import.meta.url), "utf8")
        : await data("M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json");
    const parts = await catalog(json);
    const rows = await table(file);
    const infos = tolerance.map((_, s) => rows.find(r => r[0] === 2 && r[1] === s));
    const steps = infos.map((info, s) => {
        const n = (info.length - 12) / 3;
        const contacts = rows.filter(r => r[0] === 3 && r[1] === s).map(r => ({ a: r[2], b: r[3],
            pointA: r.slice(4, 7), pointB: r.slice(7, 10), normal: r.slice(10, 13), distance: r[19], radius: r[20] }));
        assert.equal(contacts.length, info[11]);
        const from = two ? infos[s - 1] : info;
        return { setpoint: Array.from({ length: n }, (_, i) => from ? from[12 + 3 * i] : 0),
            setpointSpeed: Array.from({ length: n }, (_, i) => info[13 + 3 * i]), axleLoad: info[4], contacts };
    });
    const options = { rideHeight: 0.55, limit: 0.15, delay: 0.02, maxTorque: 5000, dt: 2e-3, compiledQuirks: true,
        maxIterations, steps };
    const result = world.trackRigStep(json, parts, options);
    for (const s of steps.keys()) {
        const got = result.steps[s], info = infos[s];
        const after = rows.filter(r => r[0] === 1 && r[1] === s);
        assert.equal(got.bodies.length, after.length);
        let dp = 0, dv = Math.max(Math.abs(got.tensioner.rate - info[7]), Math.abs(got.axleSpeed - info[5])), dw = 0;
        for (const r of after) {
            const b = got.bodies[r[2]];
            dp = Math.max(dp, norm(b.position, r.slice(13, 16)));
            dv = Math.max(dv, norm(b.velocity, r.slice(20, 23)));
            dw = Math.max(dw, norm(b.angularVelocity, r.slice(23, 26)));
        }
        console.log(`${name} step ${s}: dp ${dp} dv ${dv} dw ${dw}`);
        const [tp, tv, tw] = tolerance[s];
        assert.ok(dp <= tp && dv <= tv && dw <= tw, `${name} step ${s}: ${dp} ${dv} ${dw}`);
        const pulls = rows.filter(r => r[0] === 6 && r[1] === s);
        assert.equal(got.tensions?.length ?? 0, pulls.length);
        for (const r of pulls)
            assert.ok(norm(got.tensions[r[2]], r.slice(3, 6)) <= (s === 0 ? 5e-3 : 0.5), `tension ${s} ${r[2]}`);
    }
    // Mass, centre and inertia of every shoe with its connectors, and of the assembly.
    const inertia = world.trackRigInertia(json, parts, { compiledQuirks: true });
    const kinds = { 7: "shoe", 8: "assembly" };
    let count = 0;
    for (const r of rows.filter(r => r[0] === 5 && r[2] >= 7)) {
        const p = inertia.find(p => p.kind === kinds[r[2]] && p.index === r[3]);
        assert.ok(Math.abs(p.mass - r[4]) <= 1e-12 * r[4]);
        assert.ok(norm(p.transform.position, r.slice(5, 8)) <= 1e-12 && norm(p.com.position, r.slice(12, 15)) <= 1e-12);
        const scale = Math.max(1, ...r.slice(19, 28).map(Math.abs));
        p.inertia.flat().forEach((v, i) => assert.ok(Math.abs(v - r[19 + i]) <= 1e-12 * scale, `${r[2]} ${r[3]}`));
        count++;
    }
    assert.equal(count, 64);
    if (two) {
        // Two connectors need bushings, which C++ asserts.
        assert.throws(() => world.trackRigStep(json.replace('"Bushing Data"', '"No Data"'), parts, options));
    } else {
        // The largest iteration count is accepted (on one step), one more, zero and a fraction are refused.
        const small = { ...options, steps: [{ ...steps[0], contacts: [] }] };
        assert.equal(world.trackRigStep(json, parts, { ...small, maxIterations: 4096 }).steps.length, 1);
        for (const bad of [0, 4097, 1.5, NaN])
            assert.throws(() => world.trackRigStep(json, parts, { ...small, maxIterations: bad }));
        // The documented connector has the parallel-axis term about X and Z: the shoe inertia differs.
        const exact = world.trackRigInertia(json, parts).find(p => p.kind === "shoe").inertia;
        const term = 2 * 2 * (0.2781 / 2) ** 2, was = inertia.find(p => p.kind === "shoe").inertia;
        assert.ok(Math.abs(was[1][1] - exact[1][1] - term) < 1e-12);
    }
}
console.log("track rig double: one and two connectors");
