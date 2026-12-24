// ChPart inertia properties of the parts of the rig track assembly through Wasm: the same table as the native
// test (track_rig_inertia.rs) for the M113 single-pin assembly, the M113_RS assembly with a distance idler, the
// assembly with rotational damper suspensions and the assembly with rollers. Tolerances, as in the native test:
// masses 1e-12 relative, positions 1e-14 m, rotations 1e-15, part inertias 1e-12 kg m^2, the compiled
// assembly inertia 1e-13 of its largest entry.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const rows = (await readFile(new URL("track-rig-inertia.csv", import.meta.url), "utf8"))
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

const ASSEMBLIES = ["M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "../../rust/tests/track-rig-rotational.json", "../../rust/tests/track-rig-rollers.json"];
const KINDS = ["sprocket", "brake", "idler", "idlerWheel", "suspension", "roadWheel", "roller", "shoe", "assembly"];
const turn = (q, r) => Math.min(Math.hypot(...q.map((x, i) => x - r[i])), Math.hypot(...q.map((x, i) => x + r[i])));
const dist = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
let compared = 0;
for (const [c, name] of ASSEMBLIES.entries()) {
    const json = await data(name);
    const parts = await catalog(json);
    const got = world.trackRigInertia(json, parts, { compiledQuirks: true });
    const mine = rows.filter(r => r[0] === c);
    assert.equal(got.length, mine.length);
    for (const [i, r] of mine.entries()) {
        const p = got[i];
        assert.equal(p.kind, KINDS[r[1]]);
        assert.equal(p.index, r[2]);
        const label = `case ${c} ${p.kind} ${p.index}`;
        assert.ok(Math.abs(p.mass - r[3]) <= 1e-12 * Math.max(1, Math.abs(r[3])), label);
        assert.ok(dist(p.transform.position, r.slice(4, 7)) <= 1e-14 && dist(p.com.position, r.slice(11, 14)) <= 1e-14, label);
        assert.ok(turn(p.transform.rotation, r.slice(7, 11)) <= 1e-15 && turn(p.com.rotation, r.slice(14, 18)) <= 1e-15, label);
        const want = r.slice(18, 27);
        const e = Math.max(...p.inertia.flat().map((x, k) => Math.abs(x - want[k])));
        const scale = Math.max(1, ...want.map(Math.abs));
        assert.ok(r[1] === 8 ? e <= 1e-13 * scale : e <= 1e-12, `${label}: ${e}`);
        compared++;
    }
    // The documented assembly inertia is about the assembly centre and positive.
    const doc = world.trackRigInertia(json, parts).at(-1);
    assert.equal(doc.kind, "assembly");
    assert.ok(doc.inertia[1][1] > 2.5e3 && doc.inertia[1][1] < 4e3);
    assert.deepEqual(doc.com.rotation, [1, 0, 0, 0]);
}
// A flag that is not a boolean, and a catalog without the shoe file, are refused.
const json = await data(ASSEMBLIES[0]);
const parts = await catalog(json);
assert.throws(() => world.trackRigInertia(json, parts, { compiledQuirks: 1 }));
const { ["M113/track_shoe/M113_TrackShoeSinglePin.json"]: _, ...short } = parts;
assert.throws(() => world.trackRigInertia(json, short));
console.log(`track rig inertia: ${compared} parts`);
