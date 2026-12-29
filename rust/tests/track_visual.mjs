// The primitive visualization shapes of seven track assemblies through Wasm: the table of the native test
// (track_visual.rs), every body up to the third shoe, the tensioner and the shocks. Tolerance 1e-14 m.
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
const turn = ([w, x, y, z], v) => {
    const c = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const t = c([x, y, z], v).map(n => 2 * n);
    return v.map((n, i) => n + w * t[i] + c([x, y, z], t)[i]);
};
const rows = await table("track-visual.csv");
const files = ["M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "../../rust/tests/track-rig-rotational.json", "../../rust/tests/track-rig-rollers.json",
    "../../rust/tests/track-rig-double-two.json"];
const types = ["sphere", "box", "cylinder", "outline", "mesh"];
let worst = 0, count = 0;
for (const [test, file] of files.entries()) {
    const json = await data(file), parts = await catalog(json);
    const v = world.trackRigVisuals(json, parts);
    const mine = kind => rows.filter(r => r[0] === kind && r[1] === test);
    const bodies = Map.groupBy(v.shapes, s => s.body);
    const close = (a, b) => { worst = Math.max(worst, norm(a, b)); };
    for (const r of mine(0)) {
        const s = bodies.get(r[2])[r[3]], p = r.slice(5, 8), q = r.slice(8, 12);
        assert.equal(s.type, types[r[4]], `${file} ${r}`);
        assert.deepEqual(s.color, r[15] ? r.slice(16, 19) : null);
        if (s.type === "box") {
            close(s.position, p);
            close(s.size, r.slice(12, 15));
            for (const axis of [[1, 0, 0], [0, 1, 0]]) close(turn(s.rotation, axis), turn(q, axis));
        } else if (s.type === "cylinder") {
            const half = turn(q, [0, 0, r[13] / 2]);
            close([s.radius], [r[12]]);
            close(s.ends[0], p.map((x, i) => x - half[i]));
            close(s.ends[1], p.map((x, i) => x + half[i]));
        } else if (s.type === "outline") {
            close(s.position, p);
            close(turn(s.rotation, [0, 1, 0]), turn(q, [0, 1, 0]));
            assert.equal(s.pieces, r[12]);
        } else {
            const same = c => c[2] === r[2] && c[3] === r[3];
            const vertices = mine(1).filter(same), faces = mine(2).filter(same);
            assert.deepEqual([s.vertices.length, s.faces.length], [vertices.length, faces.length]);
            vertices.forEach((c, i) => close(s.vertices[i], c.slice(5, 8)));
            assert.deepEqual(s.faces, faces.map(c => c.slice(5, 8)));
        }
        count++;
    }
    for (const body of new Set(mine(0).map(r => r[2])))
        assert.equal(bodies.get(body).length, mine(0).filter(r => r[2] === body).length);
    const links = [v.tensioner, ...v.shocks];
    assert.equal(links.filter(Boolean).length, mine(3).length);
    for (const r of mine(3))
        assert.deepEqual(links[r[2]], r[3] ? { type: "spring", radius: r[4], resolution: r[5], turns: r[6] }
            : { type: "segment" });
}
assert.ok(worst <= 1e-14, `${worst}`);
// Only the chosen parts are drawn, and an unknown part or a value that is not a boolean is refused.
const json = await data(files[0]), parts = await catalog(json);
const none = { sprocket: false, idler: false, suspension: false, idlerWheel: false, roadWheel: false, roller: false,
    shoe: false };
assert.deepEqual(world.trackRigVisuals(json, parts, none),
    { shapes: [], tensioner: null, shocks: [null, null, null, null, null] });
assert.deepEqual([...new Set(world.trackRigVisuals(json, parts, { ...none, sprocket: true }).shapes.map(s => s.body))], [1]);
// The optional idler OBJ is absent from the catalog. Both primitive rims remain visible.
const idler = "M113/idler_wheel/M113_DoubleIdlerWheel_Left.json";
const missing = parts[idler].replace("vehicle/M113/meshes/Idler_L.obj", "missing-idler.obj");
assert.notEqual(missing, parts[idler]);
const rims = world.trackRigVisuals(json, { ...parts, [idler]: missing }, { ...none, idlerWheel: true });
assert.deepEqual(rims.shapes.map(s => s.type), ["cylinder", "cylinder"]);
assert.throws(() => world.trackRigVisuals(json, parts, { wheels: true }));
assert.throws(() => world.trackRigVisuals(json, parts, { shoe: 1 }));
console.log(`track visual: ${count} shapes, worst ${worst}`);
