// Replay rust/tests/output-hdf5.csv through Wasm, as output_hdf5.rs does. The text must
// equal the C++ ChOutputASCII files and the FRAMES HDF5 bytes the Rust file that
// output_hdf5.rs compares with the C++ ChOutputHDF5 file. In the SERIES file every value
// is exact except the Cardan angles, within ROT_TOLERANCE.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createOutput, readHdf5 } from "../web/chrono.mjs";

// Cardan angles come from asin and atan2, whose Wasm implementations (compiler-builtins
// libm) may differ from the native C library by one ulp.
const ROT_TOLERANCE = 1e-15;  // rad, absolute: a few ulp of pi

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const text = name => readFile(here(name), "utf8");
const bytes = async name => new Uint8Array(await readFile(here(name)));

function parseFrames(csv) {
    const meshes = ["beam", "_obj_"];
    const frames = [];
    for (const line of csv.trim().split("\n")) {
        const r = line.split(",").map(Number);
        const kind = r[1];
        if (kind === 12) {
            if (meshes[r[2]] === "_obj_") meshes[r[2]] += r[3];
            continue;
        }
        if (kind === 0) {
            frames.push({ frame: r[0], time: r[2], sets: [{}, {}], channels: [] });
            continue;
        }
        const f = frames.at(-1), c = f.sets[0], id = r[2];
        const push = (key, item, set = c) => (set[key] ??= []).push(item);
        switch (kind) {
            case 1: push("bodies", { id: r[4], name: ["pendulum", "slider", "wheel"][r[2] + r[3]],
                com: r.slice(5, 24), ref: r.slice(24, 43) }, f.sets[r[2]]); break;
            case 2: push("shafts", { id, name: ["input", "output"][c.shafts?.length ?? 0], values: r.slice(3, 7) }); break;
            case 3: push("joints", { id, name: "hinge", values: r.slice(3, 15), violations: r.slice(16, 16 + r[15]) }); break;
            case 4: push("couples", { id, name: "gear", shafts: ["input", "output"], values: r.slice(3, 8) }); break;
            case 5: push("tsdas", { id, name: "spring", values: r.slice(3, 12) }); break;
            case 6: push("rsdas", { id, name: "torsion", values: r.slice(3, 6) }); break;
            case 7: push("bushings", { id, name: "bushing", values: r.slice(3, 9) }); break;
            case 8: push("linMotors", { id, name: "pusher", values: r.slice(3, 6) }); break;
            case 9: push("rotMotors", { id, name: "spinner", values: r.slice(3, 6) }); break;
            case 10: {
                c.meshNodes ??= [];
                c.meshNodes[r[2]] ??= { mesh: meshes[r[2]], nodes: [] };
                const node = { id: r[4], values: r.slice(5, 11) };
                if (r[11] === 1) node.rot = r.slice(12, 19);
                if (r[19] === 1) node.slope = r.slice(20, 23);
                c.meshNodes[r[2]].nodes.push(node);
                break;
            }
            case 11: f.channels.push({ name: ["energy", "stroke"][r[2]], units: ["J", "m"][r[2]], value: r[3] }); break;
            default: assert.fail(`kind ${kind}`);
        }
    }
    assert.equal(frames.length, 5);
    return frames;
}

const frames = parseFrames(await text("output-hdf5.csv"));
const probe = process.env.CHRONO_OUTPUT_PROBE;
const live = probe ? parseFrames(await readFile(probe + "/cpp.csv", "utf8")) : frames;
const ordered = await createOutput(module, { format: "hdf5", mode: "frames" });
const combined = await createOutput(module, { format: "hdf5", mode: "frames" });
for (const f of live) {
    const [first, second] = f.sets;
    const single = { ...first, bodies: [...first.bodies, ...second.bodies] };
    assert.equal(ordered.write(f.frame, f.time, f.sets, f.channels), true);
    assert.equal(combined.write(f.frame, f.time, [single], f.channels), true);
}
assert.deepEqual(ordered.finish(), combined.finish());
if (probe) {
    // The script compares every native compound field and padding byte to the live C++ outputs.
    assert.deepEqual(ordered.finish(), new Uint8Array(await readFile(probe + "/native/output.FRAMES.h5")));
    const current = await createOutput(module, { format: "hdf5", mode: "series" });
    for (const f of live) assert.equal(current.write(f.frame, f.time, f.sets, f.channels), true);
    await compareSeries(current.finish(), new Uint8Array(await readFile(probe + "/native/output.SERIES.h5")), live);
}

const outputs = await Promise.all([["ascii", "frames"], ["ascii", "series"], ["hdf5", "frames"], ["hdf5", "series"]]
    .map(([format, mode]) => createOutput(module, { format, mode, compiledQuirks: true })));
for (const f of frames) {
    for (const o of outputs) assert.equal(o.write(f.frame, f.time, f.sets, f.channels), true);
}
const [framesTxt, seriesTxt, framesH5, seriesH5] = outputs.map(o => o.finish());
assert.equal(framesTxt, await text("output-hdf5.FRAMES.txt"));
assert.equal(seriesTxt, await text("output-hdf5.SERIES.txt"));
assert.deepEqual(framesH5, await bytes("output-hdf5-rust.FRAMES.h5"));
await compareSeries(seriesH5, await bytes("output-hdf5-rust.SERIES.h5"), frames);

async function compareSeries(actual, expected, samples) {
    const unnamed = samples[0].sets[0].meshNodes[1].mesh;
    assert.equal(actual.length, expected.length);
    const datasets = [
        ...["pendulum", "slider", "wheel"].flatMap(b => ["pos", "rot", "lin_vel", "ang_vel"].map(q => `Bodies/${b}/${q}`)),
        "Channels/energy", "Channels/stroke", "Time/time",
        ...["pos", "lin_vel", "slope"].map(q => `FEA_Nodes/${unnamed}/node_4/${q}`),
        ...["pos", "lin_vel"].map(q => `FEA_Nodes/beam/node_7/${q}`),
        ...["pos", "rot", "lin_vel", "ang_vel"].map(q => `FEA_Nodes/beam/node_9/${q}`),
        ...["force1", "torque1", "force2", "torque2"].map(q => `Joints/hinge/${q}`),
        ...["ang", "vel", "torque"].map(q => `RSDAs/torsion/${q}`),
        ...["input", "output"].flatMap(s => ["pos", "vel"].map(q => `Shafts/${s}/${q}`)),
        ...["point1", "point2", "len", "vel", "force"].map(q => `TSDAs/spring/${q}`),
    ];
    let rotError = 0;
    for (const path of datasets) {
        const [a, b] = await Promise.all([actual, expected].map(file => readHdf5(module, file, path)));
        assert.deepEqual(a.shape, b.shape, path);
        if (!path.endsWith("/rot")) {
            assert.deepEqual(a.values, b.values, path);
            continue;
        }
        a.values.forEach((x, i) => rotError = Math.max(rotError, Math.abs(x - b.values[i])));
    }
    assert.ok(rotError <= ROT_TOLERANCE, `rotation error ${rotError}`);
    console.log(`SERIES rotation error ${rotError}`);
}

for (const format of ["ascii", "hdf5"]) {
    const empty = await createOutput(module, { format, mode: "series" });
    assert.equal(empty.write(0, 0, [], []), true);
    const before = empty.finish();
    assert.equal(empty.write(1, -1, frames[0].sets, []), false);
    assert.deepEqual(empty.finish(), before);
    assert.equal(empty.write(1, 1, [], []), true);

    const db = await createOutput(module, { format, mode: "series" });
    const { sets, channels } = frames[0];
    assert.equal(db.write(0, 0, sets, channels), true);
    let sample = 1;
    for (const change of [
        s => s.pop(),
        s => s.push(s[0]),
        s => s.reverse(),
        s => s[0].bodies[0].id++,
        s => s[0].shafts.reverse(),
        s => s[0].joints[0].name += "!",
        s => s[0].tsdas[0].id++,
        s => s[0].rsdas[0].id++,
        s => s[0].meshNodes[0].mesh += "!",
        s => s[0].meshNodes[0].meshId = 18,
        s => s[0].meshNodes[0].meshId = 2 ** 32,
        s => s[0].meshNodes[0].nodes[0].id++,
        s => delete s[0].meshNodes[0].nodes[1].rot,
        s => delete s[0].meshNodes[1].nodes[0].slope,
        (_, c) => c.pop(),
        (_, c) => c[1].units += "!",
        (_, c) => c[0].name += "!",
    ]) {
        const bad = structuredClone(sets), changed = structuredClone(channels);
        change(bad, changed);
        const kept = db.finish();
        assert.equal(db.write(sample, -1, bad, changed), false);
        assert.deepEqual(db.finish(), kept);
        assert.equal(db.write(sample, sample, sets, channels), true);
        ++sample;
    }
}

// Refusals leave the database unchanged.
const f = frames[1];
const series = await createOutput(module, { format: "ascii", mode: "series" });
assert.equal(series.write(0, 0, f.sets, f.channels), true);
const before = series.finish();
assert.equal(series.write(1, 0.1, f.sets, f.channels.slice(1)), false);
assert.equal(series.write(1, 0.1, f.sets.slice(0, 1), f.channels), false);
const bad = structuredClone(f.sets[1]);
bad.bodies[0].ref[3] = 2;
assert.equal(series.write(1, 0.1, [f.sets[0], bad], f.channels), false);
const short = structuredClone(f.sets[0]);
short.bodies[0].com.pop();
assert.equal(series.write(1, 0.1, [short, f.sets[1]], f.channels), false);
assert.equal(series.finish(), before);

const h = await createOutput(module, { format: "hdf5", mode: "frames", compiledQuirks: true });
assert.equal(h.write(3, 0, f.sets, f.channels), true);
const kept = h.finish();
assert.equal(h.write(3, 0.5, f.sets, []), false);
assert.equal(h.write(4, 0, [f.sets[1], f.sets[0]], []), false);
assert.equal(h.write(5, 0, f.sets, [{ name: "a/b", units: "", value: 0 }]), false);
const malformed = [
    ["joints", 0, j => { j.violations = 1; }],
    ["meshNodes", 0, m => { m.nodes[1].rot = m.nodes[1].rot.slice(1); }],
    ["meshNodes", 0, m => { m.nodes[1].rot = null; }],
    ["meshNodes", 0, m => { m.nodes[0].slope = [1, 2]; }],
];
for (const [key, index, spoil] of malformed) {
    const set = structuredClone(f.sets[0]);
    spoil(set[key][index]);
    assert.equal(h.write(6, 0, [set, f.sets[1]], []), false, key);
}
assert.deepEqual(h.finish(), kept);
// A NaN channel is written, as natively.
assert.equal(h.write(7, 0, f.sets, [{ name: "e", units: "", value: NaN }]), true);
assert.throws(() => h.write(6, 0, f.sets, [{ name: "e", units: "", value: Infinity }]), RangeError);
await assert.rejects(createOutput(module, { format: "csv" }), RangeError);

{
    const db = await createOutput(module, { format: "hdf5", mode: "series" });
    const { sets, channels } = frames[0];
    const duplicate = structuredClone(sets[0]);
    duplicate.meshNodes.push(duplicate.meshNodes[0]);
    assert.equal(db.write(0, 0, [duplicate], []), false);
    assert.equal(db.write(0, 0, sets, [channels[0], channels[0]]), false);
    const identified = structuredClone(sets);
    identified[0].meshNodes[0].meshId = 17;
    assert.equal(db.write(0, 0, identified, channels), true);
    identified[0].meshNodes[0].meshId = 18;
    assert.equal(db.write(1, 1, identified, channels), false);
    identified[0].meshNodes[0].meshId = 17;
    assert.equal(db.write(1, 1, identified, channels), true);
    assert.ok(db.finish().length > 0);
}

// Reproduce the C++ marker frames, including multiple sets with an empty set
// in the middle. The native reader also checks the HDF5 compound layout.
{
    const rows = (await text("output-markers.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 3);
    const marker = (r, name) => ({ id: r[1], name, values: r.slice(2) });
    const front = marker(rows[0], "front"), rear = marker(rows[1], "rear");
    const first = { markers: [front] }, second = { markers: [rear] };
    for (const format of ["ascii", "hdf5"]) {
        const db = await createOutput(module, { format, mode: "frames" });
        assert.equal(db.write(0, 0, [{}]), true);
        assert.equal(db.write(1, 0.125, [{ markers: [{ ...front, values: front.values.slice(1) }] }]), false);
        assert.equal(db.write(1, 0.125, [{ markers: Array(16384).fill(front) }]), false);
        assert.equal(db.write(1, 0.125, [first]), true);
        assert.equal(db.write(2, 0.25, [second, {}, first]), true);
        if (format === "ascii")
            assert.equal(db.finish(), await text("output-markers.FRAMES.txt"));
        else
            assert.deepEqual(db.finish(), await bytes("output-markers.FRAMES.h5"));
    }
}
