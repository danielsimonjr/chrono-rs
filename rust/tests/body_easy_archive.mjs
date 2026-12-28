// Archives with bodies of the ChBodyEasy classes: rust/tests/body-easy-archive.csv.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("body-easy-archive.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 56);

// Relative to the larger of 1 and the value. Measured: 1.6e-14.
const tolerance = 1.5e-13;
const names = [["Sphere", "Ellipsoid", "Cylinder", "Mesh", "Box", "ClusterOfSpheres"],
    ["ConvexHull", "ConvexHullAuxRef", "ConvexHull"], ["Box", "ConvexHullAuxRef", "ConvexHull"]]
    .map(list => list.map(name => "ChBodyEasy" + name));
let worst = 0, samples = 0;
function advance(sim, id, resume, step) {
    const { time, bodies } = sim.step(1 / 128);
    const row = rows.find(r => r[0] === id && r[1] === resume && r[2] === step);
    // Per body: 13 values of the motion, the mass and three moments, which the archive keeps, and the reference pose.
    assert.equal(row.length, 4 + 24 * bodies.length);
    const compare = (got, at) => got.forEach((g, k) => {
        const error = Math.abs(g - row[at + k]) / Math.max(1, Math.abs(row[at + k]));
        assert.ok(error <= tolerance, `system ${id}, restart ${resume}, step ${step}, column ${at + k}: ${g}`);
        worst = Math.max(worst, error);
        samples++;
    });
    compare([time], 3);
    const records = JSON.parse(sim.checkpointJson()).sys.assembly.bodies;
    bodies.forEach((b, i) => {
        const at = 4 + 24 * i, frame = sim.referenceFrame(i), { mass, inertia } = records[i].variables;
        compare([...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity], at);
        compare([mass, inertia.data[0], inertia.data[4], inertia.data[8], ...frame.position, ...frame.orientation], at + 13);
    });
}
for (let id = 0; id < 3; id++) {
    const text = await read(`body-easy-archive-${id}.json`), file = `body-easy-archive-resume-${id}.json`;
    // The archive written again, before any step.
    const first = await loadSystemArchive(source, text);
    const live = await loadSystemArchive(source, first.toJson());
    assert.deepEqual(live.bodyClasses(), names[id]);
    for (let step = 1; step <= 16; step++) {
        advance(live, id, 0, step);
        if (step !== 8) continue;
        const saved = live.checkpointJson();
        if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
        for (const checkpoint of [await read(file), saved]) {
            const restored = await loadSystemCheckpoint(source, checkpoint);
            assert.deepEqual(restored.bodyClasses(), names[id]);
            // The compiled reader fails on a hull, so those rows are of the system that went on.
            for (let k = 9; k <= 16; k++) advance(restored, id, id === 0 ? 1 : 0, k);
        }
    }
    const document = JSON.parse(text), body = document.sys.assembly.bodies[0];
    for (const edit of [b => delete b["_version_" + b._type], b => { b._type = "ChBodyEasyCone"; },
        b => { if (b.m_mesh) delete b.m_mesh; else b.m_mesh = { _reference_ID: 0 }; }]) {
        const copy = structuredClone(document);
        edit(copy.sys.assembly.bodies[0]);
        await assert.rejects(loadSystemArchive(source, JSON.stringify(copy)), RangeError, body._type);
    }
}
// Version 0 omitted the threshold. Version 1 requires it and preserves it across a restart.
{
    const document = JSON.parse(await read("body-easy-archive-0.json"));
    document.sys._version_ChSystemNSC = 1;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(document)), RangeError);
    document.sys.min_bounce_speed = 0.375;
    const live = await loadSystemArchive(source, JSON.stringify(document));
    assert.equal(JSON.parse(live.toJson()).sys.min_bounce_speed, 0.375);
    live.step(1 / 128);
    const saved = live.checkpointJson();
    assert.equal(JSON.parse(saved).sys.min_bounce_speed, 0.375);
    await loadSystemCheckpoint(source, saved);
    document.sys.min_bounce_speed = -1;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(document)), RangeError);
}
console.log(`Wasm ChBodyEasy archives: ${samples} samples, largest error ${worst}`);
