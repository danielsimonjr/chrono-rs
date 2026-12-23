// ChVehicleCosimTerrainNodeGranularOMP through Wasm (createGranularTerrain) against the
// table of vehicle_cosim_granular_omp.rs (src/tests/rust/vehicle-cosim-granular-omp.sh),
// with the same tolerances, then the limits and rejections of the exports.
// Usage: node rust/tests/vehicle_cosim_granular_omp.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createGranularTerrain } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const load = name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
const table = load("vehicle-cosim-granular-omp.csv");
// Two of the beds with NSC contact.
const nscTable = load("vehicle-cosim-granular-nsc.csv");
// Declared before comparing; see vehicle_cosim_granular_omp.rs.
const POSE = 1e-15, SPEED = 1e-13, ENERGY = 1e-13, FORCE = 1e-12;
const MIB = 1 << 20;

const rows = (kind, c, t = table) => t.filter(l => l.startsWith(kind)).map(l => l.split(",").slice(1).map(Number)).filter(r => r[0] === c);
const spec = c => {
    const hex = table.find(l => l.startsWith(`J,${c},`)).split(",")[2];
    return Buffer.from(hex, "hex").toString("utf8");
};
// The lines of a file of the compiled node, each token followed by the delimiter of the writer.
const file = (kind, skip, t = table) => t.filter(l => l.startsWith(kind)).map(l => l.split(",").slice(skip).map(t => `${t} `).join("") + "\n").join("");
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const diff = (a, b) => a.map((x, i) => x - b[i]);

for (const [t, contactMethod, c] of [[table, "SMC", 0], [table, "SMC", 1], [table, "SMC", 2], [table, "SMC", 3], [nscTable, "NSC", 0], [nscTable, "NSC", 1]]) {
    // The bounds of vehicle_cosim_granular_omp.rs for each contact method.
    const [pose, speed, energy, force] = contactMethod === "SMC" ? [POSE, SPEED, ENERGY, FORCE] : [1e-12, 1e-10, 1e-9, 1e-9];
    const [, h, n, initHeight, eta, depth] = rows("C,", c, t)[0];
    const bed = await createGranularTerrain(wasm, spec(c), { stepSize: h, settlingTime: h, compiledQuirks: c === 3, contactMethod });
    assert.equal(bed.settle(), 1);
    const e = { pose: 0, speed: 0, energy: 0, force: 0 };
    let s0 = bed.summary();
    assert.equal(s0.particles, n, `case ${c}: particles`);
    e.pose = Math.max(Math.abs(s0.initHeight - initHeight), Math.abs(s0.depth - depth));
    e.energy = Math.abs(s0.packingDensity - eta) / eta;
    const bodies = rows("B,", c, t);
    for (const s of rows("S,", c, t)) {
        const step = s[1];
        if (step > 1) bed.advance(h);
        const m = bed.summary();
        assert.ok(Math.abs(m.time - s[2]) < 1e-15);
        assert.equal(m.contacts, s[3], `case ${c} step ${step}: contacts`);
        e.energy = Math.max(e.energy, Math.abs(m.kineticEnergy - s[4]) / Math.max(s[4], 1e-9));
        e.pose = Math.max(e.pose, Math.abs(m.height - s[5]));
        const box = bed.body(0);
        e.force = Math.max(e.force, norm(diff(box.force, s.slice(6, 9))) / Math.max(norm(s.slice(6, 9)), 1));
        e.force = Math.max(e.force, norm(diff(box.torque, s.slice(9, 12))) / Math.max(norm(s.slice(9, 12)), 1));
        for (const b of bodies.filter(b => b[1] === step)) {
            const got = bed.body(b[2]);
            assert.equal(got.tag, b[3]);
            e.pose = Math.max(e.pose, norm(diff(got.position, b.slice(4, 7))), ...diff(got.rotation, b.slice(7, 11)).map(Math.abs));
            e.speed = Math.max(e.speed, norm(diff(got.velocity, b.slice(11, 14))), norm(diff(got.angularVelocity, b.slice(14, 17))));
        }
    }
    assert.ok(e.pose <= pose && e.speed <= speed && e.energy <= energy && e.force <= force, `${contactMethod} case ${c}: ${JSON.stringify(e)}`);
    assert.ok(bed.memoryBytes() < 96 * MIB);
    // WriteCheckpoint and OnOutputData after step 50, character for character.
    assert.equal(bed.checkpoint(), file(`K,${c},`, 2, t));
    assert.equal(bed.particleFile(), file(`O,${c},`, 2, t));
    assert.deepEqual(bed.settlingFiles(), []);
    // A bed built from the checkpoint holds the printed state.
    const again = await createGranularTerrain(wasm, spec(c), { stepSize: h, compiledQuirks: c === 3, contactMethod, checkpoint: bed.checkpoint() });
    assert.equal(again.particleFile(), bed.particleFile());
    assert.throws(() => again.settlingInfo());
}
// EnableSettlingOutput: 25 steps of case 1 at 200 files per second.
{
    const settled = await createGranularTerrain(wasm, spec(1), { stepSize: 5e-4, settlingTime: 25 * 5e-4 });
    assert.equal(settled.settle({ outputFps: 200 }), 25);
    assert.deepEqual(settled.settlingFiles(), [1, 2, 3].map(k => file(`N,1,${k},`, 3)));
    const values = settled.settlingInfo(0.25).trimEnd().split("\n").map(l => l.split(" ").pop());
    const compiled = table.filter(l => l.startsWith("I,1,")).map(l => l.split(",")).map(([, , k, v]) => k === "9" ? "YES" : v);
    assert.deepEqual(values, [...compiled, "0.25"]);
    const state = settled.checkpoint();
    assert.throws(() => settled.settle({ outputFps: -1 }));
    assert.throws(() => settled.settle({ outputFps: NaN }));
    assert.throws(() => settled.settlingInfo(NaN));
    // Checkpoints of another bed, cut short or with a text for a number.
    for (const checkpoint of ["", state.replace("\n72 ", "\n73 "), state.slice(0, -40), state.replace("\n200 ", "\nx ")]) {
        assert.equal(settled.reopen(spec(1), { checkpoint }), false);
    }
    assert.equal(settled.reopen(spec(1) + "\0" + state), false);
    assert.equal(settled.checkpoint(), state);
    assert.equal(settled.settlingFiles().length, 3);
    assert.equal(settled.reopen(spec(1), { checkpoint: state }), true);
    assert.deepEqual(settled.settlingFiles(), []);
}

// Rejections keep the previous bed of the instance.
const bed = await createGranularTerrain(wasm, spec(1), { stepSize: 5e-4, settlingTime: 5e-4 });
bed.settle();
const count = bed.bodyCount();
const before = JSON.stringify([bed.summary(), bed.body(count - 1)]);
for (const [text, options] of [
    [spec(1).replace('"Length": 0.36, "Width": 0.16', '"Length": 40, "Width": 4'), {}],
    [spec(1), { stepSize: 0 }],
    [spec(1), { settlingTime: NaN }],
    [spec(1) + " ".repeat(65536), {}],
    [spec(1).replace("GRANULAR_OMP", "RIGID"), {}],
    [spec(1).replace('"Radius": 0.02', '"Radius": -0.02'), {}],
    ["not json", {}],
]) {
    assert.equal(bed.reopen(text, options), false);
    assert.equal(bed.bodyCount(), count);
    assert.equal(JSON.stringify([bed.summary(), bed.body(count - 1)]), before);
}
assert.throws(() => bed.body(count));
assert.throws(() => bed.advance(NaN));
assert.throws(() => bed.advance(-1));
assert.equal(JSON.stringify([bed.summary(), bed.body(count - 1)]), before);
await assert.rejects(createGranularTerrain(wasm, spec(1), { stepSize: 0 }));
await assert.rejects(createGranularTerrain(wasm, spec(1), { contactMethod: "nsc" }));
// Settling longer than 2^20 steps is refused, with the bed kept.
const long = await createGranularTerrain(wasm, spec(1), { stepSize: 1e-6, settlingTime: 10 });
const fresh = JSON.stringify(long.summary());
assert.throws(() => long.settle());
assert.equal(JSON.stringify(long.summary()), fresh);

// The largest bed: 3840 particles, the 4096 bodies of SystemSmc less the container and room
// for proxies (an upper estimate is checked before sampling), built, settled and stepped
// within 96 MiB with each tangential model (MultiStep keeps 20 history slots per body); a
// slightly wider bed is refused, and a second bed in the same instance, after the refused
// one, takes no more memory than the first apart from one block of the heap.
const sized = (l, w, t = "OneStep") => spec(1).replace('"Length": 0.36, "Width": 0.16', `"Length": ${l}, "Width": ${w}`).replace('"OneStep"', `"${t}"`);
let particles = 0, memory = 0;
{
    // The same bed with NSC contact, whose solver keeps the rows of every contact.
    const top = await createGranularTerrain(wasm, sized(1.92, 1.6), { stepSize: 5e-4, settlingTime: 5e-4, contactMethod: "NSC" });
    assert.equal(top.settle(), 1);
    assert.ok(top.summary().contacts > 3000);
    memory = top.memoryBytes();
    assert.ok(memory < 96 * MIB, `NSC: ${memory} bytes`);
}
for (const t of ["OneStep", "MultiStep"]) {
    const top = await createGranularTerrain(wasm, sized(1.92, 1.6, t), { stepSize: 5e-4, settlingTime: 5e-4 });
    particles = top.summary().particles;
    assert.equal(particles, 3840);
    assert.equal(top.settle(), 1);
    top.advance(1e-3);
    assert.ok(top.summary().contacts > 3000, `${t}: ${top.summary().contacts} contacts`);
    const first = top.memoryBytes();
    memory = Math.max(memory, first);
    assert.ok(first < 96 * MIB, `${t}: ${first} bytes`);
    assert.equal(top.reopen(sized(1.92, 1.65, t)), false);
    assert.equal(top.summary().particles, particles);
    const later = [];
    for (let k = 0; k < 5; k++) {
        assert.equal(top.reopen(sized(1.92, 1.6, t)), true);
        assert.equal(top.settle(), 1);
        top.advance(1e-3);
        later.push(top.memoryBytes());
    }
    // The heap may take one more block of at most 1 MiB for its new layout; a bed that kept memory would grow each time.
    assert.ok(later[4] - first <= MIB && later.slice(2).every(m => m === later[2]), `${t}: ${first} bytes, then ${later}`);
    memory = Math.max(memory, later[4]);
    if (t === "MultiStep") {
        // Its checkpoint read back, then settling files up to their limit of 8 MiB, which refuses the settling.
        const state = top.checkpoint();
        assert.equal(top.reopen(sized(1.92, 1.6, t), { settlingTime: 60 * 5e-4, checkpoint: state }), true);
        const start = top.checkpoint();
        assert.throws(() => top.settle({ outputFps: 1e9 }));
        assert.equal(top.checkpoint(), start);
        memory = Math.max(memory, top.memoryBytes());
        assert.ok(memory < 96 * MIB, `${memory} bytes with settling files`);
    }
}
console.log(`vehicle_cosim_granular_omp.mjs: four SMC and two NSC beds within tolerance; ${particles} particles in ${(memory / MIB).toFixed(0)} MiB`);
