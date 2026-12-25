// ChVehicleCosimTerrainNodeGranularOMP through Wasm (createGranularTerrain) against the
// table of vehicle_cosim_granular_omp.rs (src/tests/rust/vehicle-cosim-granular-omp.sh),
// with the same tolerances, then the limits and rejections of the exports.
//
// Kept memory is checked with a small bed that is opened 600 times, not with equal sizes of the large bed. The heap
// takes blocks while its layout settles, at an opening that depends on the compiled code. Measured with 8000
// particles: 4.8 MiB, the last block at opening 17 of 100, in one optimized build, and 3.1 MiB at opening 5 of 60 in
// another build. The small bed takes at most 0.75 MiB in 6000 openings of three builds. A planted leak of 4 KiB for
// each opening takes 3.5 MiB in 600 openings and fails; five openings of the large bed did not show it.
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

// The MESH interface against vehicle-cosim-granular-mesh.csv: sheets pressed into the bed of case 0, as in
// vehicle_cosim_granular_omp.rs. Run 0 SMC, 1 NSC, 2 SMC with a second sheet, whose faces the compiled node leaves behind.
{
    const meshTable = load("vehicle-cosim-granular-mesh.csv");
    const material = { friction: 0.7, restitution: 0.1, youngModulus: 1e7, poissonRatio: 0.3, kn: 2e5, gn: 40, kt: 2e5, gt: 20 };
    const sheets = [[4, 4, 0.03], [2, 3, 0.25]];
    const state = ([nx, ny, x0], t) => {
        const p = [], v = [];
        for (let k = 0; k < nx * ny; k++) {
            const [vx, vy, vz] = [0.05, 0.02 * (k % 2), -0.3 - 0.01 * k];
            p.push(x0 + 0.05 * (k % nx) + vx * t, -0.07 + 0.045 * Math.floor(k / nx) + vy * t, 0.108 + vz * t);
            v.push(vx, vy, vz);
        }
        return [p, v];
    };
    const object = ([nx, ny], i) => {
        const faces = [];
        for (let b = 0; b + 1 < ny; b++) {
            for (let a = 0; a + 1 < nx; a++) {
                const k = a + nx * b;
                faces.push([k, k + nx + 1, k + 1], [k, k + nx, k + nx + 1]);
            }
        }
        return { mass: 6 + i, material, vertexCount: nx * ny, faces };
    };
    for (let run = 0; run < 3; run++) {
        const h = run === 1 ? 1e-3 : 1e-4, used = sheets.slice(0, run === 2 ? 2 : 1);
        // Under the NSC sheet the grains jam at the end (23 kN on a vertex): the APGD iterations then magnify the last bits in
        // which the Wasm sine and cosine differ from the compiled ones. The native run stays equal to the last exchange.
        const bound = step => run !== 1 ? FORCE : step < 35 ? 1e-9 : 0.02;
        const bed = await createGranularTerrain(wasm, spec(0), { stepSize: h, settlingTime: h, compiledQuirks: true, contactMethod: run === 1 ? "NSC" : "SMC" });
        bed.settle();
        bed.openMeshes(used.map(object));
        const forces = rows("F,", run, meshTable);
        let compared = 0;
        for (const [, step, contacts, energy, height] of rows("S,", run, meshTable)) {
            used.forEach((sheet, i) => {
                bed.moveMesh(i, ...state(sheet, step * 1e-3));
                if (step === 0) return;
                const got = bed.meshForces(i), want = forces.filter(f => f[1] === step && f[2] === i);
                assert.deepEqual(got.map(f => f.vertex), want.map(f => f[3]), `run ${run} step ${step} object ${i}`);
                got.forEach((f, k) => {
                    const e = norm(diff(f.force, want[k].slice(4))) / Math.max(norm(want[k].slice(4)), 1);
                    assert.ok(e <= bound(step), `run ${run} step ${step} object ${i}: force ${e}`);
                    compared++;
                });
            });
            bed.advance(1e-3);
            const m = bed.summary();
            assert.equal(m.contacts, contacts);
            assert.ok(Math.abs(m.kineticEnergy - energy) <= bound(step) * Math.max(energy, 1e-9) && Math.abs(m.height - height) <= POSE, `run ${run} step ${step}`);
        }
        assert.equal(compared, forces.length);
        if (run !== 0) continue;
        // Refused with the bed unchanged: other vertex counts, values, objects, and proxies on proxies.
        const before = bed.checkpoint(), [p, v] = state(sheets[0], 0.05);
        assert.throws(() => bed.moveMesh(0, p.slice(3), v.slice(3)));
        assert.throws(() => bed.moveMesh(0, [NaN, ...p.slice(1)], v));
        assert.throws(() => bed.moveMesh(0, p.map((x, k) => k % 3 === 0 && k >= 30 ? 1e308 : x), v));
        assert.throws(() => bed.moveMesh(0, p, v.map((x, k) => k % 3 === 2 && k >= 30 ? -1e308 : x)));
        assert.throws(() => bed.moveMesh(1, p, v));
        assert.throws(() => bed.meshForces(1));
        assert.throws(() => bed.openMeshes([object(sheets[0], 0)]));
        assert.equal(bed.checkpoint(), before);
        const fresh = await createGranularTerrain(wasm, spec(0), { stepSize: h, settlingTime: h });
        const good = object(sheets[0], 0), count = fresh.bodyCount();
        for (const bad of [{ ...good, faces: [] }, { ...good, vertexCount: 15 }, { ...good, vertexCount: 1e9 }, { ...good, vertexCount: 15.5 }, { ...good, mass: 0 },
            { ...good, faces: [[0, -1, 2]] }, { ...good, faces: Array(16384).fill([0, 1, 2]) }, { ...good, material: { ...material, youngModulus: -1 } }]) {
            assert.throws(() => fresh.openMeshes([bad]), undefined, JSON.stringify(bad).slice(0, 200));
            assert.equal(fresh.bodyCount(), count);
        }
        assert.throws(() => fresh.openMeshes([]));
        fresh.openMeshes([good]);
        assert.equal(fresh.bodyCount(), count + 18);
    }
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

// The largest SMC bed: 8000 particles (an upper estimate is checked before sampling), built, settled and stepped within
// 96 MiB with each tangential model (MultiStep keeps 20 history slots per body); a slightly wider bed is refused, and a
// second bed in the same instance, after the refused one, takes no more memory than the first apart from one block of the
// heap. NSC contact keeps rows for every contact: 3840 particles and 10,000 contacts.
const sized = (l, w, t = "OneStep") => spec(1).replace('"Length": 0.36, "Width": 0.16', `"Length": ${l}, "Width": ${w}`).replace('"OneStep"', `"${t}"`);
let particles = 0, memory = 0;
{
    // The same bed with NSC contact, whose solver keeps the rows of every contact.
    const top = await createGranularTerrain(wasm, sized(1.92, 1.6), { stepSize: 5e-4, settlingTime: 5e-4, contactMethod: "NSC" });
    assert.equal(top.summary().particles, 3840);
    memory = top.memoryBytes();
    assert.ok(memory < 96 * MIB, `NSC: ${memory} bytes`);
    assert.equal(top.reopen(sized(1.92, 1.65)), false);
    assert.equal(top.summary().particles, 3840);
    // A close packing of 2844 grains has 15,557 contacts: its step is refused, the bed kept.
    const dense = spec(0).replace('"Length": 0.4, "Width": 0.2', '"Length": 1, "Width": 0.6').replace('"Initial height": 0.12', '"Initial height": 0.24').replace("1.001", "1.0");
    assert.equal(top.reopen(dense), true);
    const before = JSON.stringify(top.summary());
    assert.equal(top.summary().particles, 2844);
    assert.throws(() => top.settle());
    assert.equal(JSON.stringify(top.summary()), before);
    memory = Math.max(memory, top.memoryBytes());
    assert.ok(memory < 96 * MIB, `NSC: ${memory} bytes after a refused step`);
}
// Close packings near the contact limits, where a step takes the most memory: settling files of every step, 383 proxy
// faces, more steps, then the bed again from its checkpoint.
for (const [contactMethod, L, W, H, h, least] of [["SMC", 2, 0.9, 0.2, 5e-4, 17000], ["NSC", 1, 0.92, 0.12, 1e-3, 9900]]) {
    const text = spec(0).replace('"Length": 0.4, "Width": 0.2', `"Length": ${L}, "Width": ${W}`).replace('"Initial height": 0.12', `"Initial height": ${H}`).replace("1.001", "1.0");
    const bed = await createGranularTerrain(wasm, text, { stepSize: h, settlingTime: 2.5 * h, contactMethod });
    assert.equal(bed.settle({ outputFps: 1e9 }), 3);
    assert.equal(bed.settlingFiles().length, 3);
    const state = bed.checkpoint();
    // Faces above the bed, clear of the grains.
    const material = { friction: 0.7, restitution: 0.1, youngModulus: 1e7, poissonRatio: 0.3, kn: 2e5, gn: 40, kt: 2e5, gt: 20 };
    const mesh = n => [{ mass: 5, material, vertexCount: 3, faces: Array(n).fill([0, 1, 2]) }];
    bed.openMeshes(mesh(383));
    bed.moveMesh(0, [0.1, 0, 1, 0.2, 0, 1, 0.1, 0.1, 1], Array(9).fill(0));
    let most = 0;
    for (let k = 0; k < 3; k++) {
        bed.advance(h);
        most = Math.max(most, bed.summary().contacts);
    }
    assert.ok(most > least, `${contactMethod}: ${most} contacts`);
    assert.equal(bed.reopen(text, { checkpoint: state }), true);
    bed.settle({ outputFps: 1e9 });
    memory = Math.max(memory, bed.memoryBytes());
    assert.ok(bed.memoryBytes() < 96 * MIB, `${contactMethod}: ${bed.memoryBytes()} bytes with ${most} contacts`);
    // Further faces count as particles.
    const before = bed.bodyCount();
    assert.throws(() => bed.openMeshes(mesh(8384)));
    assert.equal(bed.bodyCount(), before);
}
for (const t of ["OneStep", "MultiStep"]) {
    const top = await createGranularTerrain(wasm, sized(4, 1.6, t), { stepSize: 5e-4, settlingTime: 5e-4 });
    particles = top.summary().particles;
    assert.equal(particles, 8000);
    assert.equal(top.settle(), 1);
    top.advance(1e-3);
    assert.ok(top.summary().contacts > 7000, `${t}: ${top.summary().contacts} contacts`);
    const first = top.memoryBytes();
    memory = Math.max(memory, first);
    assert.ok(first < 96 * MIB, `${t}: ${first} bytes`);
    assert.equal(top.reopen(sized(4, 1.65, t)), false);
    assert.equal(top.summary().particles, particles);
    // The heap takes a few more blocks while its layout settles, at reopenings that depend on the compiled code:
    // measured 4.8 MiB in the first 17 of 100 reopenings and none after. So only the limit is checked here; the
    // small bed below shows that nothing is kept.
    for (let k = 0; k < 5; k++) {
        assert.equal(top.reopen(sized(4, 1.6, t)), true);
        assert.equal(top.settle(), 1);
        top.advance(1e-3);
        memory = Math.max(memory, top.memoryBytes());
        assert.ok(memory < 96 * MIB, `${t}: ${memory} bytes after ${k + 1} reopenings`);
    }
    if (t === "MultiStep") {
        // Its checkpoint read back, then settling files up to their limit of 8 MiB, which refuses the settling.
        const state = top.checkpoint();
        assert.equal(top.reopen(sized(4, 1.6, t), { settlingTime: 60 * 5e-4, checkpoint: state }), true);
        const start = top.checkpoint();
        assert.throws(() => top.settle({ outputFps: 1e9 }));
        assert.equal(top.checkpoint(), start);
        memory = Math.max(memory, top.memoryBytes());
        assert.ok(memory < 96 * MIB, `${memory} bytes with settling files`);
    }
}
// A bed that kept memory would grow with every opening. A small one is opened 600 times. The layout of the heap may
// still change late: measured at most 0.75 MiB in 6000 openings of three builds. The allowance is 1 MiB, so that 4 KiB
// kept by each opening fail.
for (const t of ["OneStep", "MultiStep"]) {
    const bed = await createGranularTerrain(wasm, sized(0.4, 0.8, t), { stepSize: 5e-4, settlingTime: 5e-4 });
    const cycle = () => {
        assert.equal(bed.settle(), 1);
        bed.advance(1e-3);
        return bed.memoryBytes();
    };
    const first = cycle();
    let last = first;
    for (let k = 0; k < 600; k++) {
        assert.equal(bed.reopen(sized(0.4, 0.8, t)), true);
        last = cycle();
    }
    assert.ok(last - first <= MIB, `${t}: ${first} bytes, then ${last} after 600 reopenings`);
}
console.log(`vehicle_cosim_granular_omp.mjs: four SMC and two NSC beds and three mesh runs within tolerance; ${particles} particles in ${(memory / MIB).toFixed(0)} MiB`);
