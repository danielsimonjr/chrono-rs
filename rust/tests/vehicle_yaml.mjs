// The vehicles of a YAML file through Wasm (createVehicleYamlParser) against the real ChParserVehicleYAML of
// src/tests/rust/vehicle-yaml.sh: the cases and tolerances of vehicle_yaml.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleYamlParser } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const data = name => text(`../../data/${name}`).catch(() => null);
const sections = all => Object.fromEntries(all.split(/^=== /m).slice(1).map(s => {
    const end = s.indexOf("\n");
    return [s.slice(0, end), s.slice(end + 1)];
}));
const scenes = sections(await text("vehicle-yaml-scenes.txt")), texts = sections(await text("vehicle-yaml.txt"));
const table = (await text("vehicle-yaml.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = (kind, k) => table.filter(r => r[0] === kind && r[1] === k);

// The tolerances stand once, in the native test.
const native = await text("vehicle_yaml.rs");
const block = /const TOLERANCES[^=]*= \[\n([^]*?)\n\];/.exec(native)[1].replace(/\/\/.*$/gm, "");
const TOLERANCES = JSON.parse(`[${block.trim().replace(/,\s*(?=\]|$)/g, "")}]`);
const TERRAIN = Number(/const TERRAIN: f64 = (\S+);/.exec(native)[1]);
assert.ok(TOLERANCES.length === 8 && TOLERANCES.every(t => t.length === 5) && TERRAIN > 0);

// An 8-bit gray palette image of data/vehicle in the plain PGM format. Its rows are stored bottom-up.
async function plainImage(name) {
    const bmp = await readFile(new URL(`../../data/vehicle/${name}`, import.meta.url));
    const [offset, width, height] = [10, 18, 22].map(at => bmp.readUInt32LE(at));
    assert.equal(bmp.readUInt16LE(28), 8);
    const line = r => Array.from({ length: width }, (_, c) => bmp[54 + 4 * bmp[offset + r * Math.ceil(width / 4) * 4 + c]]);
    const rows = Array.from({ length: height }, (_, r) => line(height - 1 - r).join(" "));
    return `P2 # ${name}\n${width} ${height}\n255\n${rows.join("\n")}\n`;
}

// The files that the model file names, and those that these name relative to data/vehicle.
const MODELS = ["polaris", "hmmwv", "marder", "m113", "axles", "polaris", "hmmwv", "hills"];
async function filesOf(k, model = scenes[`${MODELS[k]}.yaml`]) {
    const files = {}, open = [["", model]];
    while (open.length) {
        const [prefix, body] = open.pop();
        for (const name of body.split('"').filter((_, i) => i % 2)) {
            if (name.endsWith(".bmp")) files[name] = await plainImage(name);
            const mesh = /^terrain\/.*\.obj$/.test(name);
            if (!mesh && !name.endsWith(".json") || name in files) continue;
            const found = await data(prefix + name);
            if (found === null) continue;
            files[name] = found;
            if (!mesh) open.push(["vehicle/", found]);
        }
    }
    return files;
}
const yamls = Object.fromEntries(Object.entries(scenes).filter(([name]) => !/^\d/.test(name)));
const QUIRKS = { compiledQuirks: true };
const open = (k, files, extra = {}, options = QUIRKS) =>
    createVehicleYamlParser(source, scenes[`${k === 6 ? 1 : k}.yaml`], { ...yamls, ...files, ...extra }, "", options);

const STEPS = [200, 200, 40, 40, 100, 200, 60, 200];
const driver = (k, n) => {
    const u = n / STEPS[k];
    return k === 6 ? { throttle: 0.8, steering: n < 50 ? 0.3 : -0.6 }
        : { throttle: Math.min(1, 4 * u), steering: 0.6 * Math.sin(2 * Math.PI * u), braking: Math.max(0, 3.2 * (u - 0.75)) };
};
const distance = (v, r) => Math.hypot(v.x - r[0], v.y - r[1], v.z - r[2]);
// The vector part of conj(q) * r.
const turn = (q, [w, x, y, z]) => Math.hypot(q.w * x - q.x * w - q.y * z + q.z * y, q.w * y + q.x * z - q.y * w - q.z * x,
    q.w * z - q.x * y + q.y * x - q.z * w);

let memory = 0;
const report = [];
for (let k = 0; k < 8; k++) {
    const p = await open(k, await filesOf(k)), head = rows(0, k)[0];
    let i = p.info();
    assert.deepEqual([i.hasModelData, !i.hasVehicle, i.outputEnabled, i.timestep], [!!head[2], !!head[3], !!head[6], head[7]]);
    p.setOutputDir("OUT");
    assert.equal(p.printOutputFileInfo(), texts[k]);
    p.createVehicle();
    i = p.info();
    assert.deepEqual([i.hasVehicle, i.type === "Tracked", !i.hasTerrain], [true, !!head[4], !!head[5]]);
    const o = i.outputs, out = rows(5, k)[0];
    assert.deepEqual([+o.chassis, o.axles + o.tracks, o.steerings, +o.driveline], out.slice(2, 6));
    for (const r of rows(3, k)) {
        const kind = i.visuals[{ 0: "chassis", 1: "suspension", 3: "wheel" }[r[2]] ?? "track"];
        assert.equal(kind, r[2] === 0 || r[2] === 3 ? "mesh" : "primitives");
        if (k !== 4) assert.equal(kind === "mesh", r[3] > 0);
        assert.ok(kind === "mesh" || r[4] > 0);
    }
    assert.equal(i.visuals.tire, i.type === "Tracked" ? null : "mesh");
    let ground = 0;
    for (const [, , x, y, z, height, nx, ny, nz, friction] of rows(4, k)) {
        const s = p.terrain({ x, y, z });
        ground = Math.max(ground, Math.abs(s.height - height), distance(s.normal, [nx, ny, nz]), Math.abs(s.friction - friction));
    }
    assert.ok(ground <= TERRAIN, `terrain ${ground}`);
    const worst = compare(p, rows(1, k), rows(2, k), STEPS[k], n => driver(k, n), k === 2 || k === 3 ? head[8] : 0);
    worst.forEach((w, g) => assert.ok(w <= TOLERANCES[k][g], `case ${k} error ${g}: ${w} above ${TOLERANCES[k][g]}`));
    report.push(worst.map(w => w.toExponential(1)).join(" "));
    memory = Math.max(memory, p.memoryBytes());
}

function compare(p, heads, parts, steps, inputs, bodies) {
    const worst = Array(5).fill(0), seen = [0, 0];
    const raise = (g, error) => worst[g] = Math.max(worst[g], error);
    for (let n = 0; n <= steps; n++) {
        if (n > 0) p.advance(inputs(n - 1));
        if (!heads.some(r => r[2] === n) && !parts.some(r => r[2] === n)) continue;
        const v = p.vehicle();
        for (const r of heads.filter(r => r[2] === n)) {
            seen[0]++;
            assert.ok(Math.abs(v.time - r[3]) <= 1e-12 && Math.abs(v.mass - r[17]) <= 1e-12 * r[17] && v.gear === r[15]);
            raise(0, distance(v.position, r.slice(4)));
            raise(1, turn(v.rotation, r.slice(7)));
            raise(2, Math.abs(v.speed - r[11]));
            for (const [a, b] of [[v.outputTorque, r[12]], [v.motorSpeed, r[13]], [v.motorshaftSpeed, r[14]], [v.driveshaftSpeed, r[16]]])
                raise(4, Math.abs(a - b) / Math.max(1, Math.abs(b)));
        }
        if (bodies) assert.equal(v.parts.length, bodies);
        for (const r of parts.filter(r => r[2] === n)) {
            seen[1]++;
            const m = v.parts[r[3]];
            raise(0, distance(m.position, r.slice(4)));
            raise(1, turn(m.rotation, r.slice(7)));
            raise(2, distance(m.velocity, r.slice(11)));
            raise(3, distance(m.angularVelocity, r.slice(14)));
        }
    }
    assert.deepEqual(seen, [heads.length, parts.length]);
    return worst;
}

// Repeat case 1 with one shaft component and one simple map.
const mixed = (await text("vehicle-yaml-mixed.csv")).trim().split("\n").map(l => l.split(",").map(Number));
for (const [k, component, invalid] of [
    [8, "AutomaticTransmission", "vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json"],
    [9, "Engine", "vehicle/sedan/powertrain/Sedan_ManualTransmissionShafts.json"],
]) {
    const model = scenes["hmmwv.yaml"].replace(component + "Shafts", component + "SimpleMap");
    const files = await filesOf(1, model), extra = { "hmmwv.yaml": model };
    const p = await open(1, files, extra);
    p.createVehicle();
    const records = kind => mixed.filter(r => r[0] === kind && r[1] === k);
    assert.deepEqual([records(1).length, records(2).length], [11, 12]);
    assert.equal(p.info().timestep, records(0)[0][7]);
    const worst = compare(p, records(1), records(2), STEPS[1], n => driver(1, n), 0);
    worst.forEach((w, g) => assert.ok(w <= TOLERANCES[1][g], `mixed case ${k} error ${g}: ${w}`));
    // The map gearbox upshifts on this trace. The shaft gearbox stays in first.
    const final = p.vehicle();
    assert.equal(final.gear, k === 8 ? 2 : 1);
    assert.notEqual(final.motorSpeed, final.motorshaftSpeed);
    const transmission = Object.keys(files).find(name => name.includes("AutomaticTransmission"));
    files[transmission] = await data(invalid);
    const rejected = await open(1, files, extra);
    assert.throws(() => rejected.createVehicle(), /powertrain/);
    assert.equal(rejected.info().hasVehicle, false);
}

// Case 3 with the complete ANCF band vehicle. Each shell has four nodes.
const band = (await text("vehicle-yaml-band.csv")).trim().split("\n").map(l => l.split(",").map(Number));
for (const [length, width] of [[1, 1], [2, 1], [1, 2], [2, 2], [3, 1], [4, 1], [1, 3], [1, 4], [3, 4]]) {
    const model = scenes["m113.yaml"].replace("SinglePin_BDS", "BandANCF");
    const files = await filesOf(3, model);
    // Replay the stock grid in SMC and retain the smaller Release NSC controls.
    const solver = length === 3 && width === 4
        ? scenes["lu_smc.yaml"].replace("5e-4", "1e-5")
        : scenes["lu_nsc.yaml"].replace("1e-3", "1e-5");
    const extra = { "m113.yaml": model, "lu_nsc.yaml": solver };
    const shoe = "M113/track_shoe/M113_TrackShoeBandANCF.json";
    const web = (l, w) => files[shoe].replace('"Number Elements Length": 3', `"Number Elements Length": ${l}`)
        .replace('"Number Elements Width": 4', `"Number Elements Width": ${w}`);
    if (length === 1 && width === 1) {
        for (const unsupported of [web(5, 1), web(1, 5), web(3, 2), web(2, 3), web(3, 5), web(4, 4)]) {
            const rejected = await open(3, { ...files, [shoe]: unsupported }, extra);
            assert.throws(() => rejected.createVehicle(), /ANCF4 webs/);
            assert.equal(rejected.info().hasVehicle, false);
        }
    }
    files[shoe] = web(length, width);
    const p = await open(3, files, extra);
    p.createVehicle();
    assert.equal(p.info().timestep, 1e-5);
    const selected = band.filter(r => r[1] === 10 * length + width);
    const heads = selected.filter(r => r[0] === 1), parts = selected.filter(r => r[0] === 2);
    assert.deepEqual([heads.length, parts.length], [3, 180]);
    const bounds = JSON.parse(/const BAND_BOUNDS[^=]*= (\[[^;]+\]);/.exec(native)[1]);
    const worst = compare(p, heads, parts, 2, () => ({}), 238);
    worst.forEach((w, i) => assert.ok(w <= bounds[i], `ANCF ${length}x${width} error ${i}: ${w} above ${bounds[i]}`));
    console.log(`ANCF band ${length}x${width}`, worst, p.memoryBytes() / 2 ** 20, "MiB");
}

// The inputs of a step act in that step, and one step late in the compiled classes.
{
    const files = await filesOf(3);
    const speed = async options => {
        const p = await open(3, files, {}, options);
        p.createVehicle();
        for (const throttle of [0, 1]) p.advance({ throttle });
        return p.vehicle().motorSpeed;
    };
    const documented = await speed({}), compiled = await speed(QUIRKS);
    assert.ok(documented > 10 * Math.abs(compiled));
}

// The inputs are limited to their ranges.
{
    const files = await filesOf(3);
    const after = async inputs => {
        const p = await open(3, files);
        p.createVehicle();
        for (let i = 0; i < 2; i++) p.advance(inputs);
        return p.vehicle();
    };
    const limits = await after({ throttle: 1, steering: -1, braking: 0, clutch: 1 });
    assert.deepEqual(await after({ throttle: 2, steering: -3, braking: -1, clutch: 9 }), limits);
    assert.notDeepEqual(await after({ throttle: 0.5, steering: -1, braking: 0, clutch: 1 }), limits);
}

// A refused call keeps the vehicle.
const files = await filesOf(0), tire = "vehicle/Polaris/Polaris_TMeasyTire.json";
{
    const p = await open(0, files);
    assert.throws(() => p.vehicle(), /there is no vehicle/);
    assert.throws(() => p.terrain({ x: 0, y: 0, z: 1 }), /there is no terrain/);
    p.createVehicle();
    p.advance({ throttle: 1 });
    const before = p.vehicle();
    for (const name of ["throttle", "steering", "braking", "clutch"])
        for (const bad of [NaN, Infinity]) assert.throws(() => p.advance({ [name]: bad }), RangeError);
    for (const step of [0, -1, NaN, Infinity, 1e300]) assert.throws(() => p.advance({}, step), RangeError);
    for (const x of [NaN, Infinity]) assert.throws(() => p.terrain({ x, y: 0, z: 0 }), RangeError);
    assert.deepEqual(p.vehicle(), before);
    const changes = [["Polaris/Polaris_Chassis.json", "{}"], [tire, "{"], [tire, `${files[tire]} /* open`],
        ["vehicle/Polaris/Polaris_EngineSimpleMap.json", "{}"],
        ["vehicle/terrain/RigidPlane.json", "{}"]];
    for (const [name, body] of changes) {
        const q = await open(0, files, { [name]: body });
        assert.throws(() => q.createVehicle(), RangeError, name);
        assert.equal(q.info().hasVehicle, false);
    }
    // Images that are not the plain PGM format, or that do not hold the levels of their size.
    const hills = await filesOf(7), map = "terrain/height_maps/bump64.bmp";
    for (const [from, to] of [["P2", "P5"], ["255", "127"], ["64 64", "64 65"], ["64 64", "64 63"], ["64 64", "0 64"],
        ["64 64", "4294967296 4294967296"], ["\n255\n", "\n255\n999"]]) {
        const q = await open(7, hills, { [map]: hills[map].replace(from, to) });
        assert.throws(() => q.createVehicle(), RangeError, to);
    }
    // The loader reads the kind of the vehicle from its file.
    const vehicle = "vehicle/Polaris/Polaris.json";
    await open(0, files, { [vehicle]: `/* closed */ ${files[vehicle]} // line` });
    for (const body of [`${files[vehicle]} /* open`, `/* open ${files[vehicle]}`, `${files[vehicle]} /`])
        await assert.rejects(open(0, files, { [vehicle]: body }), RangeError);
    await assert.rejects(open(0, {}), RangeError);
    await assert.rejects(createVehicleYamlParser(source, "", { ...yamls, ...files }), RangeError);
    const solver = text => open(5, files, { "bb.yaml": text(scenes["bb.yaml"]) });
    (await solver(t => t.replace("4000", "4096"))).createVehicle();
    await assert.rejects(solver(t => t.replace("4000", "4097")), RangeError);
    for (const kind of ["PSOR", "APGD"]) {
        const q = await solver(t => t.replace("Barzilai_Borwein", kind));
        assert.throws(() => q.createVehicle(), RangeError);
    }
}

// The largest input: 8 MiB of files, and one byte more.
{
    const wrapper = scenes["2.yaml"], own = { ...yamls, ...await filesOf(2) };
    const size = [wrapper, "", ...Object.entries(own).flat()].reduce((n, t) => n + t.length + 1, 0);
    const room = 8 * 1024 * 1024 - size - "filler".length - 2;
    const p = await open(2, own, { filler: "x".repeat(room) });
    p.createVehicle();
    p.advance();
    memory = Math.max(memory, p.memoryBytes());
    await assert.rejects(open(2, own, { filler: "x".repeat(room + 1) }), RangeError);
}
assert.ok(memory < 96 * 2 ** 20, `${memory} bytes`);
console.log(`vehicle_yaml.mjs: ${report.join(" | ")}; ${(memory / 2 ** 20).toFixed(1)} MiB`);
