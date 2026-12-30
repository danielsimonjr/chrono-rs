// The M113 TrackedVehicle files replayed through Wasm from the real Chrono file constructor. The CSV is the file that
// the native test reads. Tolerance: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILES = ["SinglePin", "DoublePin", "DoublePin_BDS", "BandBushing", "BandANCF"];
const rows = (await readFile(new URL("track-vehicle.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

// Every file named by the vehicle, its assemblies and their parts.
async function catalog(text) {
    const parts = {};
    const pending = [text];
    while (pending.length > 0) {
        for (const [, name] of pending.pop().matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
            if (parts[name] === undefined) {
                parts[name] = await data(name);
                pending.push(parts[name]);
            }
        }
    }
    return parts;
}

let worst = 0;
for (const r of rows) {
    const json = await data(`M113/vehicle/M113_Vehicle_${FILES[r[0]]}.json`);
    const v = world.trackedVehicle(json, await catalog(json), { position: r.slice(4, 7), rotation: r.slice(7, 11) });
    const expected = [...r.slice(1, 4), ...r.slice(11)];
    assert.equal(v.numbers.length, expected.length);
    v.numbers.forEach((a, k) => {
        const error = Math.abs(a - expected[k]) / Math.max(1, Math.abs(expected[k]));
        worst = Math.max(worst, error);
        assert.ok(error <= 1e-12, `file ${r[0]} number ${k}: ${a} vs ${expected[k]}`);
    });
}
assert.equal(rows.length, FILES.length);
console.log(`track vehicle: ${rows.length} files, largest relative error ${worst.toExponential(3)}`);

// Rejections: a missing part file, a wrong template, a bad pose.
const single = await data("M113/vehicle/M113_Vehicle_SinglePin.json");
const parts = await catalog(single);
const some = { ...parts };
delete some["M113/chassis/M113_Chassis.json"];
assert.throws(() => world.trackedVehicle(single, some));
assert.throws(() => world.trackedVehicle(single.replace("\"TrackedVehicle\"", "\"WheeledVehicle\""), parts));
assert.throws(() => world.trackedVehicle(single, parts, { position: [0, 0, NaN], rotation: [1, 0, 0, 0] }));
const v = world.trackedVehicle(single, parts);
assert.deepEqual(v.offsets, [1.0795, -1.0795]);
assert.equal(v.driveline.template, "SimpleTrackDriveline");
console.log("track vehicle rejections: ok");

// Signed initial speed in the actual installed world. The first shoe on
// each side starts at rest in C++, even when the chassis is moving.
const speeds = (await readFile(new URL("track-vehicle-speed.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(speeds.length, 4);
for (const [index, r] of speeds.entries()) {
    assert.equal(r[0], index);
    const coupled = await createShaftCoupledSystem(module, [0, 0, 0]);
    const json = await data(`M113/vehicle/M113_Vehicle_${FILES[index]}.json`);
    const files = await catalog(json);
    const options = { position: rows[index].slice(4, 7), rotation: rows[index].slice(7, 11), speed: r[1] };
    assert.throws(() => coupled.addTrackedVehicle(json, {}, options), RangeError);
    assert.throws(() => coupled.addTrackedVehicle(json, files, { speed: NaN }), RangeError);
    assert.throws(() => coupled.addTrackedVehicle(json, files, { rotation: [2, 0, 0, 0] }), RangeError);
    const vehicle = coupled.addTrackedVehicle(json, files, options);
    assert.equal(vehicle.chassis, 0);
    const state = vehicle.state();
    assert.equal(state.powertrainTorque, 0);
    state.position.forEach((value, k) => assert.ok(Math.abs(value - options.position[k]) <= 1e-12));
    const body = coupled.world.state(vehicle.chassis);
    const values = [...body.position, ...body.velocity];
    for (const shoes of vehicle.shoes) {
        values.push(shoes.length, ...coupled.world.state(shoes[0]).velocity);
    }
    assert.equal(values.length, r.length - 2);
    values.forEach((a, k) => assert.ok(Math.abs(a - r[k + 2]) <= 1e-12, `${FILES[index]} value ${k}: ${a} vs ${r[k + 2]}`));
    assert.throws(() => coupled.addTrackedVehicle(json, files, options), RangeError);
}

const smooth = await createShaftCoupledSystem(module);
smooth.world.setSmc();
const ancf = await data("M113/vehicle/M113_Vehicle_BandANCF.json");
const flexible = await catalog(ancf);
assert.throws(() => smooth.addTrackedVehicle(ancf, flexible), RangeError);
assert.equal(smooth.addTrackedVehicle(single, parts).chassis, 0);

// A system using the linear spring-damper law has neither NSC nor SMC.
const coarse = await createShaftCoupledSystem(module);
coarse.world.setJointSolver("psor");
const shoe = "M113/track_shoe/M113_TrackShoeBandANCF.json";
flexible[shoe] = flexible[shoe].replace('"Number Elements Length": 3', '"Number Elements Length": 1')
    .replace('"Number Elements Width": 4', '"Number Elements Width": 1');
coarse.world.setNsc(null);
assert.throws(() => coarse.addTrackedVehicle(ancf, flexible), RangeError);
coarse.world.setSmc();
assert.equal(coarse.addTrackedVehicle(ancf, flexible).chassis, 0);

// TrackedVehicle::Initialize assigns the speed to the chassis. All treads
// and the translational and slope rates of the two meshes start at rest.
const bandSpeeds = (await readFile(new URL("track-vehicle-band-speed.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const bandGrids = [[1, 1], [2, 1], [1, 2], [2, 2], [3, 1], [4, 1], [1, 3], [1, 4], [3, 4]];
assert.equal(bandSpeeds.length, 2 * bandGrids.length);
for (const [index, r] of bandSpeeds.entries()) {
    const [length, width] = bandGrids[Math.floor(index / 2)];
    assert.equal(r[0], length);
    assert.equal(r[1], width);
    assert.equal(r[2], [3.25, -1.75][index % 2]);
    const files = await catalog(ancf);
    files[shoe] = files[shoe].replace('"Number Elements Length": 3', '"Number Elements Length": ' + length)
        .replace('"Number Elements Width": 4', '"Number Elements Width": ' + width);
    const coupled = await createShaftCoupledSystem(module, [0, 0, 0]);
    coupled.world.setJointSolver("psor");
    if (length === 3 && width === 4) coupled.world.setSmc();
    else coupled.world.setNsc();
    const vehicle = coupled.addTrackedVehicle(ancf, files, {
        position: rows[4].slice(4, 7), rotation: rows[4].slice(7, 11), speed: r[2],
    });
    const body = coupled.world.state(vehicle.chassis);
    const values = [...body.position, ...body.velocity];
    const meshes = coupled.world.meshIds();
    assert.equal(meshes.length, 2);
    for (const [side, shoes] of vehicle.shoes.entries()) {
        if (length === 3 && width === 4) {
            for (const id of shoes) {
                assert.deepEqual(coupled.world.hertzMaterial(id), { young: 1e7, poisson: Math.fround(0.3) });
                const { kn, kt, gn, gt } = coupled.world.smcMaterial(id);
                assert.deepEqual([kn, kt, gn, gt], [2e5, 2e5, 40, 20]);
            }
        }
        const tread = Math.max(...shoes.map(id => Math.hypot(...coupled.world.state(id).velocity)));
        const mesh = coupled.world.mesh(meshes[side]);
        const { nodes, elements } = mesh.counts();
        const state = mesh.state();
        const rates = state.v;
        if (length === 3 && width === 4) {
            const first = mesh.node(0, "xyzD");
            assert.deepEqual(first.x, state.x.slice(0, 6));
            assert.deepEqual(first.v, rates.slice(0, 6));
            const a = mesh.nodeAcceleration(0);
            assert.equal(a.length, 6);
            const changed = [...first.x];
            changed[0] += 0.01;
            assert.throws(() => mesh.setNodeState(0, { x: changed, v: first.v, a }), RangeError);
            assert.throws(() => mesh.setState(state), RangeError);
            assert.deepEqual(mesh.node(0, "xyzD"), first);
            assert.deepEqual(mesh.state(), state);
        }
        assert.equal(rates.length, 6 * nodes);
        values.push(shoes.length, tread, nodes, elements, Math.max(...rates.map(Math.abs)));
    }
    assert.equal(r.length, 19);
    assert.equal(values.length, r.length - 3);
    values.forEach((v, k) => assert.ok(Math.abs(v - r[k + 3]) <= 1e-12, `band ${index} value ${k}: ${v} vs ${r[k + 3]}`));
}
