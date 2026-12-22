// The M113 TrackedVehicle files replayed through Wasm from the real Chrono file constructor. The CSV is the file that
// the native test reads. Tolerance: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILES = ["SinglePin", "DoublePin", "DoublePin_BDS", "BandBushing"];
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
assert.equal(rows.length, 4);
console.log(`track vehicle: ${rows.length} files, largest relative error ${worst.toExponential(3)}`);

// Rejections: the ANCF band assembly, a missing part file, a wrong template, a bad pose.
const ancf = await data("M113/vehicle/M113_Vehicle_BandANCF.json");
const ancfParts = await catalog(ancf);
assert.throws(() => world.trackedVehicle(ancf, ancfParts));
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
