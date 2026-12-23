// GetMinTurningRadius and GetMaxSteeringAngle of the JSON HMMWV and four variants of its vehicle file, through the
// Wasm build, against vehicle-steering-limits.csv (src/tests/rust/vehicle-steering-limits.sh).
// Usage: node vehicle_steering_limits.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

// Tolerances, declared before the comparison, as in vehicle_steering_limits.rs.
const RADIUS = 0;
const DECLARED_ANGLE = 0;
const ESTIMATED_ANGLE = 1e-14;

const module = await WebAssembly.compile(await readFile(
    resolve(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm")));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`hmmwv/${p}.json`, await read(p)])));
const text = await read("vehicle/HMMWV_Vehicle_4WD");
const RADIUS_LINE = '  "Minimum Turning Radius": 7.62,\n';
const ANGLE_LINE = '  "Maximum Steering Angle (deg)": 30.23,\n';
assert.equal(text.split(RADIUS_LINE).length, 2);
assert.equal(text.split(ANGLE_LINE).length, 2);
const variants = [
    text,
    text.replace(RADIUS_LINE, ""),
    text.replace(ANGLE_LINE, ""),
    text.replace(RADIUS_LINE, "").replace(ANGLE_LINE, ""),
    text.replace(ANGLE_LINE, "").replace(RADIUS_LINE, '  "Minimum Turning Radius": 2,\n'),
];
const rows = (await readFile(new URL("vehicle-steering-limits.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, variants.length);

const worst = [0, 0];
for (const [n, row] of rows.entries()) {
    assert.equal(row[0], n);
    for (const pose of [{ position: [0, 0, 0.5] }, { position: [3, -2, 1], rotation: [Math.cos(0.35), 0, 0, Math.sin(0.35)] }]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        const car = system.addSyncedWheeledVehicle(variants[n], parts, pose);
        const { minTurningRadius, maxSteeringAngle } = car.limits();
        assert.ok(Math.abs(minTurningRadius - row[1]) <= RADIUS, `variant ${n}: radius ${minTurningRadius}`);
        if (Number.isNaN(row[2])) {
            assert.equal(maxSteeringAngle, null, `variant ${n}: angle ${maxSteeringAngle} against NaN`);
        } else {
            const error = Math.abs(maxSteeringAngle - row[2]);
            assert.ok(error <= (n < 2 ? DECLARED_ANGLE : ESTIMATED_ANGLE), `variant ${n}: angle ${maxSteeringAngle}`);
            worst[n < 2 ? 0 : 1] = Math.max(worst[n < 2 ? 0 : 1], error);
        }
    }
}

// Invalid limits are rejected; the valid file loads, so the rejections come from the edits.
const fresh = async () => (await createShaftCoupledSystem(module, [0, 0, -9.81]));
for (const [old, replacement] of [
    [RADIUS_LINE, '  "Minimum Turning Radius": 0,\n'],
    [RADIUS_LINE, '  "Minimum Turning Radius": -7.62,\n'],
    [ANGLE_LINE, '  "Maximum Steering Angle (deg)": -30.23,\n'],
]) {
    const system = await fresh();
    assert.throws(() => system.addSyncedWheeledVehicle(text.replace(old, replacement), parts), replacement);
}
assert.ok((await fresh()).addSyncedWheeledVehicle(text, parts).limits().maxSteeringAngle > 0);
console.log(`vehicle steering limits: largest angle error declared ${worst[0]}, estimated ${worst[1]}`);
