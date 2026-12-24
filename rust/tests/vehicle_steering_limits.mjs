// GetMinTurningRadius and GetMaxSteeringAngle of the JSON HMMWV and eight variants of its vehicle file, of the
// three-axle generic vehicle and of the MTV walking-beam vehicle with and without a declared angle, through the Wasm
// build, against vehicle-steering-limits.csv (src/tests/rust/vehicle-steering-limits.sh). Zero and negative values
// are kept, as WheeledVehicle::Create keeps them.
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
const readAny = file => readFile(new URL(`../../data/vehicle/${file}.json`, import.meta.url), "utf8");
const read = file => readAny(`hmmwv/${file}`);
const catalog = async names => Object.fromEntries(await Promise.all(names.map(async p => [`${p}.json`, await readAny(p)])));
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
    text.replace(RADIUS_LINE, '  "Minimum Turning Radius": 0,\n'),
    text.replace(RADIUS_LINE, '  "Minimum Turning Radius": -7.62,\n'),
    text.replace(ANGLE_LINE, '  "Maximum Steering Angle (deg)": 0,\n'),
    text.replace(ANGLE_LINE, '  "Maximum Steering Angle (deg)": -30.23,\n'),
];
const three = await readAny("generic/vehicle/Vehicle_ThreeAxles");
const walking = await readAny("mtv/vehicle/MTV_Vehicle_WalkingBeam");
const THREE_ANGLE = '  "Maximum Steering Angle (deg)": 25,\n';
const MTV_ANGLE = '  "Maximum Steering Angle (deg)": 0.43,\n';
assert.equal(three.split(THREE_ANGLE).length, 2);
assert.equal(walking.split(MTV_ANGLE).length, 2);
const threeParts = await catalog(["generic/chassis/Chassis", "generic/suspension/MacPhersonStrut",
    "generic/suspension/SolidAxle", "generic/steering/PitmanArm", "generic/wheel/WheelSimple",
    "generic/brake/BrakeSimple", "generic/driveline/Driveline4WD"]);
const mtvParts = await catalog(["mtv/chassis/FMTV_Chassis", "mtv/chassis/MTV_RearChassis",
    "mtv/chassis/MTV_ChassisConnector", "mtv/chassis/MTV_Balancer", "mtv/suspension/FMTV_ToeBarLeafSpringAxle",
    "mtv/suspension/MTV_SolidThreeLinkAxleF", "mtv/suspension/MTV_SolidThreeLinkAxleR", "mtv/wheel/FMTV_Wheel",
    "mtv/brake/FMTV_BrakeShafts", "mtv/driveline/FMTV_Driveline4WD", "mtv/steering/FMTV_RotaryArm"]);
// MTV_Solid3LinkAxle1.cpp and 2.cpp: the rear JSON spindles have no inertia.
const rearSpindleInertia = [0.2700752, 0.4822912, 0.2700752];
// Variants 9 to 12: the multi-axle and walking-beam vehicles, as shipped and without their angle.
const others = [
    (s, pose) => s.addMultiAxleVehicle(three, threeParts, pose),
    (s, pose) => s.addMultiAxleVehicle(three.replace(THREE_ANGLE, ""), threeParts, pose),
    (s, pose) => s.addWalkingBeamVehicle(walking, mtvParts, { ...pose, rearSpindleInertia }),
    (s, pose) => s.addWalkingBeamVehicle(walking.replace(MTV_ANGLE, ""), mtvParts, { ...pose, rearSpindleInertia }),
];
const rows = (await readFile(new URL("vehicle-steering-limits.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, variants.length + others.length);
const declared = n => [0, 1, 5, 6, 7, 8, 9, 11].includes(n);

const worst = [0, 0];
for (const [n, row] of rows.entries()) {
    assert.equal(row[0], n);
    for (const pose of [{ position: [0, 0, 0.5] }, { position: [3, -2, 1], rotation: [Math.cos(0.35), 0, 0, Math.sin(0.35)] }]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        let limits;
        if (n < variants.length) {
            limits = system.addSyncedWheeledVehicle(variants[n], parts, pose).limits();
        } else {
            const car = others[n - variants.length](system, pose);
            assert.equal(car.wheelbase, row[3], `variant ${n}: wheelbase`);
            limits = car;
        }
        const { minTurningRadius, maxSteeringAngle } = limits;
        assert.ok(Math.abs(minTurningRadius - row[1]) <= RADIUS, `variant ${n}: radius ${minTurningRadius}`);
        if (Number.isNaN(row[2])) {
            assert.equal(maxSteeringAngle, null, `variant ${n}: angle ${maxSteeringAngle} against NaN`);
        } else {
            const error = Math.abs(maxSteeringAngle - row[2]);
            assert.ok(error <= (declared(n) ? DECLARED_ANGLE : ESTIMATED_ANGLE), `variant ${n}: angle ${maxSteeringAngle}`);
            worst[declared(n) ? 0 : 1] = Math.max(worst[declared(n) ? 0 : 1], error);
        }
    }
}

// Limits that are not numbers are rejected; the valid file loads, so the rejections come from the edits.
const fresh = async () => (await createShaftCoupledSystem(module, [0, 0, -9.81]));
for (const [old, replacement] of [
    [RADIUS_LINE, '  "Minimum Turning Radius": "7.62",\n'],
    [ANGLE_LINE, '  "Maximum Steering Angle (deg)": [30.23],\n'],
]) {
    const system = await fresh();
    assert.throws(() => system.addSyncedWheeledVehicle(text.replace(old, replacement), parts), replacement);
}
assert.ok((await fresh()).addSyncedWheeledVehicle(text, parts).limits().maxSteeringAngle > 0);
console.log(`vehicle steering limits: largest angle error declared ${worst[0]}, estimated ${worst[1]}`);
