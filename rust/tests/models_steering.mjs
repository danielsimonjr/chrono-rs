// The steering classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep
// Cherokee and Sedan models, then the rotary arms of the Duro, Kraz, MTV and Unimog U401 models, against the
// descriptions that createVehicleModels returns through Wasm: the same CSV as
// models_steering.rs. Generator: src/tests/rust/models-steering.sh.
// Each description is installed on a free chassis body of 1000 kg at the
// origin by addPitmanArm, addSteering or addRotaryArm. The world mass
// properties, less those of the bare chassis, give the mass and the center of
// the moving parts: the steering link and Pitman arm at their COM points, the
// rack link at its COM offset along Y and the rotary arm halfway between its
// rotation and draglink points (as ChRotaryArm places it). At full input the
// steering target is the maximum angle, or for a rack the pinion radius times
// that angle, with the sign of the port convention below (the negative pinion
// radius of the CityBus rack reverses it). HMMWV_PitmanArmShafts and mrole_PitmanArmShafts are installed
// with addPitmanColumn and the column gear ratio, inertia and stiffness of the port keys of their
// description, which must be those of the class; the full lock at the steering wheel is the gear
// ratio times the arm limit (780 degrees for the HMMWV).
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
// Classes in the order of the generator: Pitman arms, rack-pinions, rotary arms, Pitman arm shafts.
const classes = ["ARTcar_PitmanArm", "FEDA_PitmanArm", "Generic_PitmanArm", "HMMWV_PitmanArm", "BMW_E90_Steering",
    "CityBus_RackPinion", "Gator_RackPinion", "Generic_RackPinion", "HMMWV_RackPinion", "Sedan_RackPinion",
    "CityBus_RotaryArm", "G500_RotaryArm", "Cherokee_Steering", "HMMWV_PitmanArmShafts", "Duro_RotaryArm",
    "Kraz_tractor_Steering", "FMTV_RotaryArm", "U401_RotaryArm",
    // Block of the MAN, mrole and UAZBUS steering classes.
    "mrole_PitmanArm", "mrole_RackPinion1", "mrole_RackPinion2", "MAN_5t_RotaryArm", "MAN_10t_RotaryArm2",
    "UAZBUS_RotaryArm", "mrole_PitmanArmShafts"];
const rows = (await readFile(new URL("models-steering.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, classes.length);
const tolerance = 1e-12;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const weighted = parts => {
    const mass = parts.reduce((s, [m]) => s + m, 0);
    return [mass, [0, 1, 2].map(k => parts.reduce((s, [m, c]) => s + m * c[k], 0) / mass)];
};

for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 62, `row ${n}`);
    const [variant, kind, ...v] = row;
    const name = classes[variant], json = models.json(name);
    const system = kind === 3 ? await createShaftCoupledSystem(module) : null;
    const world = system ? system.world : await createSystem(module, [0, 0, 0]);
    const chassis = world.addBody({ mass: 1000, position: [0, 0, 0] });
    const bare = world.massProperties();
    let handles, parts, full;
    if (kind === 0 || kind === 3) {
        parts = [[v[0], v.slice(1, 4)], [v[11], v.slice(12, 15)]];
        full = v[22];
        if (kind === 0) {
            handles = world.addPitmanArm(chassis, json);
        } else {
            // The column comes from the port keys of the description and must be that of the class.
            const column = JSON.parse(json)["Steering Column"];
            const [ratio, inertia, stiffness] = [column["Gear Ratio"], column.Inertia, column.Compliance];
            [ratio, inertia, stiffness].forEach((x, i) => close(x, v[53 + i], `${name} column ${i}`));
            handles = system.addPitmanColumn(chassis, json, { ratio, inertia, stiffness });
            // The steering wheel turns through the gear ratio times the arm limit.
            close(handles.fullLock, ratio * full, `${name} steering wheel lock`);
        }
    } else if (kind === 1) {
        handles = world.addSteering(chassis, json);
        parts = [[v[0], [0, v[4], 0]]];
        full = v[7] * v[8];
    } else {
        handles = world.addRotaryArm(chassis, json);
        const pivot = v.slice(9, 12), draglink = v.slice(12, 15);
        parts = [[v[0], pivot.map((p, k) => 0.5 * (p + draglink[k]))]];
        full = v[8];
    }
    const [mass, center] = weighted(parts);
    const { mass: total, center: c } = world.massProperties();
    close(total - bare.mass, mass, `${name} mass`);
    center.forEach((x, k) => close((total * c[k] - bare.mass * bare.center[k]) / mass, x, `${name} center ${k}`));
    if (kind !== 3) {
        // The port reports the target with the opposite sign of the setpoint that the C++ Synchronize
        // gives its joint (input times the maximum angle, times the signed pinion radius for a rack).
        world.setSteering(handles.actuator, 1);
        close(world.steeringState(handles.actuator).target, -full, `${name} full lock`);
        world.setSteering(handles.actuator, -1);
        close(world.steeringState(handles.actuator).target, full, `${name} opposite lock`);
    }
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
