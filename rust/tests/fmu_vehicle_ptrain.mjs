// Replays fmu-powertrain.csv and fmu-vehicle-ptrain.csv through Wasm: the C++ units FMU_Powertrain and
// FMU_WheeledVehiclePtrain. Bounds as in fmu_vehicle_ptrain.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiPowertrain, createFmiWheeledVehiclePtrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let instance;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => (instance = await instantiate(...args));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const table = async name => (await text(name)).trim().split("\n").map(l => l.split(","));
const data = async (folder, names) => Object.fromEntries(await Promise.all(
    names.map(async n => [n, await text(`../../data/vehicle/${folder}/${n}`)])));
const POWER = [2e-9, 1e-11];
const VEHICLE = [1e-14, 2e-11, 4e-12, 2e-8];

const powerFiles = {
    ...await data("fmi/powertrain", ["EngineShafts.json", "AutomaticTransmissionShafts.json"]),
    ...await data("hmmwv/powertrain", ["HMMWV_EngineSimpleMap.json", "HMMWV_EngineSimple.json",
        "HMMWV_AutomaticTransmissionSimpleMap.json"]),
};
async function powertrain(scene, compiledQuirks) {
    const u = await createFmiPowertrain(module, powerFiles, { compiledQuirks });
    u.enterInitializationMode();
    if (scene > 2) {
        u.setString("engine_JSON", ["HMMWV_EngineSimpleMap.json", "HMMWV_EngineSimple.json"][scene - 3]);
        u.setString("transmission_JSON", "HMMWV_AutomaticTransmissionSimpleMap.json");
    }
    u.exitInitializationMode();
    return u;
}
const power = (await table("fmu-powertrain.csv")).map(r => r.map(Number));
let samples = 0;
const worstPower = [0, 0];
for (let scene = 0; scene < 5; scene++) {
    const u = await powertrain(scene, scene === 0);
    for (const r of power.filter(q => q[0] === scene)) {
        ["throttle", "clutch", "driveshaft_speed"].forEach((n, i) => u.setReal(n, r[5 + i]));
        u.doStep(r[2], r[3]);
        const { gear, motorSpeed } = u.state();
        assert.equal(gear, r[11], `scene ${scene} step ${r[1]}`);
        ["driveshaft_torque", "engine_reaction", "transmission_reaction"].forEach((n, i) => {
            worstPower[0] = Math.max(worstPower[0], Math.abs(u.getReal(n) - r[8 + i]));
        });
        worstPower[1] = Math.max(worstPower[1], Math.abs(motorSpeed - r[12]));
        samples++;
    }
}
assert.equal(samples, power.length);
worstPower.forEach((e, i) => assert.ok(e <= POWER[i], `powertrain ${worstPower}`));

const vehicleFiles = await data("fmi/wheeled_vehicle_ptrain", ["AutomaticTransmissionShafts.json",
    "BrakeSimple_Front.json", "BrakeSimple_Rear.json", "Chassis.json", "DoubleWishboneFront.json",
    "DoubleWishboneRear.json", "Driveline2WD.json", "EngineShafts.json", "PitmanArm.json", "Vehicle.json", "Wheel.json"]);
const XYZ = ["x", "y", "z"], QUAT = ["e0", "e1", "e2", "e3"], WHEELS = ["FL", "FR", "RL", "RR"];
const OUTPUTS = [["ref_frame.pos", XYZ, 0], ["ref_frame.rot", QUAT, 0], ["ref_frame.pos_dt", XYZ, 1], ["ref_frame.rot_dt", QUAT, 1],
    ...WHEELS.flatMap(w => [[`wheel_${w}.pos`, XYZ, 2], [`wheel_${w}.rot`, QUAT, 2],
        [`wheel_${w}.lin_vel`, XYZ, 3], [`wheel_${w}.ang_vel`, XYZ, 3]])]
    .flatMap(([path, parts, kind]) => parts.map(p => [`${path}.${p}`, kind]));
const worst = [0, 0, 0, 0];
let car, rows = 0;
for (const [kind, ...cells] of await table("fmu-vehicle-ptrain.csv")) {
    const r = cells.map(Number);
    if (kind === "0") {
        car = await createFmiWheeledVehiclePtrain(module, vehicleFiles, { compiledQuirks: true });
        car.enterInitializationMode();
        car.setBoolean("system_SMC", r[0] === 0);
        car.setReal("init_yaw", r[5]);
        XYZ.forEach((c, i) => { car.setReal(`init_loc.${c}`, r[2 + i]); car.setReal(`g_acc.${c}`, r[6 + i]); });
        car.exitInitializationMode();
        car.setSolverIterations(4096);
    } else {
        ["steering", "throttle", "braking", "clutch"].forEach((n, i) => car.setReal(n, r[4 + i]));
        WHEELS.forEach((w, k) => ["point", "force", "moment"].forEach((f, j) => XYZ.forEach((c, i) =>
            car.setReal(`wheel_${w}.${f}.${c}`, r[8 + 9 * k + 3 * j + i]))));
        car.doStep(r[2], r[3]);
    }
    const outputs = r.slice(kind === "0" ? 9 : 44);
    assert.equal(outputs.length, OUTPUTS.length);
    OUTPUTS.forEach(([name, part], i) => { worst[part] = Math.max(worst[part], Math.abs(car.getReal(name) - outputs[i])); });
    rows++;
}
assert.equal(rows, 58);
worst.forEach((e, i) => assert.ok(e <= VEHICLE[i], `vehicle ${worst}`));

// Refusals keep the unit; the largest input is accepted and one byte more is not.
const u = await powertrain(1, false), twin = await powertrain(1, false);
for (const [name, v] of [["throttle", 1.1], ["clutch", -0.1], ["driveshaft_speed", NaN], ["driveshaft_torque", 1], ["none", 0]])
    assert.throws(() => u.setReal(name, v), name);
assert.throws(() => u.setString("throttle", "1"));
assert.throws(() => u.setString("out_path", "x".repeat(4097)));
assert.throws(() => u.setBoolean("throttle", true));
assert.throws(() => u.doStep(0, -1));
u.setReal("driveshaft_speed", Number.MAX_VALUE);
assert.throws(() => u.doStep(0, 1e-3));
assert.equal(u.time(), 0);
for (const c of [u, twin]) { c.setReal("driveshaft_speed", 1); c.setReal("throttle", 0.5); c.doStep(0, 5e-3); }
assert.equal(u.getReal("driveshaft_torque"), twin.getReal("driveshaft_torque"));
assert.throws(() => car.setSolverIterations(4097));
const size = files => Object.entries(files).reduce((n, [k, t]) => n + k.length + t.length, 0);
const padded = extra => ({ ...vehicleFiles, pad: "x".repeat(1048576 - size(vehicleFiles) - 3 + extra) });
const full = await createFmiWheeledVehiclePtrain(module, padded(0));
full.enterInitializationMode();
full.exitInitializationMode();
full.doStep(0, 1e-3);
const memory = instance.exports.memory.buffer.byteLength;
assert.ok(memory < 96 * 1048576);
await assert.rejects(createFmiWheeledVehiclePtrain(module, padded(1)));
await assert.rejects(createFmiPowertrain(module, {}));
await assert.rejects(createFmiPowertrain(module, Object.fromEntries(Array.from({ length: 65 }, (_, i) => [`f${i}`, ""]))));
const empty = await createFmiPowertrain(module, { a: "" });
empty.enterInitializationMode();
assert.throws(() => empty.exitInitializationMode());

console.log(`FMU powertrain and vehicle: ${samples} + ${rows} rows, torque ${worstPower[0].toExponential(1)} N m, `
    + `motor ${worstPower[1].toExponential(1)} rad/s, vehicle ${worst.map(e => e.toExponential(1)).join(", ")}, `
    + `${(memory / 1048576).toFixed(1)} MiB`);
