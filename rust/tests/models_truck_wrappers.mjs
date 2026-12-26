// The truck wrapper classes through Wasm against the compiled wrappers (src/tests/rust/models-truck-wrappers.sh):
// vehicleModelParts gives the constructor defaults and the classes of each option set of UAZBUS, UAZBUS_SAE, LMTV,
// mrole_Full and mrole_Reduced, and addVehicleModel steps mrole_Reduced. The replay restarts from the compiled state
// of every row and compares the row 20 steps later with the bounds of rust/tests/models_truck_wrappers.rs. The
// defaults and classes of Duro and U401 are compared with models-trucks-defaults.csv and models-trucks-configs.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const words = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
// The code of mrole_VehicleFull in vehicle_models::truck_vehicle::TRUCK_VEHICLES.
const TRUCK_FULL = 11;
const numbers = async name => (await words(name)).map(row => row.map(Number));
const models = await createVehicleModels(module);

// Constructor defaults; "-" marks a member that the wrapper does not have.
for (const r of await words("models-truck-wrappers-defaults.csv")) {
    const { options: o } = models.vehicleModelParts(r[0], { tire: "tmeasy" });
    const d = models.vehicleModelParts(r[0]).options;
    assert.equal(o.tire, "tmeasy");
    assert.deepEqual([d.contactMethod, d.chassisCollision, d.chassisFixed, d.engine, d.transmission, d.tire],
        [r[1], r[2], r[3] === "1", ...r.slice(4, 7)], r[0]);
    if (r[7] !== "-") assert.equal(d.brake, r[7]);
    if (r[8] !== "-") assert.equal(d.steering, r[8]);
    assert.equal(d.brakeLocking, false);
    assert.deepEqual([d.tireStepSize, ...d.position, ...d.rotation, d.speed, ...d.wheelSpeeds,
        d.aerodynamicDrag ? 1 : 0], r.slice(10).map(Number), r[0]);
}

// The classes of each option set; the brakes as compiled (UAZBUS_Vehicle puts the front brakes on its rear axle).
const brakes = name => JSON.parse(models.compiledJson(name, true)).Axles.map(a => a["Left Brake Input File"]).join("|");
const choices = await words("models-truck-wrappers-choices.csv");
for (const r of choices) {
    const options = { tire: r[1] };
    ["engine", "transmission", "brake", "steering", "operation"].forEach((key, k) => {
        if (r[2 + k] !== "-") options[key] = r[2 + k];
    });
    const parts = models.vehicleModelParts(r[0], options);
    assert.equal(parts.vehicle.replace(/_Shafts$/, ""), r[7], r.join());
    const powered = parts.engine !== null && parts.transmission !== null;
    assert.deepEqual(powered ? [parts.engine, parts.transmission] : ["-", "-"], [r[8], r[9]], r.join());
    assert.equal(parts.tire, r[10], r.join());
    assert.equal(brakes(parts.vehicle), r[11], r.join());
    const tire = JSON.parse(models.json(parts.tire));
    assert.equal(tire.Design?.["Mass [kg]"] ?? tire.Mass, Number(r[13]), r.join());
    assert.equal(parts.maxTireSpeed ?? 0, Number(r[14]), r.join());
    assert.equal(JSON.parse(models.json(parts.vehicle))["Steering Subsystems"].map(x => x["Input File"]).join("|"),
        r[12], r.join());
}
assert.equal(choices.length, 72);
{
    // The compiled mrole_Reduced::Initialize crashes; the port gives it the classes of mrole_Full with simple brakes.
    const { vehicle, engine, transmission, tire } = models.vehicleModelParts("mrole_Reduced", { tire: "tmeasy" });
    assert.deepEqual([vehicle, engine, transmission, tire], ["mrole_VehicleReduced", "mrole_EngineShafts",
        "mrole_AutomaticTransmissionShafts", "mrole_TMeasyTire"]);
    assert.throws(() => models.vehicleModelParts("mrole_Reduced", { tire: "tmeasy", brake: "shafts" }), RangeError);
}

// Duro and U401: the templates of the classes by the codes of models-trucks.sh.
{
    const template = name => name === null ? 0 : [["EngineSimpleMap", 2], ["EngineSimple", 3], ["EngineShafts", 1],
        ["TransmissionShafts", 1], ["TransmissionSimpleMap", 2], ["RigidTire", 1], ["TMeasyTire", 2],
        ["TMsimpleTire", 3], ["FialaTire", 4]].find(([suffix]) => name.endsWith(suffix))[1];
    const sets = { 0: {}, 1: { tire: "tmeasy" }, 2: { tire: "tmsimple" }, 3: { tire: "fiala" }, 4: { tire: "rigidMesh" },
        5: { engine: "shafts", transmission: "automaticShafts" },
        6: { engine: "shafts", transmission: "automaticSimpleMap" }, 7: { engine: "simple" }, 8: { brake: "shafts" },
        14: { engine: "simpleMap", transmission: "manualShafts" },
        15: { engine: "simpleMap", transmission: "automaticShafts" }, 16: { tire: "pac02" } };
    // The constructor defaults, as the enum values of the compiled members.
    for (const r of await numbers("models-trucks-defaults.csv")) {
        const { options: o } = models.vehicleModelParts(["Duro", "U401"][r[0]]);
        assert.deepEqual([["nsc", "smc"].indexOf(o.contactMethod), o.chassisCollision === "none" ? 0 : 1,
            o.chassisFixed ? 1 : 0, ["shafts", "simpleMap", "simple"].indexOf(o.engine),
            ["automaticShafts", "automaticSimpleMap"].indexOf(o.transmission), o.brakeLocking ? 1 : 0,
            ["shafts", "simple"].indexOf(o.brake), ["rigid"].indexOf(o.tire), o.tireStepSize,
            ["pitmanArm"].indexOf(o.steering), ...o.position, ...o.rotation, o.speed, ...o.wheelSpeeds,
            o.aerodynamicDrag ? 1 : 0], [r[1], ...r.slice(3, 10), ...r.slice(11)]);
    }
    let count = 0;
    for (const r of await numbers("models-trucks-configs.csv")) {
        if (!Object.hasOwn(sets, r[1])) continue;
        const name = ["Duro", "U401"][r[0]];
        const parts = models.vehicleModelParts(name, sets[r[1]]);
        assert.equal(parts.vehicle, `${name}_Vehicle`);
        const powered = parts.engine !== null && parts.transmission !== null;
        assert.deepEqual([powered ? 1 : 0, powered ? template(parts.engine) : 0,
            powered ? template(parts.transmission) : 0, template(parts.tire)], r.slice(13, 17), `${name} ${r[1]}`);
        // Shaft brakes (code 2) for both brake types.
        assert.ok(brakes(parts.vehicle).split("|").every(b => b.includes("BrakeShafts")));
        assert.ok(r.slice(23, 27).every(b => b === 2));
        count++;
    }
    assert.equal(count, 24);
}

// Refused names and options.
for (const [name, options] of [["mrole", {}], ["LMTV", { tire: "pac02" }], ["mrole_Full", { drive: "awd8" }],
    ["LMTV", { operation: "mud" }], ["", {}], ["LMTV", { speed: NaN }], ["LMTV", { rotation: [2, 0, 0, 0] }]]) {
    assert.throws(() => models.vehicleModelParts(name, options), RangeError, name);
}

// mrole_Reduced against models-truck-wrappers-run.csv and -states.csv.
const BOUNDS = [2e-13, 3e-13, 6e-13, 5e-15, 5e-14, 8e-14, 8e-14, 2e-11, 3e-9, 3e-9, 5e-10, 5e-10, undefined, 2e-11,
    2e-11, 1e-8, 7e-7];
const runRows = await numbers("models-truck-wrappers-run.csv");
const stateRows = await numbers("models-truck-wrappers-states.csv");
const ofCase = (table, index) => table.filter(r => r[0] === index).map(r => r.slice(1));
// The cases of the generator: options of addVehicleModel, moving bodies, windows and locked differentials.
const cases = [[{}, 10, 20, false], [{ speed: 20, aerodynamicDrag: [0.5, 5, 1.2] }, 10, 8, true],
    [{ chassisFixed: true }, 9, 8, false]];
for (const [index, [options, nb, windows, locked]] of cases.entries()) {
    const rows = ofCase(runRows, index);
    const [head, ...states] = ofCase(stateRows, index);
    assert.deepEqual([rows.length, states.length], [windows + 1, windows + 1]);
    assert.deepEqual(head.slice(0, 4), [-1, nb, 15, 4]);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 4096 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    for (const name of ["UAZBUS", "UAZBUS_SAE", "LMTV", "mrole_Full", "Duro"]) {
        assert.throws(() => system.addVehicleModel(name, { tire: "tmeasy" }), RangeError, name);
    }
    const car = system.addVehicleModel("mrole_Reduced", { tire: "tmeasy", position: [0, 0, 0.64], ...options });
    if (locked) {
        car.lockAxleDifferential(0, true);
        car.lockCentralDifferential(true);
    }
    car.setBrakeLag(true);
    car.setPowertrainLag(true);
    const installed = system.checkpoint();
    const positions = [];
    for (let id = 0; ; id++) {
        try { positions.push(world.state(id).position); } catch { break; }
    }
    const bodyMap = Array.from({ length: nb }, (_, c) => {
        const p = states[0].slice(6 + 13 * c, 9 + 13 * c);
        const found = positions.flatMap((q, j) => Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]) < 1e-9 ? [j] : []);
        assert.equal(found.length, 1, `body ${c}`);
        return found[0];
    });
    const SHAFTS = [0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12, 13, 14];
    const vehicleState = r => {
        const at = 6 + 13 * nb, tires = at + 2 * SHAFTS.length, brakesAt = tires + 32;
        return {
            bodies: bodyMap.map((id, c) => {
                const b = r.slice(6 + 13 * c, 19 + 13 * c);
                return { id, position: b.slice(0, 3), rotation: b.slice(3, 7), velocity: b.slice(7, 10),
                    angularVelocity: b.slice(10, 13) };
            }),
            shafts: SHAFTS.map((id, c) => ({ id, angle: r[at + 2 * c], speed: r[at + 2 * c + 1] })),
            tires: Array.from({ length: 4 }, (_, w) => {
                const t = r.slice(tires + 8 * w, tires + 8 * w + 8);
                return { bristles: t.slice(0, 2), lagged: { force: t.slice(2, 5), moment: t.slice(5, 8) } };
            }),
            brakes: r.slice(brakesAt, brakesAt + 4).map(torque => torque / 10000),
            gear: r[2], shiftElapsed: r[1] - r[3], outputTorque: r[4], throttle: r[5], steering: null,
        };
    };
    // The rack follows the steering of the step before, see rust/tests/models_truck_wrappers.rs.
    const inputs = (t, before) => ({
        throttle: t < 0.05 || t > 0.3 ? 0 : Math.min(1, (t - 0.05) / 0.1),
        steering: before > 0.1 ? 0.6 * Math.sin(4 * Math.PI * (before - 0.1)) : 0,
        braking: t > 0.32 ? 0.8 : 0,
    });
    const worst = Array(18).fill(0);
    for (let k = 0; k + 1 < states.length; k++) {
        system.restore(installed);
        world.setBbContactSettings({ maxIterations: 4096 });
        car.restartFrom(vehicleState(states[k]));
        let t = states[k][1], before = t - 1e-3;
        for (let i = 0; i < 20; i++) {
            car.synchronize(inputs(t, before));
            before = t;
            t += 1e-3;
            car.advance(1e-3);
        }
        const s = car.state(), c = rows[k + 1].slice(2);
        const r = [...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed, s.motorshaftSpeed,
            s.driveshaftSpeed, s.outputTorque, s.mass];
        assert.equal(r[12], c[12], `gear at step ${rows[k + 1][0]}`);
        assert.ok(Math.abs(r[17] - c[17]) <= 1e-12 * c[17]);
        for (let column = 0; column < 17; column++) {
            if (column === 12) continue;
            const error = Math.abs(r[column] - c[column]);
            worst[column] = Math.max(worst[column], error);
            assert.ok(error <= BOUNDS[column], `column ${column} step ${rows[k + 1][0]}: ${r[column]} ${c[column]}`);
        }
    }
    console.log("models truck wrappers: mrole_Reduced", Object.keys(options).join(), "largest errors", worst.map(v => v.toPrecision(2)).join(" "));
}

// The raw text exports, refused and accepted, in one instance: after one round of every call the memory no longer grows.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const send = text => {
        const bytes = new TextEncoder().encode(text);
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    };
    assert.ok(raw.truck_vehicle_add(TRUCK_FULL, 0, 0, 0.5, 1, 0, 0, 0, 0, 0, 0, 0, 0) > 0);
    const long = "n".repeat(1024);
    const calls = [
        ["", () => raw.vehicle_model_parts(), n => n === -1],
        ["mrole_Reduced\0speed=NaN", () => raw.vehicle_model_parts(), n => n === -1],
        ["mrole_Full\0tire=3\0operation=2", () => raw.vehicle_model_parts(), n => n > 100],
        ["", () => raw.vehicle_model_mesh_tire(), n => n === -1],
        ["mrole_RigidTire", () => raw.vehicle_model_mesh_tire(), n => n > 100],
        [`Duro_TMsimpleTire\0${long}\0${long}`, () => raw.vehicle_model_tire_plots(false), n => n > 2048],
        [`Duro_TMsimpleTire\0${long}n\0${long}`, () => raw.vehicle_model_tire_plots(false), n => n === -1],
        [`Duro_TMsimpleTire\0${long}\0${long}n`, () => raw.vehicle_model_tire_plots(false), n => n === -1],
        ["mrole_VehicleFull", () => raw.truck_hardpoints(false), n => n > 100],
        ["Kraz", () => raw.truck_hardpoints(false), n => n === -1],
        ["", () => raw.truck_debug_log(0, 7), n => n > 500],
        ["", () => raw.truck_debug_log(1, 7), n => n === -1],
        ["", () => raw.truck_suspension_query(0, 3, 1), n => n === 6],
        ["", () => raw.truck_suspension_query(0, 4, 0), n => n === 0],
    ];
    const round = () => {
        for (const [text, call, right] of calls) {
            send(text);
            assert.ok(right(call()), `${text.slice(0, 40)} ${call}`);
        }
    };
    round();
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 100; i++) round();
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 8 * 2 ** 20, `${start} bytes`);
    // A new world drops the truck of the earlier one.
    assert.ok(raw.reset(0, 0, 0));
    assert.equal(raw.truck_debug_log(0, 7), -1);
    assert.deepEqual([raw.truck_axle(0, 0), raw.truck_suspension_query(0, 0, 0), raw.truck_stabilizer_links(0)], [0, 0, 0]);
    assert.ok(raw.truck_vehicle_add(TRUCK_FULL, 0, 0, 0.5, 1, 0, 0, 0, 0, 0, 0, 0, 0) > 0);
    assert.ok(raw.truck_debug_log(0, 7) > 500);
    console.log(`models truck wrappers: ${start} bytes after ${101 * calls.length} raw calls`);
}
