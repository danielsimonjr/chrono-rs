// The wrapper classes of the car models through Wasm, against the same table (models-cars3-wrappers.csv) and with the same
// tolerances as rust/tests/models_cars3_wrappers.rs: from the compiled state of each row, 20 steps with 4096 solver sweeps
// against the next row. The compiled G500 drives its rear axle twice, which only the train of the native
// test can take: it is built through addVehicleModel here and not replayed.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-cars3-wrappers.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const models = await createVehicleModels(module);
const NAMES = ["Sedan", "BMW_E90", "ARTcar", "G500", "Gator", "CityBus", "Cherokee"];
// Largest errors: position (m), rotation, velocity (m/s), angular velocity (rad/s), shaft speed (rad/s) and driveshaft
// torque relative to its size (at least 1 N m).
// The bounds and measured errors of the native test, which has the reasons for their sizes.
const BOUNDS = [
    [2e-12, 7e-12, 1e-10, 8e-10, 2e-10, 2e-13], // Sedan
    [3e-7, 2e-6, 2e-3, 3e-2, 3e-4, 4e-7], // BMW_E90
    [1e-7, 3e-6, 1e-4, 5e-3, 5e-4, 6e-7], // ARTcar
    [3e-9, 9e-9, 9e-6, 5e-5, 2e-6, 0], // G500, without a powertrain
    [1e-11, 6e-11, 2e-9, 2e-8, 2e-9, 2e-12], // Gator
    [9e-7, 7e-7, 2e-3, 4e-3, 1e-3, 3e-8], // CityBus: open, not replayed (see models_cars3_wrappers.rs)
    [3e-4, 7e-4, 2e-1, 3e-1, 1e-1, 4e-4], // Cherokee
];
// Vehicle, engine, transmission, front and rear tire of a wrapper with a simple powertrain.
const classes = name => [`${name}_Vehicle`, name === "Gator" ? "Gator_EngineSimple" : `${name}_EngineSimpleMap`,
    `${name}_AutomaticTransmissionSimple${name === "Gator" ? "" : "Map"}`,
    ...(name === "BMW_E90" ? ["BMW_E90_TMeasyTireFront", "BMW_E90_TMeasyTireRear"] :
        name === "Gator" ? ["Gator_TMeasyTire_Front", "Gator_TMeasyTire_Rear"] :
            [`${name}_TMeasyTire`, `${name}_TMeasyTire`])];
const inputs = t => ({
    throttle: t < 0.1595 ? 0.5 : 0,
    steering: t > 0.0795 && t < 0.1795 ? 0.4 * Math.sin(2 * Math.PI * 10 * (t - 0.08)) : 0,
    braking: t < 0.1595 ? 0 : 0.5,
});
const conjugate = q => [q[0], -q[1], -q[2], -q[3]];
const product = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const only = process.argv[3];
for (const [variant, name] of NAMES.entries()) {
    if (name === "CityBus") continue; // open: see models_cars3_wrappers.rs
    if (name === "G500" || (only && only !== name)) continue;
    const [head, ...rows] = table.filter(r => r[0] === variant);
    const [, , nb, ns, nt, height, front, rear] = head;
    assert.equal(rows.length, 13);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 4096 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const [vehicle, engine, transmission, ...tires] = classes(name);
    const text = models.artcarJson;
    const parts = {};
    JSON.parse(text(vehicle), (key, value) => {
        if (key.endsWith("Input File")) parts[value] = text(value);
        return value;
    });
    const limits = JSON.parse(text(vehicle)).Axles.flatMap(a => ["Left", "Right"].map(side => {
        const file = a[`${side} Brake Input File`];
        return file === undefined ? null : JSON.parse(parts[file])["Maximum Torque"];
    }));
    const car = system.addSyncedWheeledVehicle(text(vehicle), parts, { engine: text(engine),
        transmission: text(transmission), position: [0, 0, height], speed: 8, spin: [front, front, rear, rear] });
    // The outer wheels of the twin rear wheels follow the first four.
    const wheels = [...car.wheels, ...Array.from({ length: nt }, (_, i) => i).filter(i => !car.wheels.includes(i))];
    assert.equal(wheels.length, nt);
    wheels.forEach((wheel, i) => {
        world.fitTMeasy(wheel, text(tires[i < 2 ? 0 : 1]));
        world.setTireForceLag(wheel, true);
    });
    car.setBrakeLag(true);
    world.setStaleResidual(car.actuator, true);
    const row = r => {
        const at = 12 + 13 * nb, tiresAt = at + 2 * ns;
        return {
            step: r[1], time: r[2], lastX: r[3], value: -r[4], rate: -r[5], gear: r[6], power: r.slice(7, 11),
            driveshaft: r[11], bodies: Array.from({ length: nb }, (_, i) => r.slice(12 + 13 * i, 25 + 13 * i)),
            shafts: Array.from({ length: ns }, (_, i) => r.slice(at + 2 * i, at + 2 * i + 2)),
            tires: Array.from({ length: nt }, (_, i) => r.slice(tiresAt + 8 * i, tiresAt + 8 * i + 8)),
            brakes: r.slice(tiresAt + 8 * nt),
        };
    };
    const states = rows.map(row);
    // The port's body of each compiled body: the nearest at the start that no other one takes, among bodies of the
    // same place the one of the same order; the turn goes from the compiled axes to the principal axes of the port.
    const installed = [];
    for (let i = 0; ; i++) {
        try { installed.push(world.state(i)); } catch { break; }
    }
    assert.equal(installed.length, nb);
    const used = [];
    const bodies = states[0].bodies.map(b => {
        const id = installed.findIndex((s, j) => !used.includes(j) &&
            Math.hypot(...s.position.map((x, k) => x - b[k])) < 1e-6);
        assert.ok(id >= 0, `${name}: no body at ${b.slice(0, 3)}`);
        used.push(id);
        return { id, turn: product(conjugate(b.slice(3, 7)), installed[id].orientation) };
    });
    // The shaft order of shaft_map in the native test.
    const line = { 4: [], 6: [4, 5], 10: [4, 5], 13: [4, 5, 6, 8, 7] }[ns];
    const brake = 4 + line.length;
    const shafts = ns === brake ? [0, 1, 2, 3, ...line] :
        [0, 1, brake, brake + 1, 2, 3, brake + 2, brake + 3, ...line];
    const start = system.checkpoint();
    const worst = Array(6).fill(0);
    for (let k = 0; k + 1 < states.length; k++) {
        const s = states[k], next = states[k + 1];
        system.restore(start);
        world.setCompiledQuirks({ revoluteSphericalJacobian: true });
        world.setBbContactSettings({ maxIterations: 4096 });
        car.restartFrom({
            bodies: s.bodies.map((b, i) => ({ id: bodies[i].id, position: b.slice(0, 3),
                rotation: product(b.slice(3, 7), bodies[i].turn), velocity: b.slice(7, 10),
                angularVelocity: b.slice(10, 13) })),
            shafts: s.shafts.map(([angle, speed], i) => ({ id: shafts[i], angle, speed })),
            tires: s.tires.map(t => ({ bristles: t.slice(0, 2), lagged: { force: t.slice(2, 5), moment: t.slice(5, 8) } })),
            brakes: s.brakes, gear: 0, shiftElapsed: 0, outputTorque: 0, throttle: 0,
            steering: { value: s.value, rate: s.rate, clock: s.time, lastX: s.lastX,
                updated: s.step > 0 ? s.value : null },
        });
        const [motorSpeed, motorTorque, motorshaftSpeed, driveshaftTorque] = s.power;
        car.setSimplePowertrainState({ gear: s.gear, motorSpeed, motorTorque, motorshaftSpeed, driveshaftTorque });
        if (ns === 4) car.setDriveshaftSpeed(s.driveshaft);
        else assert.throws(() => car.setDriveshaftSpeed(s.driveshaft), RangeError);
        let t = s.time;
        for (let i = 0; i < 20; i++) {
            car.synchronize(inputs(t));
            t += 1e-3;
            car.advance(1e-3);
        }
        // GetBrakeTorque over the torque of the class, 0 for a wheel without a brake.
        assert.deepEqual(car.brakeTorques().map((torque, i) => {
            assert.equal(torque === null, limits[i] === null, name);
            return torque === null ? 0 : torque / limits[i];
        }), next.brakes, name);
        const errors = Array(6).fill(0);
        const note = (kind, error) => { errors[kind] = Math.max(errors[kind], Math.abs(error)); };
        next.bodies.forEach((c, i) => {
            const b = world.state(bodies[i].id);
            const q = product(b.orientation, conjugate(bodies[i].turn));
            const sign = Math.sign(q.reduce((sum, x, j) => sum + x * c[3 + j], 0));
            b.position.forEach((x, j) => note(0, x - c[j]));
            q.forEach((x, j) => note(1, sign * x - c[3 + j]));
            b.velocity.forEach((x, j) => note(2, x - c[7 + j]));
            b.angularVelocity.forEach((x, j) => note(3, x - c[10 + j]));
        });
        next.shafts.forEach(([, speed], i) => note(4, system.train.state(shafts[i]).speed - speed));
        const power = car.simplePowertrain();
        assert.equal(power.gear, next.gear, `${name} gear at step ${next.step}`);
        note(5, (power.driveshaftTorque - next.power[3]) / Math.max(1, Math.abs(next.power[3])));
        errors.forEach((e, i) => { worst[i] = Math.max(worst[i], e); });
    }
    console.log(name, worst.map(e => e.toExponential(1)).join(" "));
    BOUNDS[variant].forEach((bound, i) => assert.ok(worst[i] <= bound, `${name} ${i}: ${worst[i]} > ${bound}`));
}

// G500 through addVehicleModel with the options of the compiled variant, and what the wrapper refuses.
if (!only) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setJointSolver("chrono-bb");
    system.world.setBbContactSettings({ maxIterations: 150 });
    system.world.resetWheelTerrain(0, Math.fround(0.9));
    const options = { tire: "tmeasy", brake: "shafts", engine: "shafts", transmission: "automaticShafts", speed: 8,
        position: [0, 0, 0.372] };
    assert.throws(() => system.addVehicleModel("G500", { ...options, engine: "simpleMap",
        transmission: "automaticSimpleMap" }), RangeError);
    assert.throws(() => system.addVehicleModel("G500", { ...options, brakeLocking: true }), RangeError);
    const car = system.addVehicleModel("G500", options);
    // The state after Initialize is that of the vehicle and tire classes through addSyncedWheeledVehicle.
    const twin = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const files = {};
    JSON.parse(models.json("G500_Vehicle_Shafts"), (key, value) => {
        if (key.endsWith("Input File")) files[value] = models.json(value);
        return value;
    });
    const same = twin.addSyncedWheeledVehicle(models.json("G500_Vehicle_Shafts"), files,
        { position: [0, 0, 0.372], speed: 8 });
    same.wheels.forEach(wheel => twin.world.fitTMeasy(wheel, models.json("G500_TMeasyTireFront")));
    assert.deepEqual(car.state(), same.state());
    assert.deepEqual(car.debugLog(), same.debugLog());
    car.lockAxleDifferential(1, true);
    car.lockCentralDifferential(true);
    for (let i = 0; i < 20; i++) {
        car.synchronize({ steering: 0.1, throttle: 0, braking: 0.2 });
        car.advance(1e-3);
    }
    // A free run is only a smoke test: the brakes slow the car.
    assert.ok(car.state().speed < 8 && car.state().speed > 7);
}

// The logs of HMMWV_Full are those of HMMWV_VehicleFull, which models_cars3_vehicles.mjs compares with the compiled ones.
if (!only) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const log = system.addVehicleModel("HMMWV_Full", { tire: "tmeasy", position: [0, 0, 0.6] }).debugLog();
    assert.ok(log.springs.flat().every(s => s.force > 0) && log.shocks.flat().every(s => s.length > 0));
    assert.equal(log.constraints.length, 5);
    assert.ok(models.hardpoints("HMMWV_VehicleFull").every(points => Object.keys(points).length === 16));
}

// The setters of ARTcar: the defaults give the constructor values, other classes keep their text.
if (!only) {
    const engine = "ARTcar_EngineSimpleMap", tire = "ARTcar_TMeasyTire";
    assert.notEqual(models.artcarJson(engine), models.json(engine));
    assert.equal(models.artcarJson(engine, { voltageRatio: 1, stallTorque: 1 }), models.artcarJson(engine));
    assert.notEqual(models.artcarJson(engine, { voltageRatio: 0.5 }), models.artcarJson(engine));
    assert.notEqual(models.artcarJson(engine, { stallTorque: 2 }), models.artcarJson(engine));
    assert.notEqual(models.artcarJson(tire, { rollingResistance: 0.02 }), models.artcarJson(tire));
    assert.equal(models.artcarJson("Sedan_Vehicle"), models.json("Sedan_Vehicle"));
    for (const bad of [{ voltageRatio: NaN }, { voltageRatio: 0 }, { stallTorque: -1 }, { rollingResistance: Infinity },
        { voltageRatio: "1" }, { stallTorque: true }, { rollingResistance: null }, { rollingResistance: [1] }]) {
        assert.throws(() => models.artcarJson(engine, bad), RangeError);
    }
    assert.throws(() => models.artcarJson("ARTcar_Engine"), RangeError);
}
console.log("models_cars3_wrappers.mjs passed");
