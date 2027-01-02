// The wrappers man::MAN_5t, MAN_7t and MAN_10t through Wasm (addVehicleModel) against the compiled classes: the restarted
// replay of rust/tests/models_man_wrapper.rs with the same table (models-man-wrapper.csv, whose format stands in
// src/tests/rust/models-man-wrapper.sh), the same start rows, 20 steps of 1 ms with 4096 Barzilai-Borwein iterations and
// the same bounds, MARGIN times MEASURED.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-man-wrapper.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = (variant, kind) => table.filter(r => r[0] === variant && r[1] === kind).map(r => r.slice(2));

// The second argument changes the angular velocities of each start by that many units of rounding, which measures how far
// the solver, stopped at its iteration limit, moves the result.
const ULPS = Number(process.argv[3] ?? 0);
// Largest errors of nine runs per variant, the native one and ULPS 0 to 7 of this file: position (m), rotation, speed (m/s), spindle speeds (rad/s), motor speed (rad/s),
// motorshaft torque (N m), motorshaft speed (rad/s), driveshaft torque (N m) and driveshaft speed (rad/s).
const MEASURED = [
    [1.2e-06, 1.9e-07, 1.9e-04, 4.1e-02, 2.1e-01, 1.3e-01, 2.1e-01, 9.3e-01, 3.2e-02],
    [2.4e-07, 4.0e-08, 1.8e-05, 4.6e-03, 4.0e-02, 3.2e-01, 2.6e-02, 1.5e+00, 4.7e-03],
    [1.9e-07, 1.1e-07, 6.2e-06, 2.1e-04, 1.4e-04, 6.6e-04, 9.9e-05, 1.2e-02, 6.5e-06],
    [2.8e-07, 6.9e-08, 2.2e-05, 3.3e-03, 2.1e-03, 6.0e-04, 1.9e-03, 2.0e-03, 1.1e-03],
    [8.4e-08, 4.2e-08, 1.1e-05, 1.9e-04, 8.7e-05, 4.2e-04, 7.5e-05, 6.0e-03, 4.8e-06],
    [9.2e-07, 1.8e-07, 1.6e-04, 2.4e-02, 9.7e-02, 2.8e-01, 1.6e-01, 2.0e+00, 2.7e-02],
    [1.4e-07, 8.4e-08, 6.6e-06, 1.6e-04, 3.5e-04, 1.7e-03, 3.4e-04, 2.3e-02, 2.5e-05],
    [7.1e-07, 2.0e-07, 7.0e-05, 1.4e-02, 5.1e-02, 5.5e-02, 4.1e-02, 1.1e+00, 1.0e-02],
    [3.9e-08, 2.0e-08, 4.8e-06, 1.0e-03, 7.4e-04, 1.3e-03, 2.1e-04, 9.6e-03, 6.0e-05],
];
const MARGIN = 4;
const simple = { engine: "simple", speed: 4, wheelSpeeds: [6, 6.5, 7, 7.5], brakeLocking: true,
    aerodynamicDrag: [0.5, 50, 1.2] };
const VARIANTS = [["MAN_5t", {}], ["MAN_7t", {}], ["MAN_7t", { drive: "awd6" }], ["MAN_10t", {}],
    ["MAN_10t", { drive: "awd8" }], ["MAN_5t", { brake: "shafts" }], ["MAN_10t", { drive: "awd8", brake: "shafts" }],
    ["MAN_5t", simple],
    ["MAN_5t", { contactMethod: "smc", tireStepSize: 2e-4, tireCollision: "envelope" }]];
const inputs = t => ({
    throttle: t < 0.1 || t > 1.15 ? 0 : Math.min(1, (t - 0.1) / 0.2),
    steering: t > 0.3 && t < 0.8 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.3)) : 0,
    braking: t < 1.2 ? 0 : t < 1.3 ? 0.6 : 1,
});

async function scene(name, options) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setJointSolver("chrono-bb");
    system.world.setBbContactSettings({ maxIterations: 4096 });
    system.world.setMaxPenetrationRecoverySpeed(0.6);
    system.world.resetWheelTerrain(0, Math.fround(0.9));
    // A wrapper in a given system keeps the contact law of that system.
    if (options.contactMethod === "smc") system.world.setSmc();
    const car = system.addVehicleModel(name, { position: [1, 2, 0.65],
        rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)], compiledQuirks: true, ...options });
    return { system, car };
}

const largest = Array(9).fill(0);
let compared = 0;
for (const [variant, [name, options]] of VARIANTS.entries()) {
    const { system, car } = await scene(name, options);
    const [mass, , , axles, nb, ns, motors] = rows(variant, 0)[0];
    const starts = rows(variant, 1), ends = rows(variant, 2);
    assert.equal(starts.length, { 7: 7, 8: 6 }[variant] ?? 9);
    assert.equal(ends.length, starts.length);
    assert.equal(car.axles, axles);
    assert.deepEqual([car.wheels.length, car.brakes.length, car.actuators.length], [2 * axles, 2 * axles, motors]);
    assert.equal(car.brakes.every(id => id === null), options.brake === "shafts");
    assert.equal(car.driveshaft === null, "drive" in options);
    assert.ok(Math.abs(car.state().mass - mass) <= 1e-12 * mass);
    // The body of the port at the place of each compiled body after Initialize.
    const at = 11 + 2 * motors;
    const places = Array.from({ length: nb }, (_, i) => system.world.state(i).position);
    assert.throws(() => system.world.state(nb), RangeError);
    const bodies = places.map((_, i) => {
        const p = starts[0].slice(at + 13 * i, at + 13 * i + 3);
        const found = places.flatMap((q, j) => Math.hypot(...q.map((x, k) => x - p[k])) < 1e-9 ? [j] : []);
        assert.equal(found.length, 1);
        return found[0];
    });
    // The shafts of the port: the axle shafts, the driveline and the brakes. The compiled order has the two brake
    // shafts of an axle after its axle shafts and the rear differential box before the front one.
    const line = car.driveshaft === null ? [] : [0, 1, 2, 4, 3].map(i => 2 * axles + i);
    const shafts = Array.from({ length: axles }, (_, a) => [2 * a, 2 * a + 1,
        ...(options.brake === "shafts" ? [0, 1].map(i => 2 * axles + line.length + 2 * a + i) : [])]).flat();
    shafts.push(...line);
    assert.equal(shafts.length, ns);
    const installed = system.checkpoint();
    const worst = Array(9).fill(0);
    starts.forEach((r, k) => {
        system.restore(installed);
        const time = r[1], lastX = r[2];
        const setpoint = i => ({ value: -r[11 + 2 * i], rate: -r[12 + 2 * i], clock: time, lastX,
            updated: r[0] > 0 ? -r[11 + 2 * i] : null });
        const shaftsAt = at + 13 * nb, tiresAt = shaftsAt + 2 * ns, brakesAt = tiresAt + 16 * axles;
        assert.equal(r.length, brakesAt + 2 * axles);
        car.restartFrom({
            bodies: bodies.map((id, i) => {
                const b = r.slice(at + 13 * i, at + 13 * i + 13);
                return { id, position: b.slice(0, 3), rotation: b.slice(3, 7), velocity: b.slice(7, 10),
                    angularVelocity: b.slice(10).map(x => x * (1 + ULPS * Number.EPSILON)) };
            }),
            shafts: shafts.map((id, i) => ({ id, angle: r[shaftsAt + 2 * i], speed: r[shaftsAt + 2 * i + 1] })),
            tires: car.wheels.map((_, i) => {
                const t = r.slice(tiresAt + 8 * i, tiresAt + 8 * i + 8);
                return { bristles: t.slice(0, 2), lagged: { force: t.slice(2, 5), moment: t.slice(5) } };
            }),
            brakes: car.wheels.map(() => r[4]), gear: 0, shiftElapsed: 0, outputTorque: 0, throttle: 0,
            steering: setpoint(0),
        });
        for (let i = 1; i < motors; i++) car.setSteeringSetpoint(i, setpoint(i));
        car.setSimplePowertrainState({ gear: r[5], motorSpeed: r[6], motorTorque: r[7], motorshaftSpeed: r[8],
            driveshaftTorque: r[9] });
        if (car.driveshaft === null) car.setDriveshaftSpeed(r[10]);
        car.brakeTorques().forEach((torque, i) => {
            const c = r[brakesAt + i];
            assert.ok(Math.abs(torque - c) <= 1e-9 * Math.max(1, c));
        });
        let t = time;
        for (let i = 0; i < 20; i++) {
            car.synchronize(inputs(t));
            car.advance(1e-3);
            t += 1e-3;
        }
        const s = car.state(), p = car.simplePowertrain(), c = ends[k];
        assert.equal(c[0], r[0] + 20);
        const groups = [s.position, s.rotation, [s.speed], s.spindleOmegas, [p.motorSpeed], [p.motorTorque],
            [p.motorshaftSpeed], [p.driveshaftTorque], [s.driveshaftSpeed]];
        const w = 9 + 2 * axles;
        assert.equal(p.gear, c[w], "gear");
        const expected = [c.slice(1, 4), c.slice(4, 8), c.slice(8, 9), c.slice(9, w),
            ...[1, 2, 3, 4, 5].map(i => [c[w + i]])];
        groups.forEach((g, i) => {
            assert.equal(g.length, expected[i].length);
            compared += g.length;
            worst[i] = Math.max(worst[i], ...g.map((x, j) => Math.abs(x - expected[i][j])));
        });
    });
    console.log(`models man wrapper variant ${variant}`, worst.map(v => v.toExponential(1)).join(" "));
    worst.forEach((e, i) => {
        largest[i] = Math.max(largest[i], e);
        assert.ok(e <= MARGIN * MEASURED[variant][i], `variant ${variant} column ${i}: ${e}`);
    });
}
console.log(`models man wrapper: ${compared} values, largest errors`, largest.map(v => v.toExponential(1)).join(" "));

// The calls of a vehicle with four axles.
{
    const { system, car } = await scene("MAN_10t", { wheelSpeeds: [1, 2, 3, 4, 5, 6, 7, 8] });
    const omegas = car.state().spindleOmegas;
    assert.equal(omegas.length, 8);
    omegas.forEach((w, i) => assert.ok(Math.abs(Math.abs(w) - (i + 1)) <= 1e-14, `wheel ${i}: ${w}`));
    assert.equal(car.spindle(3, "right").omega, omegas[7]);
    assert.throws(() => car.spindle(4, "left"), RangeError);
    assert.ok(car.suspension(3, 1).spring.length > 0);
    assert.throws(() => car.suspension(4, 0), RangeError);
    assert.equal(car.debugLog().springs.length, 4);
    assert.deepEqual(car.debugLog().constraints.filter(b => "steering" in b).map(b => b.steering), [0, 1]);
    car.lockAxleDifferential(3, true);
    assert.throws(() => car.lockAxleDifferential(0, true), RangeError);
    const setpoint = { value: 0, rate: 0, clock: 0, lastX: 0 };
    car.setSteeringSetpoint(1, setpoint);
    assert.throws(() => car.setSteeringSetpoint(2, setpoint), RangeError);
    assert.throws(() => car.setSteeringSetpoint(1, { ...setpoint, lastX: 1 }), RangeError);
    // The shafts hold the speed of this driveline.
    assert.throws(() => car.setDriveshaftSpeed(1), RangeError);
    assert.equal(car.applyParkingBrake(true), true);
    // The largest vehicle of the wrappers stays far below the memory limit.
    const saved = system.checkpoint();
    car.synchronize({ steering: 1, braking: 0.5 });
    car.advance(1e-3);
    const after = car.state();
    system.restore(saved);
    car.synchronize({ steering: 1, braking: 0.5 });
    car.advance(1e-3);
    assert.deepEqual(car.state(), after);
}
// Refused options leave the world empty.
{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    for (const [name, options] of [["MAN_7t", { wheelSpeeds: [1, 1, 1, 1] }], ["MAN_10t", { wheelSpeeds: Array(6).fill(1) }],
        ["MAN_5t", { drive: "awd6" }], ["MAN_7t", { drive: "awd8" }], ["MAN_5t", { tire: "pac02" }],
        ["MAN_5t", { tire: "rigidMesh" }], ["MAN_10t", { wheelSpeeds: Array(10).fill(1) }],
        ["MAN_5t", { tireCollision: "envelop" }], ["MAN_5t", { tireStepSize: NaN }],
        // This world has the NSC law.
        ["MAN_5t", { compiledQuirks: 1 }], ["MAN_5t", { contactMethod: "smc" }], ["MAN_5t", { chassisCollision: "mesh" }]]) {
        assert.throws(() => system.addVehicleModel(name, options), RangeError, JSON.stringify([name, options]));
    }
    // Neither shaft engine nor shaft transmission: no powertrain; TMsimple tires.
    const car = system.addVehicleModel("MAN_7t", { engine: "shafts", tire: "tmsimple", chassisFixed: true });
    assert.equal(car.powertrain, false);
    assert.equal(car.simplePowertrain(), null);
    car.synchronize({ throttle: 1 });
    car.advance(1e-3);
    assert.deepEqual(car.state().position, [0, 0, 1]);
}
// Memory of the raw module with the largest vehicle, and refused calls of the new exports without a vehicle.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_steering_setpoint(1, 0, 0, 0, 0, 0, 0), 0);
    assert.equal(raw.wheeled_sync_driveshaft_speed(1), 0);
    assert.equal(raw.wheeled_sync_brake_torques(), 0);
    raw.reset(0, 0, -9.81);
    const text = new TextEncoder().encode("MAN_10t\0drive=4\0brake=1\0wheelSpeeds=1,2,3,4,5,6,7,8");
    const offset = raw.input_buffer(text.length);
    new Uint8Array(raw.memory.buffer, offset, text.length).set(text);
    assert.equal(raw.vehicle_model_add(), 13 + 1 + 8 + 1);
    assert.equal(raw.wheeled_sync_steering_setpoint(1, 0, 0, 0, 0, 2, 0), 0);
    assert.equal(raw.wheeled_sync_suspension(0xffffffff, 0), 0);
    assert.equal(raw.wheeled_sync_spindle(0x80000000, 0), 0);
    assert.equal(raw.wheeled_sync_brake_torques(), 8);
    for (let i = 0; i < 100; i++) assert.equal(raw.vehicle_model_add(), 0);
    const bytes = raw.memory.buffer.byteLength;
    console.log(`models man wrapper memory ${bytes} bytes`);
    assert.ok(bytes <= 96 * 2 ** 20, `${bytes} bytes`);
}
// A vehicle after a reset moves as the first one of a new module, bit for bit: the shafts and couplings of the vehicle
// before it are gone, and vehicles in turn do not add up in the memory.
{
    const add = (raw, text) => {
        raw.reset(0, 0, -9.81);
        const bytes = new TextEncoder().encode(text);
        const offset = raw.input_buffer(bytes.length);
        new Uint8Array(raw.memory.buffer, offset, bytes.length).set(bytes);
        assert.ok(raw.vehicle_model_add() > 0, text);
    };
    const drive = (raw, steps) => {
        for (let i = 0; i < steps; i++) {
            assert.equal(raw.wheeled_sync_synchronize(0.2, 1, 0, 0), 1);
            assert.equal(raw.wheeled_sync_advance(1e-3), 1);
        }
        return Array.from({ length: raw.system_counts() && 13 }, (_, i) => raw.state(0, i));
    };
    const fresh = (await WebAssembly.instantiate(module, {})).exports, used = (await WebAssembly.instantiate(module, {})).exports;
    add(fresh, "MAN_5t\0speed=5");
    for (const before of ["MAN_5t\0speed=5", "MAN_7t", "MAN_10t\0drive=4\0brake=1"]) {
        add(used, before);
        drive(used, 3);
    }
    add(used, "MAN_5t\0speed=5");
    assert.deepEqual(drive(used, 20), drive(fresh, 20));
    // The checkpoint of a vehicle brings it back after a reset, and after a reset that a shaft of its own followed.
    const size = used.checkpoint_save(4);
    assert.ok(size > 0);
    const saved = new Uint8Array(used.memory.buffer, used.checkpoint_buffer(), size).slice();
    const onward = drive(used, 5);
    for (const shafts of [0, 1]) {
        used.reset(0, 0, -9.81);
        assert.equal(used.wheeled_sync_advance(1e-3), 0);
        for (let i = 0; i < shafts; i++) assert.equal(used.shaft_add(1, 0, 2, 0, 0), 1);
        assert.equal(used.shaft_count(), shafts);
        const offset = used.input_buffer(size);
        new Uint8Array(used.memory.buffer, offset, size).set(saved);
        assert.ok(used.checkpoint_load(4) > 0);
        assert.deepEqual(drive(used, 5), onward);
    }
    // The vehicles of the other exports, which the caller steps, and a shaft train alone, which has no world.
    const car = raw => {
        raw.reset(0, 0, -9.81);
        assert.ok(raw.model_car_add(1, 2, 3, 2, 2, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 5, 0, 0, 0, 0) > 0);
        for (let i = 0; i < 10; i++) assert.equal(raw.shaft_coupled_step(1e-3), 1);
        return [raw.shaft_link_count(), ...Array.from({ length: 13 }, (_, i) => raw.state(0, i))];
    };
    const [one, two] = [car(fresh), car(used)];
    assert.deepEqual(two, one);
    assert.deepEqual(car(used), one);
    const shafts = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(shafts.shaft_add(1, 0, 2, 0, 0), 1);
    shafts.reset(0, 0, -9.81);
    assert.equal(shafts.shaft_read(0, 1), 2);
    // The heap settles at one page more and then stays the same (over 6000 vehicles). The layout of the allocations
    // decides when it takes that page, after 20 or after 293 vehicles. Vehicles that stay in the memory take far more.
    let first;
    for (let i = 0; i < 300; i++) {
        add(used, "MAN_10t\0drive=4\0brake=1");
        if (i === 99) first = used.memory.buffer.byteLength;
    }
    assert.ok(used.memory.buffer.byteLength - first <= 2 ** 16, `${used.memory.buffer.byteLength - first} bytes more`);
}
