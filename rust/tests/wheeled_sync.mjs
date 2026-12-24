// The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance through Wasm, against the same compiled tables as
// rust/tests/wheeled_sync.rs (wheeled-sync.csv and wheeled-sync-state.csv, variant 0), with the same declared
// tolerances and the compiled plane row of the revolute-spherical joint (setCompiledQuirks({
// revoluteSphericalJacobian: true })). A free run until steering starts at 0.4 s: position and rotation 1e-4, speed
// 1e-3 m/s, spindle omegas 1e-2 rad/s, shaft speeds 2e-2 rad/s, output torque 3 N m, the gear on every row and the
// mass to 1e-12 relative. Then a restarted replay: from the compiled state of each row (restartFrom) over the next 20
// steps, against the next row, with the tolerances RESTARTED of wheeled_sync.rs, the gear and the shift step exact.
// The driver reads the time as a sum of steps, as ChSystem::GetChTime does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`hmmwv/${p}.json`, await read(p)])));
const [manifest, engine, transmission, tire] = await Promise.all([
    read("vehicle/HMMWV_Vehicle_4WD"), read("powertrain/HMMWV_EngineShafts"),
    read("powertrain/HMMWV_AutomaticTransmissionShafts"), read("tire/HMMWV_TMeasyTire")]);
const rows = (await readFile(new URL("wheeled-sync.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number)).filter(r => r[0] === 0).map(r => r.slice(1));
assert.equal(rows.length, 131);

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.setCompiledQuirks({ revoluteSphericalJacobian: true });
world.resetWheelTerrain(0, Math.fround(0.9));
// Rejected installations leave the system empty.
assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { engine }), RangeError);
assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { rotation: [0, 0, 0, 0] }), RangeError);
const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
assert.ok(car.powertrain);
for (const wheel of car.wheels) {
    world.fitTMeasy(wheel, tire);
    world.setTireForceLag(wheel, true);
}
assert.throws(() => car.synchronize({ throttle: NaN }), RangeError);
assert.throws(() => car.advance(0), RangeError);

const inputs = t => ({
    throttle: t < 0.2 ? 0 : t < 2.2 ? Math.min(1, (t - 0.2) / 0.3) : 0,
    steering: t > 0.4 && t < 1.65 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
    braking: t < 2.3 ? 0 : 0.8,
});
const tolerance = column => {
    if (column >= 2 && column <= 8) return 1e-4;
    if (column === 9) return 1e-3;
    if (column >= 10 && column <= 13) return 1e-2;
    if (column >= 15 && column <= 17) return 2e-2;
    if (column === 18) return 3;
    return undefined;
};
const RESTARTED = [undefined, undefined, 3.9e-5, 5.9e-5, 9.4e-5, 1.5e-6, 4.2e-5, 1.94e-5, 1.04e-4, 0.012, 0.99, 1.24,
    0.27, 0.77, undefined, 0.043, 0.038, 0.58, 138];
const vehicleRow = (i, shift) => {
    const s = car.state();
    return [i, i * 1e-3, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed,
        s.motorshaftSpeed, s.driveshaftSpeed, s.outputTorque, s.mass, shift];
};
// No contacts: the brakes apply the command of the previous step, as the compiled ChLinkLockBrake does.
car.setBrakeLag(true);
// Bodies and checkpoint of the installed vehicle, before the quirk, which a checkpoint does not hold.
world.setCompiledQuirks({});
const installed = system.checkpoint();
world.setCompiledQuirks({ revoluteSphericalJacobian: true });
const positions = [];
for (let i = 0; ; i++) {
    try { positions.push(world.state(i).position); } catch { break; }
}
assert.equal(positions.length, 19);
const freeWorst = Array(19).fill(0);
let time = 0;
for (let i = 0, row = 0; i <= 400; i++) {
    if (i % 20 === 0) {
        const r = vehicleRow(i, -1);
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[14], c[14], `gear at step ${i}`);
        assert.ok(Math.abs(r[19] - c[19]) <= 1e-12 * c[19]);
        assert.equal(c[20], -1);
        for (let column = 2; column < 19; column++) {
            const error = Math.abs(r[column] - c[column]);
            freeWorst[column] = Math.max(freeWorst[column], error);
            const limit = tolerance(column);
            if (limit !== undefined) assert.ok(error <= limit, `column ${column} step ${i}: ${r[column]} ${c[column]}`);
        }
    }
    if (i === 400) break;
    car.synchronize(inputs(time));
    time += 1e-3;
    car.advance(1e-3);
}
console.log("wheeled sync free run until 0.4 s", freeWorst.slice(2).map(v => v.toPrecision(2)).join(" "));

// The compiled state rows (layout of src/tests/rust/wheeled-sync.sh) and the restarted replay.
const stateRows = (await readFile(new URL("wheeled-sync-state.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const [, , nb, ns, nt] = stateRows[0];
const states = stateRows.slice(1);
assert.equal(states.length, rows.length);
assert.deepEqual([nb, ns, nt], [19, 15, 4]);
assert.ok(states.every(r => r.length === 11 + 13 * nb + 2 * ns + 9 * nt));
// The port's body of each compiled body by its position after Initialize; the compiled driveline adds the rear
// differential box before the front one.
const bodyMap = Array.from({ length: nb }, (_, c) => {
    const p = states[0].slice(11 + 13 * c, 14 + 13 * c);
    const found = positions.flatMap((q, j) => Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]) < 1e-6 ? [j] : []);
    assert.equal(found.length, 1);
    return found[0];
});
const SHAFTS = [0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12, 13, 14];
const vehicleState = r => {
    const at = 11 + 13 * nb, tiresAt = at + 2 * ns;
    // The port's steering drive prescribes the chassis angle relative to the arm: its setpoint is the negative of
    // the compiled one.
    const value = -r[4];
    return {
        bodies: bodyMap.map((id, c) => {
            const b = r.slice(11 + 13 * c, 24 + 13 * c);
            return { id, position: b.slice(0, 3), rotation: b.slice(3, 7), velocity: b.slice(7, 10),
                angularVelocity: b.slice(10, 13) };
        }),
        shafts: SHAFTS.map((id, c) => ({ id, angle: r[at + 2 * c], speed: r[at + 2 * c + 1] })),
        tires: Array.from({ length: nt }, (_, w) => {
            const t = r.slice(tiresAt + 8 * w, tiresAt + 8 * w + 8);
            return { bristles: t.slice(0, 2), lagged: { force: t.slice(2, 5), moment: t.slice(5, 8) } };
        }),
        // GetBrakeTorque over the 4000 N m of both brake files.
        brakes: r.slice(tiresAt + 8 * nt, tiresAt + 9 * nt).map(torque => torque / 4000),
        gear: r[6], shiftElapsed: r[2] - r[7], outputTorque: r[8], throttle: r[9],
        steering: { value, rate: -r[5], clock: r[2], lastX: r[3], updated: r[1] > 0 ? value : null },
    };
};
const worst = Array(19).fill(0);
for (let k = 0; k + 1 < states.length; k++) {
    system.restore(installed);
    world.setCompiledQuirks({ revoluteSphericalJacobian: true });
    car.restartFrom(vehicleState(states[k]));
    let t = states[k][2];
    let shift = rows[k][20];
    for (let i = 20 * k; i < 20 * k + 20; i++) {
        car.synchronize(inputs(t));
        t += 1e-3;
        const gear = car.state().gear;
        car.advance(1e-3);
        if (car.state().gear !== gear) shift = i;
    }
    const r = vehicleRow(20 * (k + 1), shift), c = rows[k + 1];
    assert.equal(r[14], c[14], `gear at step ${c[0]}`);
    assert.equal(r[20], c[20], `shift at step ${c[0]}`);
    for (let column = 2; column < 19; column++) {
        const error = Math.abs(r[column] - c[column]);
        worst[column] = Math.max(worst[column], error);
        const limit = RESTARTED[column];
        if (limit !== undefined) assert.ok(error <= limit, `restarted column ${column} step ${c[0]}: ${r[column]} ${c[column]}`);
    }
}
assert.equal(rows.at(-1)[14], 2);
// A refused state changes nothing.
{
    const good = vehicleState(states[60]);
    system.restore(installed);
    const before = car.state();
    for (const edit of [s => { s.gear = 99; }, s => { s.throttle = 2; }, s => { s.tires.pop(); },
        s => { s.bodies[0].id = 999; }, s => { s.steering.lastX = 9; }, s => { s.shafts[0].id = 15; },
        s => { s.brakes.pop(); }, s => { s.brakes[1] = 1.5; }]) {
        const bad = structuredClone(good);
        edit(bad);
        assert.throws(() => car.restartFrom(bad), RangeError);
        assert.deepEqual(car.state(), before);
    }
    car.restartFrom(good);
    assert.equal(car.state().gear, good.gear);
}
// The raw exports without a vehicle report nothing and keep the memory bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_state(), 0);
    assert.equal(raw.wheeled_sync_add(0, 0, 0.5, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), 0);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) {
        assert.equal(raw.wheeled_sync_synchronize(0, 0, 0, 0), 0);
        assert.equal(raw.wheeled_sync_advance(1e-3), 0);
        assert.equal(raw.wheeled_sync_disconnect(), 0);
        assert.equal(raw.wheel_set_tire_force_lag(0, 2), 0);
    }
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
// One vehicle in a world: 400 more installations are refused, add no body and keep the memory; a world without
// its bodies takes a vehicle again.
{
    const one = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    one.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    const next = one.world.addBody();
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const empty = s.checkpoint();
    const first = s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    assert.throws(() => s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission }), RangeError);
    const start = s.memoryBytes();
    for (let i = 0; i < 400; ++i) assert.throws(() => s.addSyncedWheeledVehicle(manifest, parts), RangeError);
    assert.equal(s.memoryBytes(), start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
    assert.equal(s.world.addBody(), next);
    // A restore without the bodies of the vehicle frees the world: the old handle no longer steps, a new vehicle
    // installs.
    s.restore(empty);
    assert.throws(() => first.synchronize(), RangeError);
    assert.throws(() => first.advance(1e-3), RangeError);
    s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    assert.equal(s.world.addBody(), next);
}
console.log("wheeled sync restarted largest errors", worst.slice(2, 19).map(v => v.toPrecision(2)).join(" "));
