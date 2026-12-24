// car.setAerodynamicDrag, car.addExternalLoad and car.setExternalLoad (ChChassis::SetAerodynamicDrag and
// AddExternalForceTorque) through Wasm, against the compiled vehicle table of rust/tests/wheeled_chassis_loads.rs
// (wheeled-chassis-loads.csv), with the same declared tolerances: x 5e-3 m, y 0.01 m, z 5e-4 m, speed 0.012 m/s,
// yaw rate 6e-3 rad/s, spindle omegas 0.15 rad/s, first gear on every row. The driver reads the time as a sum of steps.
// Usage: node wheeled_chassis_loads.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [5e-3, 0.01, 5e-4, 0.012, 6e-3, 0.15, 0.15, 0.15, 0.15];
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
const rows = (await readFile(new URL("wheeled-chassis-loads.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 258);
// The load of the compiled ExternalForceTorque at time t, in the chassis COM frame.
const given = t => ({ force: [0, 6000 * Math.sin(2 * Math.PI * t), -500 * t], point: [1, 0, 0.3],
    torque: [0, 0, 400 * Math.cos(Math.PI * t)] });

const worst = new Array(9).fill(0);
let row = 0;
for (const variant of [0, 1, 2]) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 150 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    // The Pitman idler takes the plane-row Jacobian of the compiled ChLinkRevoluteSpherical (see wheeled_sync.mjs).
    let idlers = 0;
    for (let j = 0; j < world.jointCount(); j++) if (world.setCompiledJacobian(j, true)) idlers++;
    assert.equal(idlers, 1);
    // Values that are not finite, a drag index and an unknown index are refused.
    assert.throws(() => car.setAerodynamicDrag(NaN, 5, 1.2), RangeError);
    assert.throws(() => car.addExternalLoad({ force: [Infinity, 0, 0] }), RangeError);
    let external = -1;
    if (variant < 2) assert.equal(car.setAerodynamicDrag(60, 5, 1.2), 0);
    if (variant === 1) {
        assert.equal(car.setAerodynamicDrag(60, 5, 1.2), 1);
        external = car.addExternalLoad();
        assert.equal(external, 2);
        assert.throws(() => car.setExternalLoad(0, given(0)), RangeError);
        assert.throws(() => car.setExternalLoad(3, given(0)), RangeError);
    }
    let time = 0;
    for (let i = 0; i <= 1700; ++i) {
        if (i % 20 === 0) {
            const s = car.state();
            const c = rows[row++];
            assert.deepEqual([variant, i, s.gear], [c[0], c[1], c[12]]);
            const r = [...s.position, s.speed];
            for (let k = 0; k < 4; ++k) {
                const error = Math.abs(r[k] - c[k + 3]);
                worst[k] = Math.max(worst[k], error);
                assert.ok(error <= TOLERANCE[k], `column ${k} at ${variant} ${i}: ${r[k]} vs ${c[k + 3]}`);
            }
            s.spindleOmegas.forEach((omega, k) => {
                const error = Math.abs(omega - c[k + 8]);
                worst[k + 5] = Math.max(worst[k + 5], error);
                assert.ok(error <= TOLERANCE[k + 5], `omega ${k} at ${variant} ${i}: ${omega} vs ${c[k + 8]}`);
            });
        }
        if (i === 1700) break;
        if (external >= 0) car.setExternalLoad(external, given(time));
        car.synchronize({ throttle: 0.5 });
        time += 1e-3;
        car.advance(1e-3);
    }
}
// At most 256 chassis loads (MAX_CHASSIS_LOADS): 2000 more calls are refused and keep the memory under 96 MiB.
{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    for (let i = 0; i < 256; ++i) assert.equal(car.setAerodynamicDrag(0.5, 1, 1.2), i);
    const start = system.memoryBytes();
    for (let i = 0; i < 1000; ++i) {
        assert.throws(() => car.setAerodynamicDrag(0.5, 1, 1.2), RangeError);
        assert.throws(() => car.addExternalLoad({ force: [1, 0, 0] }), RangeError);
    }
    assert.equal(system.memoryBytes(), start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
// Without a vehicle the exports report nothing.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_aerodynamic_drag(1, 1, 1), -1);
    assert.equal(raw.wheeled_sync_external_load(-1, 0, 0, 0, 0, 0, 0, 0, 0, 0), -1);
}
console.log("wheeled chassis loads largest errors (yaw rate compared natively)",
    worst.map(v => v.toPrecision(2)).join(" "));
