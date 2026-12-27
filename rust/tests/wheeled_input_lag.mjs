// The steering rack and the chassis loads of a JSON HMMWV one step late (setSteeringLag, setLoadLag) and at once, through
// Wasm, against the same compiled table as rust/tests/wheeled_input_lag.rs (wheeled-input-lag.csv, format and scene in
// src/tests/rust/wheeled-input-lag.sh), with the same bound: 1e-9 in m, m/s and rad/s, declared before the comparison.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_RackPinion", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`hmmwv/${p}.json`, await read(p)])));
const manifest = (await read("vehicle/HMMWV_Vehicle")).replace("HMMWV_PitmanArm", "HMMWV_RackPinion");
const table = (await readFile(new URL("wheeled-input-lag.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(table.length, 62);
const BOUND = 1e-9;

const replay = async (lag, variant) => {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 4096 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    const car = system.addSyncedWheeledVehicle(manifest, parts, { position: [0, 0, 5], speed: 20 });
    car.setAerodynamicDrag(0.6, 50, 1.2);
    car.setSteeringLag(lag);
    car.setLoadLag(lag);
    for (const bad of [1, undefined, "on"]) {
        assert.throws(() => car.setSteeringLag(bad), RangeError);
        assert.throws(() => car.setLoadLag(bad), RangeError);
    }
    // The values of the synchronize before a restart: only with the lag, for a load of the vehicle, and finite.
    assert.throws(() => car.setHeldLoad(1, { force: [1, 0, 0] }), RangeError);
    assert.throws(() => car.setHeldLoad(0, { torque: [0, NaN, 0] }), RangeError);
    if (!lag) assert.throws(() => car.setHeldLoad(0, { force: [1, 0, 0] }), RangeError);
    const worst = new Array(8).fill(0);
    let index;
    for (const [i, row] of table.filter(r => r[0] === variant).entries()) {
        const rack = world.steeringState(car.actuator), body = world.state(car.chassis);
        const ours = [rack.displacement, rack.velocity, ...body.position, ...body.velocity];
        ours.forEach((v, k) => { worst[k] = Math.max(worst[k], Math.abs(v - row[2 + k])); });
        if (i === 30) break;
        const load = { force: [0, 1e4 * i, 0], point: [1, 0, 0.3], torque: [0, 0, 400 * i] };
        if (i === 15) index = car.addExternalLoad(load);
        else if (i > 15) car.setExternalLoad(index, load);
        car.synchronize({ steering: i < 3 ? 0 : i < 11 ? 0.4 : -0.2 });
        car.advance(1e-3);
    }
    return worst;
};

const late = await replay(true, 0), present = await replay(false, 1);
for (const worst of [late, present]) assert.ok(worst.every(e => e <= BOUND), `${worst}`);
// Without the switches the compiled motion is missed: the rack by the speed of a steering step.
const missed = await replay(false, 0);
assert.ok(missed[1] > 0.1 && missed[6] > 1e-3 && missed[5] > 1e-7, `${missed}`);
console.log(`wheeled input lag: largest differences ${late.map(e => e.toExponential(1))} with the switches, ` +
    `${present.map(e => e.toExponential(1))} without`);
