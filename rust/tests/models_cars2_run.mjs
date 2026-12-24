// The simple-map powertrain of the shared wrapper through Wasm (addVehicleModel with engine "simpleMap" and
// transmission "automaticSimpleMap"), against the same compiled table as rust/tests/models_cars2_run.rs
// (models-cars2-run.csv, variant 1: hmmwv::HMMWV_Reduced with TMeasy tires, 3 s through four gear shifts), with the
// declared tolerances of that test: until 0.4 s position 1e-8 m, rotation 1e-9, speed 1e-5 m/s, spindle omegas
// 1e-4 rad/s, engine and transmission motorshaft speeds 1e-3 rad/s, output torque 1e-2 N m; over 3 s x and y 0.02 m,
// z 1e-4 m, rotation 1e-3, speed 5e-3 m/s, spindle omegas 0.3 rad/s, motorshaft speeds 0.2 rad/s, output torque
// 1 N m; the gear on every row and the mass to 1e-12 relative. The shared world is configured as the wrapper
// configures its own system (ChVehicle: Barzilai-Borwein with 150 iterations, a recovery speed of 0.6 m/s).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-cars2-run.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = table.filter(r => r[0] === 1).map(r => r.slice(1));
assert.equal(rows.length, 151);
// Columns after variant: step, time, position 2..4, rotation 5..8, speed 9, spindle omegas 10..13, gear 14,
// engine speed 15, mass 16, transmission motorshaft speed 17, output torque 18.
const tolerance = (column, start) => {
    if (column >= 2 && column <= 4) return start ? 1e-8 : column <= 3 ? 0.02 : 1e-4;
    if (column >= 5 && column <= 8) return start ? 1e-9 : 1e-3;
    if (column === 9) return start ? 1e-5 : 5e-3;
    if (column >= 10 && column <= 13) return start ? 1e-4 : 0.3;
    if (column === 15 || column === 17) return start ? 1e-3 : 0.2;
    if (column === 18) return start ? 1e-2 : 1;
    return undefined;
};
const inputs = t => ({
    throttle: t < 0.2 ? 0 : Math.min(1, (t - 0.2) / 0.3),
    steering: t > 0.4 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
});
const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// A shaft engine with a simple transmission is refused and leaves the world empty.
assert.throws(() => system.addVehicleModel("HMMWV_Reduced",
    { tire: "tmeasy", engine: "shafts", transmission: "automaticSimpleMap" }), RangeError);
// jeep::Cherokee builds shaft brakes for every brake type, which the wheeled vehicle does not install yet.
assert.throws(() => system.addVehicleModel("Cherokee", { position: [0, 0, 0.5] }), RangeError);
assert.throws(() => system.addVehicleModel("Cherokee", { brake: "simple", tire: "pac02" }), RangeError);
const car = system.addVehicleModel("HMMWV_Reduced",
    { tire: "tmeasy", engine: "simpleMap", transmission: "automaticSimpleMap", position: [0, 0, 0.5] });
assert.ok(car.powertrain);
const worst = Array(19).fill(0);
let time = 0;
for (let i = 0, row = 0; i <= 3000; i++) {
    if (i % 20 === 0) {
        const s = car.state();
        const r = [i, time, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed, s.mass,
            s.motorshaftSpeed, s.outputTorque];
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[14], c[14], `gear at step ${i}`);
        assert.ok(Math.abs(r[16] - c[16]) <= 1e-12 * c[16], `mass ${r[16]} ${c[16]}`);
        for (let column = 2; column < 19; column++) {
            const limit = tolerance(column, false);
            if (limit === undefined) continue;
            const error = Math.abs(r[column] - c[column]);
            worst[column] = Math.max(worst[column], error);
            assert.ok(error <= limit, `column ${column} step ${i}: ${r[column]} ${c[column]}`);
            if (i <= 400) assert.ok(error <= tolerance(column, true), `column ${column} step ${i}: ${r[column]} ${c[column]}`);
        }
    }
    if (i === 3000) break;
    car.synchronize(inputs(time));
    time += 1e-3;
    car.advance(1e-3);
}
const last = rows.at(-1);
assert.ok(last[2] > 10 && last[14] >= 4);
console.log("models cars2 run HMMWV_Reduced simple map largest errors",
    worst.slice(2).map(v => v.toPrecision(2)).join(" "));
