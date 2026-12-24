// The shared wrapper of the model classes through Wasm (addVehicleModel), against the same compiled wrapper
// table as rust/tests/models_wrapper.rs (models-wrapper.csv, variant 0: hmmwv::HMMWV_Full with TMeasy tires),
// with the same declared tolerances: until 0.4 s position and rotation 1e-4, speed 1e-3 m/s, spindle omegas and
// engine speed 1e-2 rad/s; over 1.5 s x and y 0.03 m, z 1e-3 m, rotation 4e-3, speed 0.04 m/s, spindle omegas
// 1.5 rad/s, engine speed 0.5 rad/s; the gear on every row and the mass to 1e-12 relative. The shared world is
// configured as the wrapper configures its own system (ChVehicle: Barzilai-Borwein with 150 iterations, a
// recovery speed of 0.6 m/s). The driver reads the time as a sum of steps, as ChSystem::GetChTime does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("models-wrapper.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number)).filter(r => r[0] === 0).map(r => r.slice(1));
assert.equal(rows.length, 76);

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// Refused names and options leave the system empty.
const refused = [
    ["HMMWV", { tire: "tmeasy" }],
    ["HMMWV_Full", {}],
    ["HMMWV_Full", { tire: "tmeasy", chassisCollision: "primitives" }],
    ["HMMWV_Full", { tire: "tmeasy", wheelSpeeds: [1, 1, 1, 1] }],
    ["HMMWV_Full", { tire: "tmeasy", drive: "fwd" }],
    ["HMMWV_Full", { tire: "tmeasy", rotation: [2, 0, 0, 0] }],
    ["HMMWV_Full", { tire: "tmeasy", engine: "simpleMap" }],
];
for (const [name, options] of refused) assert.throws(() => system.addVehicleModel(name, options), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "spline" }), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "tmeasy", speed: NaN }), RangeError);
assert.equal(world.addBody(), 0);
const fresh = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const s0 = fresh;
s0.world.setJointSolver("chrono-bb");
s0.world.setBbContactSettings({ maxIterations: 150 });
s0.world.setMaxPenetrationRecoverySpeed(0.6);
s0.world.resetWheelTerrain(0, Math.fround(0.9));
const car = s0.addVehicleModel("HMMWV_Full", { tire: "tmeasy", position: [0, 0, 0.5] });
assert.ok(car.powertrain);
// A second vehicle in the same world is refused.
assert.throws(() => s0.addVehicleModel("HMMWV_Full", { tire: "tmeasy" }), RangeError);
for (const wheel of car.wheels) s0.world.setTireForceLag(wheel, true);

const inputs = t => ({
    throttle: t < 0.2 ? 0 : Math.min(1, (t - 0.2) / 0.3),
    steering: t > 0.4 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
});
const tolerance = (column, start) => {
    if (column >= 2 && column <= 8) return start ? 1e-4 : column <= 3 ? 0.03 : column === 4 ? 1e-3 : 4e-3;
    if (column === 9) return start ? 1e-3 : 0.04;
    if (column >= 10 && column <= 13) return start ? 1e-2 : 1.5;
    if (column === 15) return start ? 1e-2 : 0.5;
    return undefined;
};
const worst = Array(16).fill(0);
let time = 0;
for (let i = 0, row = 0; i <= 1500; i++) {
    if (i % 20 === 0) {
        const s = car.state();
        const r = [i, time, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed, s.mass];
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[14], c[14], `gear at step ${i}`);
        assert.ok(Math.abs(r[16] - c[16]) <= 1e-12 * c[16], `mass ${r[16]} ${c[16]}`);
        for (let column = 2; column < 16; column++) {
            const limit = [tolerance(column, false), i <= 400 ? tolerance(column, true) : undefined];
            if (limit[0] === undefined) continue;
            const error = Math.abs(r[column] - c[column]);
            worst[column] = Math.max(worst[column], error);
            for (const l of limit) if (l !== undefined) assert.ok(error <= l, `column ${column} step ${i}: ${r[column]} ${c[column]}`);
        }
    }
    if (i === 1500) break;
    car.synchronize(inputs(time));
    time += 1e-3;
    car.advance(1e-3);
}
const last = rows.at(-1);
assert.ok(last[2] > 2 && Math.abs(last[3]) > 0.1 && last[15] > 200);
// Every option key reaches the wrapper; a fixed chassis keeps its place through a step.
{
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const fixed = s.addVehicleModel("HMMWV_Full", {
        tire: "pac02", chassisFixed: true, speed: 3, aerodynamicDrag: [0.5, 5, 1.2], drive: "awd", brake: "simple",
        steering: "pitmanArm", engine: "shafts", transmission: "automaticShafts", contactMethod: "nsc",
        chassisCollision: "none", tirePressure: 0, tireStepSize: -1, wheelSpeeds: [0, 0, 0, 0], brakeLocking: false,
        rotation: [1, 0, 0, 0],
    });
    fixed.lockAxleDifferential(1, true);
    fixed.lockAxleDifferential(-1, false);
    fixed.lockCentralDifferential(true);
    fixed.synchronize();
    fixed.advance(1e-3);
    assert.deepEqual(fixed.state().position, [0, 0, 1]);
}
// The raw export refuses malformed option text without growing the memory.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.vehicle_model_add(), 0);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) assert.equal(raw.vehicle_model_add(), 0);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log("models wrapper largest errors", worst.slice(2).map(v => v.toPrecision(2)).join(" "));
