// The shared wrapper of the model classes through Wasm (addVehicleModel), against the same compiled wrapper
// table as rust/tests/models_wrapper.rs (models-wrapper.csv, variant 0: hmmwv::HMMWV_Full with TMeasy tires),
// with the same declared tolerances for HMMWV_Full: until 0.4 s position and rotation 4e-5, speed 5e-4 m/s, spindle
// omegas 2.5e-3 rad/s and engine speed 2e-3 rad/s; over 1.5 s x and y 0.02 m, z 8e-4 m, rotation 2.7e-3, speed
// 0.035 m/s, spindle omegas 0.55 rad/s, engine speed 0.2 rad/s; the gear on every row and the mass to 1e-12 relative. The shared world is
// configured as the wrapper configures its own system (ChVehicle: Barzilai-Borwein with 150 iterations, a
// recovery speed of 0.6 m/s). The driver reads the time as a sum of steps, as ChSystem::GetChTime does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-wrapper.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const reference = variant => table.filter(r => r[0] === variant).map(r => r.slice(1));

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// Refused names and options leave the system empty.
const refused = [
    ["HMMWV", { tire: "tmeasy" }],
    ["HMMWV_Full", { tire: "rigidMesh" }],
    ["HMMWV_Full", { tire: "tmeasy", chassisCollision: "primitives" }],
    ["HMMWV_Full", { tire: "tmeasy", wheelSpeeds: [1, 1, 1, 1, 1, 1] }],
    ["HMMWV_Full", { tire: "tmeasy", drive: "fwd" }],
    ["HMMWV_Full", { tire: "tmeasy", rotation: [2, 0, 0, 0] }],
    ["HMMWV_Full", { tire: "tmeasy", engine: "simpleMap" }],
];
for (const [name, options] of refused) assert.throws(() => system.addVehicleModel(name, options), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "spline" }), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "tmeasy", speed: NaN }), RangeError);
assert.equal(world.addBody(), 0);
// HMMWV_Reduced (variant 2) with the tolerances of models_wrapper.rs: until 0.4 s position 5e-7, rotation 2e-6,
// speed 4e-6, spindle omegas 1e-5, engine speed 1.5e-3; over 1.5 s x and y 1.5e-3, z 3e-5, rotation 3.5e-4, speed
// 2.5e-3, spindle omegas 0.03, engine speed 0.012.
const tolerances = {
    HMMWV_Full: (column, start) => {
        if (column >= 2 && column <= 8) return start ? 4e-5 : column <= 3 ? 0.02 : column === 4 ? 8e-4 : 2.7e-3;
        if (column === 9) return start ? 5e-4 : 0.035;
        if (column >= 10 && column <= 13) return start ? 2.5e-3 : 0.55;
        if (column === 15) return start ? 2e-3 : 0.2;
        return undefined;
    },
    HMMWV_Reduced: (column, start) => {
        if (column >= 2 && column <= 4) return start ? 5e-7 : column <= 3 ? 1.5e-3 : 3e-5;
        if (column >= 5 && column <= 8) return start ? 2e-6 : 3.5e-4;
        if (column === 9) return start ? 4e-6 : 2.5e-3;
        if (column >= 10 && column <= 13) return start ? 1e-5 : 0.03;
        if (column === 15) return start ? 1.5e-3 : 0.012;
        return undefined;
    },
};
const inputs = t => ({
    throttle: t < 0.2 ? 0 : Math.min(1, (t - 0.2) / 0.3),
    steering: t > 0.4 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
});
async function replay(name, variant) {
    const rows = reference(variant);
    assert.equal(rows.length, 76);
    const s0 = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    s0.world.setJointSolver("chrono-bb");
    s0.world.setBbContactSettings({ maxIterations: 150 });
    s0.world.setMaxPenetrationRecoverySpeed(0.6);
    s0.world.resetWheelTerrain(0, Math.fround(0.9));
    const car = s0.addVehicleModel(name, { tire: "tmeasy", position: [0, 0, 0.5] });
    assert.ok(car.powertrain);
    // A second vehicle in the same world is refused.
    assert.throws(() => s0.addVehicleModel(name, { tire: "tmeasy" }), RangeError);
    const tolerance = tolerances[name];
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
                const limits = [tolerance(column, false), i <= 400 ? tolerance(column, true) : undefined];
                if (limits[0] === undefined) continue;
                const error = Math.abs(r[column] - c[column]);
                worst[column] = Math.max(worst[column], error);
                for (const l of limits) {
                    if (l !== undefined) assert.ok(error <= l, `${name} column ${column} step ${i}: ${r[column]} ${c[column]}`);
                }
            }
        }
        if (i === 1500) break;
        car.synchronize(inputs(time));
        time += 1e-3;
        car.advance(1e-3);
    }
    const last = rows.at(-1);
    assert.ok(last[2] > 2 && Math.abs(last[3]) > 0.1 && last[15] > 200);
    console.log(`models wrapper ${name} largest errors`, worst.slice(2).map(v => v.toPrecision(2)).join(" "));
}
await replay("HMMWV_Full", 0);
await replay("HMMWV_Reduced", 2);
// Every option key reaches the wrapper; a fixed chassis keeps its place through a step.
{
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const fixed = s.addVehicleModel("HMMWV_Full", {
        tire: "pac02", chassisFixed: true, speed: 3, aerodynamicDrag: [0.5, 5, 1.2], drive: "awd", brake: "simple",
        steering: "pitmanArm", engine: "shafts", transmission: "automaticShafts", contactMethod: "nsc",
        chassisCollision: "none", tirePressure: 0, tireStepSize: 5e-4, tireCollision: "fourPoints", wheelSpeeds: [0, 0, 0, 0], brakeLocking: false,
        rotation: [1, 0, 0, 0],
    });
    fixed.lockAxleDifferential(1, true);
    fixed.lockAxleDifferential(-1, false);
    fixed.lockCentralDifferential(true);
    fixed.synchronize();
    fixed.advance(1e-3);
    assert.deepEqual(fixed.state().position, [0, 0, 1]);
}
// The contact method, tire step, tire collision type, wheel speeds and brake locking reach the parts.
for (const compiledQuirks of [false, true]) {
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const smc = { tire: "tmeasy", contactMethod: "smc" };
    // A given system keeps its contact law, which is NSC here.
    assert.throws(() => s.addVehicleModel("HMMWV_Full", smc), RangeError);
    s.world.setSmc();
    const car = s.addVehicleModel("HMMWV_Full", { ...smc, tireCollision: "envelope", wheelSpeeds: [1, 2, 3, 4],
        engine: "simpleMap", transmission: "automaticSimpleMap", brakeLocking: true, compiledQuirks });
    for (const wheel of car.wheels) {
        assert.equal(s.world.wheelDiscMethod(wheel), "envelope");
        // ChTire keeps 1 ms, the port follows the system.
        assert.equal(s.world.tireStep(wheel), compiledQuirks ? 1e-3 : null);
    }
    car.state().spindleOmegas.forEach((w, i) => assert.ok(Math.abs(Math.abs(w) - (i + 1)) <= 1e-14, `wheel ${i}: ${w}`));
    car.synchronize({ braking: 1 });
    car.synchronize({ braking: 1 });
    assert.ok(car.brakes.every(id => s.world.brakeState(id).locked));
    const other = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const free = other.addVehicleModel("HMMWV_Full", { tire: "tmeasy", tireStepSize: 1e-4, tireCollision: "fourPoints" });
    for (const wheel of free.wheels) {
        assert.equal(other.world.wheelDiscMethod(wheel), "four-points");
        assert.equal(other.world.tireStep(wheel), 1e-4);
    }
    free.synchronize({ braking: 1 });
    free.synchronize({ braking: 1 });
    assert.ok(free.brakes.every(id => !other.world.brakeState(id).locked));
}
// tierodBodies: four tie rod bodies of 6 kg in place of four distance constraints, for HMMWV_Full alone.
{
    const options = { tire: "tmeasy", position: [0, 0, 0.6] };
    const build = async extra => (await createShaftCoupledSystem(module, [0, 0, -9.81]))
        .addVehicleModel("HMMWV_Full", { ...options, ...extra }).state();
    const [plain, off, rods] = [await build({}), await build({ tierodBodies: false }), await build({ tierodBodies: true })];
    assert.deepEqual(off, plain);
    assert.ok(Math.abs(rods.mass - plain.mass - 24) < 1e-9);
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]), before = s.checkpoint();
    assert.throws(() => s.addVehicleModel("HMMWV_Reduced", { ...options, tierodBodies: true }), RangeError);
    assert.throws(() => s.addVehicleModel("HMMWV_Full", { ...options, tierodBodies: 1 }));
    assert.deepEqual(s.checkpoint(), before);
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
