// The spindle, steering, brake locking and collision queries of the synced HMMWV through Wasm, against the compiled
// vehicle table of rust/tests/wheeled_queries.rs (wheeled-queries.csv). The compiled plane row with lagged tire forces reduces
// peak Wasm spindle position error from 1.38 mm to 0.000175 mm. See wheeled-jacobian.md.
// Usage: node wheeled_queries.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [[3, 1.17e-06], [3, 6.38e-07], [1, 3.64e-06], [3, 0.000244], [3, 0.00184], [1, 0.000395], [1, 3.99e-07]];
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
const rows = (await readFile(new URL("wheeled-queries.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setCompiledQuirks({ revoluteSphericalJacobian: true });
world.setBbContactSettings({ maxIterations: 2000 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5], speed: 5 });
for (const wheel of car.wheels) {
    world.fitTMeasy(wheel, tire);
    world.setTireForceLag(wheel, true);
}
assert.ok(Math.abs(car.wheelbase() - rows[0][1]) < 1e-12);
// Rejected calls change nothing.
for (const f of [() => car.spindle(2, "left"), () => car.spindle(0, "middle"), () => car.enableBrakeLocking(1),
    () => car.setCollide("roof", true), () => car.setCollide("chassis", 1)]) assert.throws(f, RangeError);
assert.equal(world.brakeState(car.brakes[0]).locked, false);
car.enableBrakeLocking(true);
// Contact switches of bodies without contact shapes do not change the motion.
for (const parts of ["chassis", "chassisVehicle", "wheels"]) {
    car.setCollide(parts, false);
    car.setCollide(parts, true);
}

// The Y axis of a rotation and the vector part of a * conjugate(b).
const axisY = ([w, x, y, z]) => [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
const turn = ([aw, ax, ay, az], [w, x, y, z]) => [aw * w + ax * x + ay * y + az * z,
    -aw * x + ax * w - ay * z + az * y, -aw * y + ax * z + ay * w - az * x, -aw * z - ax * y + ay * x + az * w];
const worst = TOLERANCE.map(() => 0);
let row = 1;
for (let i = 0; i <= 340; ++i) {
    const t = i * 1e-3;
    if (i % 10 === 0) {
        const c = rows[row++];
        assert.equal(c[0], i);
        assert.ok(Math.abs(system.time - c[1]) < 1e-12);
        for (let k = 0; k < 4; ++k) {
            const want = c.slice(6 + 15 * k, 21 + 15 * k);
            const s = car.spindle(k >> 1, k % 2 ? "right" : "left");
            const axis = axisY(s.rotation);
            const [w, ...v] = turn(s.rotation, want.slice(3, 7));
            const spin = 2 * Math.atan((v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2]) / w);
            const found = [...s.position, ...axis, spin, ...s.velocity, ...s.angularVelocity, s.omega, s.steeringAngle];
            const expected = [...want.slice(0, 3), ...axisY(want.slice(3, 7)), 0, ...want.slice(7)];
            let at = 0;
            TOLERANCE.forEach(([size, limit], group) => {
                for (const end = at + size; at < end; ++at) {
                    const error = Math.abs(found[at] - expected[at]);
                    worst[group] = Math.max(worst[group], error);
                    assert.ok(error <= limit, `step ${i} wheel ${k} column ${at}: ${error}`);
                }
            });
        }
    }
    const braking = t > 0.0995 && t < 0.1795 ? 1 : 0;
    car.synchronize({ steering: Math.min(5 * t, 0.5), braking });
    assert.equal(world.brakeState(car.brakes[3]).locked, braking === 1);
    car.advance(1e-3);
}
// A fixed chassis keeps its pose in a step, and the mass does not change.
const { mass, position } = car.state();
assert.ok(car.powertrain && mass > 2000);
world.setFixed(car.chassis, true);
car.synchronize();
car.advance(1e-3);
assert.deepEqual([car.state().mass, car.state().position], [mass, position]);
console.log(`Wheeled vehicle queries: largest errors ${worst.map(x => x.toExponential(2)).join(", ")}`);
