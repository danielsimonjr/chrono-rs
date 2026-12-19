// Straight-line test rig. A prismatic guide carries the vertical imbalance
// and holds all four spindles at the same height, with no longitudinal force.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const part = name => readFile(new URL(`HMMWV_${name}.json`, import.meta.url), "utf8");
const rim = await part("Wheel"), tire = await part("FialaTire"), pads = await part("BrakeSimple_Front");
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world, train } = system;
const ground = world.addBody({ fixed: true });
const speed = 4.5, height = 0.45, spin = speed / height;
const chassis = world.addBody({ mass: 1670, position: [0, 0, height] });
world.setInertia(chassis, [600, 2000, 2500]);
world.setVelocity(chassis, [speed, 0, 0]);
world.addPrismatic(ground, chassis, [0, 0, height], [1, 0, 0]);

// Both generic rigid axles use 0.4 kg·m² shafts. Each shaft follows
// spindle-local −Y, so its initial speed is negative for forward travel.
const suspension = await readFile(new URL("RigidSuspension.json", import.meta.url), "utf8");
const axles = [1.6, -1.6].map(x => system.addRigidAxle(chassis, suspension, [x, 0, 0], [spin, spin]));
const shafts = axles.flatMap(axle => axle.shafts);
const line = system.addHmmwv4WD(chassis, shafts);
const power = system.addShaftPowertrain(chassis, line.drive,
    await part("EngineShafts"), await part("AutomaticTransmissionShafts"));
const brakes = axles.flatMap(axle => axle.hubs.map(hub => world.addSimpleBrake(hub, pads)));
const wheels = axles.flatMap(axle => axle.spindles.map(spindle => world.addWheel(spindle, rim, tire)));

// Only the front axle reaches a low-friction strip during braking.
world.addWheelPatch([5.2, 0, 0], 0.5, 3, 0.22);
system.controlShaftPowertrain(power, 1, "auto");
const dt = 0.0005, mass = 1670 + 4 * (1.103 + 18.8 + 37.6);
let replay, crossedStrip = false;
console.log("time_s,distance_m,speed_m_s,gear,braking,driveshaft_rad_s,front_left_rad_s,front_mu,total_fx_N,total_fz_N");
for (let i = 0; i <= 1800; i++) {
    const { position, velocity: [vx] } = world.state(chassis);
    if (i === 1200) {
        assert.ok(vx > speed + 0.3);
        system.controlShaftPowertrain(power, 0, 0);
        for (const brake of brakes) world.setBraking(brake, 0.22);
    }
    const states = wheels.map(id => world.wheelState(id));
    const fx = states.reduce((sum, state) => sum + state.force[0], 0);
    const fz = states.reduce((sum, state) => sum + state.force[2], 0);
    for (const [j, state] of states.entries()) {
        assert.ok(Math.abs(state.force[2] - 3477) < 1e-5);
        assert.ok(Math.abs(state.omega + train.state(shafts[j]).speed) < 1e-7);
    }
    const [x, y] = states[0].position;
    const { friction } = world.wheelTerrain(x, y);
    if (friction < 0.3 && x > 5.1) {
        crossedStrip = true;
        assert.ok(Math.abs(states[0].force[0]) < Math.abs(states[2].force[0]));
    }
    if (i === 1450) {
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(system.checkpoint());
    }
    if (i % 10 === 0) {
        if (replay) assert.deepEqual(replay.checkpoint(), system.checkpoint());
        const { gear } = train.transmissionState(power.transmission);
        console.log([i * dt, position[0], vx, gear, i >= 1200 ? 0.22 : 0, train.state(line.drive).speed,
            states[0].omega, friction, fx, fz].map(value => value.toFixed(9)).join(","));
    }
    if (i === 1800) {
        assert.ok(crossedStrip && vx < speed - 0.4 && fx < -6000);
        break;
    }
    system.step(dt);
    if (replay) replay.step(dt);
    // All joints, brakes and shaft couplings are internal to the moving rig.
    assert.ok(Math.abs(world.state(chassis).velocity[0] - vx - dt * fx / mass) < 1e-9);
}
