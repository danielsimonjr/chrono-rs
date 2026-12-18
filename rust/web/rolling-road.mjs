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

// The HMMWV shaft convention is negative for forward travel.
const axles = Array.from({ length: 4 }, () => train.addShaft({ inertia: 0.4, speed: -spin }));
const line = system.addHmmwv4WD(chassis, axles);
const power = system.addShaftPowertrain(chassis, line.drive,
    await part("EngineShafts"), await part("AutomaticTransmissionShafts"));
const brakes = [];
const wheels = axles.map((shaft, i) => {
    const position = [i < 2 ? 1.6 : -1.6, i % 2 ? -0.8 : 0.8, height];
    const spindle = world.addBody({ mass: 11, position });
    world.setInertia(spindle, [0.4, 0.5, 0.4]);
    world.setVelocity(spindle, [speed, 0, 0]);
    world.setAngularVelocity(spindle, [0, spin, 0]);
    const hub = world.addRevolute(chassis, spindle, position, [0, 1, 0]);
    system.coupleRotation(shaft, spindle, [0, -1, 0]);
    brakes.push(world.addSimpleBrake(hub, pads));
    return world.addWheel(spindle, rim, tire);
});

// Only the front axle reaches a low-friction strip during braking.
world.addWheelPatch([5.2, 0, 0], 0.5, 3, 0.22);
system.controlShaftPowertrain(power, 1, "auto");
const dt = 0.0005, mass = 1670 + 4 * (11 + 18.8 + 37.6);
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
        assert.ok(Math.abs(state.omega + train.state(axles[j]).speed) < 1e-7);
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
