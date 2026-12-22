// Accelerate a free HMMWV into a left turn, then coast in neutral under braking.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

export async function runTurn(install) {
    const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
    const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
    const { world, train } = system;
    world.setJointSolver("bb");

    // Both models start with spindle centers 440 mm above the road.
    const speed = 4.5;
    const car = install(system, speed);
    const full = car.pitman !== undefined;
    const { chassis, front, rear, wheels, brakes, power } = car;
    const { actuator } = full ? car.pitman : car.rack;
    const shafts = [...front.shafts, ...rear.shafts];
    const shocks = [...front.shocks, ...rear.shocks];
    const initialLengths = shocks.map(id => world.springState(id).length);
    const dt = 0.00025, degrees = 180 / Math.PI;
    const brakeStep = 2400, saveStep = 3600, endStep = 4000;

    function advance(scene, input) {
        scene.world.setSteering(actuator, input);
        scene.step(dt);
    }

    function spindleHeading(id) {
        // The spindle Y axis follows steering without spinning with the tire.
        const [x, y] = world.directionToWorld(id, [0, 1, 0]);
        return Math.atan2(-x, y) * degrees;
    }

    let replay, speedBeforeBraking;
    system.controlShaftPowertrain(power, 1, "auto");
    const measure = full ? "arm_deg" : "rack_mm";
    console.log(`time_s,x_m,y_m,z_m,speed_m_s,yaw_deg,steering_input,${measure},front_steer_deg,throttle,gear,brake,` +
        "fl_N,fr_N,rl_N,rr_N,fl_defl_mm,fr_defl_mm,rl_defl_mm,rr_defl_mm");
    const law = steeringLaw(-30 / degrees, dt);
    for (let i = 0; i <= endStep; i++) {
        const time = i * dt;
        // Smooth steering ramp from 25 to 175 ms, then hold 12% left lock.
        const fraction = Math.max(0, Math.min(1, (time - 0.025) / 0.15));
        const input = 0.06 * (1 - Math.cos(Math.PI * fraction));
        const braking = i > brakeStep;
        if (i === brakeStep + 1) {
            system.controlShaftPowertrain(power, 0, 0);
            for (const id of brakes) world.setBraking(id, 0.2);
        }
        if (i) {
            advance(system, input);
            law.step(input);
        }
        if (replay) advance(replay, input);
        if (i === saveStep) {
            const checkpoint = system.checkpoint();
            if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
            replay = await createShaftCoupledSystem(bytes);
            replay.restore(checkpoint);
        }

        const steering = world.steeringState(actuator);
        // The full model has a Pitman arm, the reduced one a rack that reaches its target in each step.
        const expected = full ? law.angle : -0.1 * (50 / degrees) * input;
        assert.ok(Math.abs(steering.displacement - expected) < (full ? 1e-9 : 1e-6));
        if (i % 20 !== 0) continue;
        if (replay) assert.deepEqual(replay.checkpoint(), system.checkpoint());

        const { position, velocity } = world.state(chassis);
        const magnitude = Math.hypot(...velocity);
        const [x, y] = world.directionToWorld(chassis, [1, 0, 0]);
        const yaw = Math.atan2(y, x) * degrees;
        const [left, right] = front.spindles.map(spindleHeading);
        const steer = (left + right) / 2 - yaw;
        const { gear } = train.transmissionState(power.transmission);
        assert.ok(braking ? gear === 0 : gear > 0);

        // Wheel order is front left, front right, rear left, rear right.
        // Positive shock deflection is compression relative to the initial pose.
        const loads = wheels.map((id, j) => {
            const { force, depth, omega } = world.wheelState(id);
            assert.ok(depth > 0 && depth < 0.1 && force[2] > 0 && force[2] < 30000);
            assert.ok(Math.abs(omega + train.state(shafts[j]).speed) < 1e-4);
            return force[2];
        });
        const travel = shocks.map((id, j) => 1000 * (initialLengths[j] - world.springState(id).length));
        assert.ok(travel.every(value => Math.abs(value) < 100));
        if (i === brakeStep) {
            speedBeforeBraking = magnitude;
            assert.ok(speedBeforeBraking > speed + 0.1);
        }
        if (i === endStep) {
            assert.ok(magnitude > 0 && magnitude < speedBeforeBraking - 0.5);
            assert.ok(position[0] > 4 && position[1] > 0.1 && yaw > 2 && steer > 2);
        }
        const row = [time, ...position, magnitude, yaw, input, steering.displacement * (full ? degrees : 1000),
            steer, braking ? 0 : 1, gear, braking ? 0.2 : 0, ...loads, ...travel];
        console.log(row.map(value => value.toFixed(10)).join(","));
    }
}
