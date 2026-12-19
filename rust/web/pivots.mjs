// Check two HMMWV front suspensions at 10 and 5 microseconds per step.
// Both have rigid tie rods. One has compliant arm pivots, the other a shock map.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const part = name => readFile(new URL(`HMMWV_${name}.json`, import.meta.url), "utf8");
const rack = await part("RackPinion");

async function run(json, steps) {
    const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const steering = world.addSteering(chassis, rack, [-0.25, 0, 0.054]);
    const axle = system.addDoubleWishbone(chassis, json, [0, 0, 0], [0, 0], steering.link);
    assert.equal(axle.links.length, 2);
    const pivot = axle.bushings[0][0];
    const dt = 0.02 / steps;
    const samples = [];
    for (let i = 0; i <= steps; i++) {
        if (i) {
            world.setSteering(steering.actuator, 0.01 * (1 - Math.cos(Math.PI * i / steps)));
            system.step(dt);
        }
        if (i % (steps / 100)) continue;
        const state = world.steeringState(steering.actuator);
        assert.ok(Math.abs(state.displacement - state.target) < 1e-8);
        const shock = world.springState(axle.shocks[0]);
        const spindle = world.state(axle.spindles[0]).position;
        const deflection = pivot === null ? 0
            : Math.hypot(...world.bushingState(pivot).displacement.slice(0, 3));
        samples.push({ t: i * dt, spindle, shock, deflection });
    }
    return samples;
}

console.log("variant,time_s,left_z_m,shock_length_m,shock_force_N,pivot_shift_m,spindle_difference_m");
for (const name of ["bushings", "mapShock"]) {
    const json = await part("DoubleWishboneFront_" + name);
    const coarse = await run(json, 2000);
    const fine = await run(json, 4000);
    if (name === "bushings") assert.ok(fine.some(sample => sample.deflection > 1e-6));
    for (const [i, { t, spindle, shock, deflection }] of fine.entries()) {
        const difference = Math.hypot(...spindle.map((v, j) => v - coarse[i].spindle[j]));
        assert.ok(difference < 0.0001 && deflection < 0.001);
        assert.ok(Number.isFinite(shock.force));
        const row = [t, spindle[2], shock.length, shock.force, deflection, difference];
        console.log([name, ...row.map(v => v.toFixed(10))].join(","));
    }
}
