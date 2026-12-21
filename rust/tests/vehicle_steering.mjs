// Compare a swept HMMWV rack, both front wheel centers and signed loads with Chrono.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-steering.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const read = file => readFile(new URL("../../data/vehicle/hmmwv/" + file, import.meta.url), "utf8");
const [steering, front, rim] = await Promise.all([
    read("steering/HMMWV_RackPinion.json"),
    read("suspension/HMMWV_DoubleWishboneReducedFront.json"),
    read("wheel/HMMWV_Wheel.json"),
]);
const dt = 0.0005, inertia = JSON.parse(front).Axle.Inertia;
const system = await createShaftCoupledSystem(module);
const { world, train } = system;
world.setJointSolver("bb");
const base = world.addBody({ mass: 1200, fixed: true });
const rack = world.addSteering(base, steering, [-0.25, 0, 0.054]);
assert.throws(() => system.addReducedAxle(base, front, [0, 0, 0], [0, 0], rack.link, 1), RangeError);
const axle = system.addReducedAxle(base, front, [0, 0, 0], [0, 0], rack.link);
const wheels = axle.spindles.map(id => world.addWheel(id, rim));
const ties = axle.rods.map(rods => rods[4]);
assert.throws(() => world.distanceReaction(ties[0]), RangeError);
let row = 0;
for (let step = 1; step <= 320; step++) {
    const u = Math.sin(2 * Math.PI * step / 320);
    const input = 0.08 * u * u * u;
    world.setSteering(rack.actuator, input);
    const torques = step <= 160 ? [-30, -50] : [10, 20];
    const old = axle.shafts.map(id => train.state(id).speed);
    axle.shafts.forEach((id, side) => train.setTorque(id, torques[side]));
    system.step(dt);
    const speed = axle.shafts.map(id => train.state(id).speed);
    const reactions = axle.couplings.map(id => system.reaction(id));
    speed.forEach((v, i) => {
        const rate = inertia * (v - old[i]) / dt;
        assert.ok(Math.abs(rate - torques[i] - reactions[i]) < 1e-9);
    });
    if (step !== 1 && step % 8 !== 0) continue;
    const values = [step, world.time, input, world.steeringState(rack.actuator).displacement];
    wheels.forEach((wheel, i) => {
        const [x, y] = world.directionToWorld(axle.spindles[i], [0, 1, 0]);
        const shock = world.springState(axle.shocks[i]);
        // The C++ shaft multiplier has coefficient -1 in the shaft equation.
        values.push(...world.wheelState(wheel).position, Math.atan2(-x, y), shock.length,
            shock.force, world.distanceReaction(ties[i]), speed[i], -reactions[i]);
    });
    const expected = rows[row++];
    assert.equal(values.length, expected.length);
    values.forEach((v, i) => {
        const tolerance = i <= 2 ? 1e-14 : [9, 18].includes(i) ? 1e-4
            : [10, 19].includes(i) ? 1e-3 : [12, 21].includes(i) ? 1e-7 : 1e-9;
        assert.ok(Math.abs(v - expected[i]) < tolerance,
            `step ${step}, field ${i}: ${v} vs ${expected[i]}`);
    });
    if (step === 160) {
        system.restore(system.checkpoint());
        assert.throws(() => world.distanceReaction(ties[0]), RangeError);
    }
}
assert.equal(row, rows.length);
assert.throws(() => world.distanceReaction(rack.guide), RangeError);

for (const [mode, x, load, expected] of [
    ["rod", 1, -4, -4], ["min", 1, -4, -4], ["max", 1, 4, 4], ["max", 0, 4, 0],
]) {
    const scene = await createSystem(module);
    const a = scene.addBody({ fixed: true });
    const b = scene.addBody({ mass: 1, position: [x, 0, 0] });
    const joint = scene.addDistance(a, b, 1, mode);
    scene.applyForce(b, [load, 0, 0]);
    scene.step(dt);
    assert.ok(Math.abs(scene.distanceReaction(joint) - expected) < 1e-10);
}
