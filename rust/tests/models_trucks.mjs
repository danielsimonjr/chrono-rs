// The truck vehicle classes through Wasm against the same tables as models_trucks.rs (generator
// src/tests/rust/models-trucks.sh): the roll stabilizer bodies of Duro_Vehicle::Initialize
// (models-trucks-stabilizer.csv, the vehicle at (1, 2, 0.5) turned 0.3 rad about Z) and the spring and shock
// getters of Duro_Vehicle and U401_Vehicle after Initialize (models-trucks-springs.csv).
// Tolerances, declared before the comparison: positions 1e-12 m, rotations 1e-15, masses exact, spring and shock
// lengths 1e-12 m and speeds 1e-12 m/s, forces 1e-9 N (about 1e4 N from a stiffness or a curve).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const POSITION = 1e-12, ROTATION = 1e-15, LENGTH = 1e-12, FORCE = 1e-9;
const module = await readFile(process.argv[2]);
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let worst = 0;

const stabilizer = await table("models-trucks-stabilizer.csv");
{
    const sim = await createShaftCoupledSystem(module);
    const half = 0.15;
    const car = sim.addTruckVehicle("Duro_Vehicle",
        { position: [1, 2, 0.5], rotation: [Math.cos(half), 0, 0, Math.sin(half)] });
    assert.equal(car.stabilizer.bodies.length, 6);
    assert.equal(car.stabilizer.joints.length, 10);
    const rows = stabilizer.filter(r => r[0] === 0);
    assert.equal(rows.length, 6);
    for (const r of rows) {
        const s = sim.world.state(car.stabilizer.bodies[r[1]]);
        const e = Math.hypot(...s.position.map((x, j) => x - r[3 + j]));
        assert.ok(e <= POSITION, `body ${r[1]} position ${e}`);
        const q = Math.max(...s.orientation.map((x, j) => Math.abs(x - r[6 + j])));
        assert.ok(q <= ROTATION, `body ${r[1]} rotation ${q}`);
        worst = Math.max(worst, e, q);
    }
    assert.equal(sim.world.massProperties().mass > 0, true);
}

const springs = await table("models-trucks-springs.csv");
assert.equal(springs.length, 8);
for (const [variant, model] of [[0, "Duro_Vehicle"], [1, "U401_Vehicle"]]) {
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addTruckVehicle(model, { position: [0, 0, 0.5] });
    assert.equal(car.stabilizer === null, variant === 1);
    for (const r of springs.filter(r => r[0] === variant)) {
        const q = car.suspension(r[1], r[2]);
        const port = [q.springLength, q.springDeformation, q.springForce, q.shockLength, q.shockVelocity, q.shockForce];
        port.forEach((x, k) => {
            const e = Math.abs(x - r[3 + k]);
            assert.ok(e <= (k === 2 || k === 5 ? FORCE : LENGTH), `${model} ${r[1]} ${r[2]} column ${k}: ${x} ${r[3 + k]}`);
            worst = Math.max(worst, e);
        });
    }
    // An axle or side out of range, and an unknown model, are refused.
    assert.throws(() => car.suspension(2, 0), RangeError);
    assert.throws(() => car.suspension(0, 2), RangeError);
    assert.throws(() => car.suspension(-1, 0), RangeError);
    const bodies = sim.world.massProperties().mass;
    assert.throws(() => sim.addTruckVehicle("Kraz_tractor"), RangeError);
    assert.throws(() => sim.addTruckVehicle(model, { position: [0, 0, NaN] }), RangeError);
    assert.equal(sim.world.massProperties().mass, bodies);
}
console.log(`models-trucks: stabilizer and 8 suspension rows through Wasm, largest error ${worst.toExponential(2)}`);
