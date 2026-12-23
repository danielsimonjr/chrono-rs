// The wheeled vehicle classes of the Duro, U401, Kraz and MTV models through Wasm: the descriptions that
// createVehicleModels returns, whose Input File keys name the part classes, installed by addWheeledVehicle,
// addMultiAxleVehicle, addTrailer and addWalkingBeamVehicle with the part catalog of every class, against the same
// CSV as models_vehicles.rs. Generator: src/tests/rust/models-vehicles.sh.
// Tolerances, declared before the comparison: masses 1e-12 relative (sums of tens of bodies in another order),
// positions 1e-12 m. The installed mass is every body the port adds, against the bodies the C++ vehicle adds less the
// 90 kg roll stabilizer of Duro_Vehicle, which belongs to no subsystem and is not installed.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

// Steering limits: the turning radius [m] and the angle limit, degrees in the description and radians in the CSV
// (one rounding) [rad].
const MASS = 1e-12, POSITION = 1e-12, LIMIT = 1e-15;
const module = await readFile(process.argv[2]);
const models = await createVehicleModels(module);
const parts = Object.fromEntries(models.classes().map(({ name }) => [name, models.json(name)]));
const rows = (await readFile(new URL("models-vehicles.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 5);
rows.forEach((r, i) => { assert.equal(r.length, 30); assert.equal(r[0], i); });
let worst = 0, count = 0;
function compare(name, r, outside, mass, com, spindles) {
    const expected = r[3] - outside;
    const e = Math.abs(mass - expected) / expected;
    assert.ok(e <= MASS, `${name} mass ${mass} against ${expected}`);
    worst = Math.max(worst, e);
    count++;
    assert.equal(spindles.length, 2 * r[1], name);
    [com, ...spindles].forEach((p, k) => {
        const q = k === 0 ? r.slice(4, 7) : r.slice(12 + 3 * (k - 1), 15 + 3 * (k - 1));
        const d = Math.hypot(...p.map((x, j) => x - q[j]));
        assert.ok(d <= POSITION, `${name} position ${k}: ${p} against ${q}`);
        worst = Math.max(worst, d);
        count += 3;
    });
}
for (const [variant, name] of [[0, "Duro_Vehicle"], [1, "U401_Vehicle"], [2, "Kraz_tractor"], [4, "MTV_Vehicle"]]) {
    const d = JSON.parse(models.json(name)), r = rows[variant];
    const radius = Math.abs(d["Minimum Turning Radius"] - r[8]);
    const angle = Math.abs(d["Maximum Steering Angle (deg)"] * (Math.PI / 180) - r[9]);
    assert.ok(radius <= LIMIT && angle <= LIMIT, `${name} steering limits ${radius} ${angle}`);
    worst = Math.max(worst, radius, angle);
    count += 2;
}
const position = [0, 0, 0.5];
const where = (world, axles) => axles.flatMap(a => a.spindles.map(b => world.state(b).position));
assert.equal(rows[0][3] - rows[0][2], 90);
assert.equal(rows[1][3] - rows[1][2], 30);
for (const [variant, name, outside] of [[0, "Duro_Vehicle", 90], [1, "U401_Vehicle", 0]]) {
    const r = rows[variant];
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addWheeledVehicle(models.json(name), parts, { position });
    assert.deepEqual(car.driven, [0, 1]);
    assert.deepEqual(r.slice(10, 12), [1, 1]);
    assert.equal(car.wheelbase, r[7]);
    compare(name, r, outside, sim.world.massProperties().mass, sim.world.state(car.chassis.body).position,
        where(sim.world, [car.front, car.rear]));
    // The compiled indexes [1, 1] drive the rear axle twice: refused, with the system unchanged.
    const compiled = models.wheeledJson(name, true);
    assert.ok(compiled.includes("\"Suspension Indexes\":[1.0,1.0]"));
    assert.equal(models.wheeledJson(name), models.json(name));
    const before = sim.checkpoint();
    assert.throws(() => sim.addWheeledVehicle(compiled, parts, { position }), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
}
{
    const sim = await createShaftCoupledSystem(module);
    const tractor = sim.addMultiAxleVehicle(models.json("Kraz_tractor"), parts, { position });
    assert.deepEqual(tractor.driven, rows[2].slice(10, 12));
    assert.equal(tractor.wheelbase, rows[2][7]);
    assert.ok(tractor.outerWheels.slice(1).every(p => p !== null));
    compare("Kraz_tractor", rows[2], 0, sim.world.massProperties().mass, sim.world.state(tractor.chassis.body).position,
        where(sim.world, tractor.axles));
    const bare = sim.world.massProperties().mass;
    const trailer = sim.addTrailer(tractor.chassis, models.json("Kraz_trailer"), parts);
    compare("Kraz_trailer", rows[3], 0, sim.world.massProperties().mass - bare,
        sim.world.state(trailer.chassis.body).position, where(sim.world, trailer.axles.map(a => a.axle)));
}
{
    const r = rows[4];
    const sim = await createShaftCoupledSystem(module);
    const truck = sim.addWalkingBeamVehicle(models.json("MTV_Vehicle"), parts, { position });
    assert.deepEqual(truck.driven, r.slice(10, 12));
    assert.equal(truck.wheelbase, r[7]);
    compare("MTV_Vehicle", r, 0, sim.world.massProperties().mass, sim.world.state(truck.chassis.body).position,
        where(sim.world, truck.axles));
}
console.log(`${count} values, largest error ${worst.toExponential(2)}`);
