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
// Every body that each vehicle adds: variant, index, mass, 1 for the roll stabilizer of Duro_Vehicle, GetMass.
const bodies = (await readFile(new URL("models-vehicles-bodies.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const stabilizer = v => bodies.filter(b => b[0] === v && b[3] === 1).map(b => b[2]);
assert.deepEqual(stabilizer(0), [25, 25, 10, 10, 10, 10]);
assert.ok([1, 2, 3, 4].every(v => stabilizer(v).length === 0));
let worst = 0, count = 0;
// The installed mass against the sum of the bodies that the C++ vehicle adds in its subsystems.
function compare(name, r, mass, com, spindles) {
    const expected = bodies.filter(b => b[0] === r[0] && b[3] === 0).reduce((sum, b) => sum + b[2], 0);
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
for (const [variant, name] of [[0, "Duro_Vehicle"], [1, "U401_Vehicle"]]) {
    const r = rows[variant];
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addWheeledVehicle(models.json(name), parts, { position });
    assert.deepEqual(car.driven, [0, 1]);
    assert.deepEqual(r.slice(10, 12), [1, 1]);
    // GetWheelbase returns 2.3 m; the description holds the distance of the axles, the compiled one 2.3 m.
    assert.equal(r[7], 2.3);
    assert.equal(car.wheelbase, r[12] - r[18]);
    assert.equal(JSON.parse(models.compiledJson(name, true)).Wheelbase, r[7]);
    compare(name, r, sim.world.massProperties().mass, sim.world.state(car.chassis.body).position,
        where(sim.world, [car.front, car.rear]));
    // The compiled indexes [1, 1] drive the rear axle twice: refused, with the system unchanged.
    const compiled = models.compiledJson(name, true);
    assert.ok(compiled.includes("\"Suspension Indexes\":[1.0,1.0]"));
    assert.equal(models.compiledJson(name), models.json(name));
    const before = sim.checkpoint();
    assert.throws(() => sim.addWheeledVehicle(compiled, parts, { position }), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
}
assert.throws(() => models.compiledJson("Unknown_Vehicle", true), RangeError);
assert.throws(() => models.compiledJson("Duro_Vehicle", 1));
assert.equal(models.compiledJson("Kraz_tractor", true), models.json("Kraz_tractor"));
{
    const sim = await createShaftCoupledSystem(module);
    const tractor = sim.addMultiAxleVehicle(models.json("Kraz_tractor"), parts, { position });
    assert.deepEqual(tractor.driven, rows[2].slice(10, 12));
    assert.equal(tractor.wheelbase, rows[2][7]);
    assert.ok(tractor.outerWheels.slice(1).every(p => p !== null));
    compare("Kraz_tractor", rows[2], sim.world.massProperties().mass, sim.world.state(tractor.chassis.body).position,
        where(sim.world, tractor.axles));
    const bare = sim.world.massProperties().mass;
    const trailer = sim.addTrailer(tractor.chassis, models.json("Kraz_trailer"), parts);
    compare("Kraz_trailer", rows[3], sim.world.massProperties().mass - bare,
        sim.world.state(trailer.chassis.body).position, where(sim.world, trailer.axles.map(a => a.axle)));
}
{
    const r = rows[4];
    const sim = await createShaftCoupledSystem(module);
    const truck = sim.addWalkingBeamVehicle(models.json("MTV_Vehicle"), parts, { position });
    assert.deepEqual(truck.driven, r.slice(10, 12));
    assert.equal(truck.wheelbase, r[7]);
    compare("MTV_Vehicle", r, sim.world.massProperties().mass, sim.world.state(truck.chassis.body).position,
        where(sim.world, truck.axles));
}
console.log(`${count} values, largest error ${worst.toExponential(2)}`);
// models-vehicles-run.csv: the compiled Duro_Vehicle and U401_Vehicle stepped 200 times. Not replayed (the port has no
// ChWheeledVehicle step); both differentials of the compiled driveline drive the rear axle, the front spindles none.
const run = (await readFile(new URL("models-vehicles-run.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(run.length, 402);
for (const r of run) {
    assert.equal(r.length, 26);
    assert.deepEqual([r[20], r[21], r[16] - r[17], r[18] - r[19]], [0, 0, 0, 0]);
    assert.deepEqual([r[22], r[23]], [-r[18], -r[19]]);
}
