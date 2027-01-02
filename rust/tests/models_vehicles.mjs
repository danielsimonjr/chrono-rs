// The wheeled vehicle classes of the Duro, U401, Kraz and MTV models (variants 0 to 4), then CityBus_Vehicle,
// HMMWV_VehicleFull, HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle (variants 5 to 11, at the
// origin, with models-vehicles-wheels.csv) through Wasm: the descriptions that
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
assert.equal(rows.length, 12);
rows.slice(0, 5).forEach((r, i) => { assert.equal(r.length, 30); assert.equal(r[0], i); });
// Every body that each vehicle adds: variant, index, mass, 1 for the roll stabilizer of Duro_Vehicle, GetMass.
const bodies = (await readFile(new URL("models-vehicles-bodies.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const stabilizer = v => bodies.filter(b => b[0] === v && b[3] === 1).map(b => b[2]);
assert.deepEqual(stabilizer(0), [25, 25, 10, 10, 10, 10]);
assert.ok([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12].every(v => stabilizer(v).length === 0));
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
    // GetWheelbase returned 2.3 m before #1073; the description holds the distance of the axles, the compiled one 2.3 m.
    assert.equal(r[7], 2.3);
    assert.equal(car.wheelbase, r[12] - r[18]);
    assert.equal(JSON.parse(models.compiledJson(name, true)).Wheelbase, r[7]);
    compare(name, r, sim.world.massProperties().mass, sim.world.state(car.chassis.body).position,
        where(sim.world, [car.front, car.rear]));
    const compiled = models.compiledJson(name, true);
    assert.equal(models.compiledJson(name), models.json(name));
    const rear = sim.addWheeledVehicle(compiled, parts, { position });
    assert.deepEqual(rear.driven, [1, 1], name);
    assert.equal(rear.line.differentials.length, 3);
    for (const id of rear.line.differentials.slice(1))
        assert.deepEqual(sim.train.phasedPlanetaryState(id).shafts.slice(1), rear.rear.shafts, name);
    const before = sim.checkpoint();
    for (const indexes of [[1, 0], [0, 0], [1, 1.5], [1, -1], [2, 2], [1]]) {
        const bad = JSON.parse(compiled);
        bad.Driveline["Suspension Indexes"] = indexes;
        assert.throws(() => sim.addWheeledVehicle(JSON.stringify(bad), parts, { position }), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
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
// Variants 5 to 11: 1e-12 relative to max(1, |value|).
const wheels = (await readFile(new URL("models-vehicles-wheels.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const vehicles = rows.slice(5);
const variants = ["CityBus_Vehicle", "HMMWV_VehicleFull", "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
    "HMMWV_VehicleReduced", "mrole_VehicleReduced", "UAZBUS_Vehicle", "UAZBUS_Vehicle_Shafts"];
assert.equal(vehicles.length, variants.length);
const tolerance = 1e-12;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};

for (const [variant, mass, wheelbase, , , axleCount, ...rest] of vehicles) {
    const name = variants[variant - 5], parts = {};
    const manifest = models.compiledJson(name, true);
    const [link, compiled] = [rest.slice(0, 3), rest.slice(3, 5)];
    assert.equal(axleCount, 2);
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] });
    close(car.wheelbase, wheelbase, `${name} wheelbase`);
    close(world.massProperties().mass, mass, `${name} mass`);
    // The bodies of the C++ vehicle (models-vehicles-bodies.csv) sum to the same mass.
    const own = bodies.filter(b => b[0] === variant);
    assert.ok(own.length > 0, name);
    close(own.reduce((sum, b) => sum + b[2], 0), mass, `${name} bodies`);
    world.state(car.steering.link).position.forEach((x, k) => close(x, link[k], `${name} steering link ${k}`));
    const driven = [0, 1].map(i => car.driven[i] ?? -1);
    assert.deepEqual(driven, compiled, name);
    const spindles = [car.front.spindles, car.rear.spindles];
    let seen = 0;
    for (const [, axle, wheel, ...p] of wheels.filter(w => w[0] === variant)) {
        // A hub brake is a brake ID; a shaft brake is a clutch whose limit is its capacity.
        const brake = car.brakes[2 * axle + (wheel % 2)], shaft = typeof brake === "object";
        assert.equal(Number(shaft), p[6], `${name} brake kind ${axle} ${wheel}`);
        let capacity;
        if (shaft) {
            system.train.setClutchModulation(brake.clutch, 1);
            capacity = system.train.clutchState(brake.clutch).limits[1];
        } else {
            world.setBraking(brake, 1);
            capacity = world.brakeState(brake).capacity;
        }
        close(capacity, p[7], `${name} brake ${axle} ${wheel}`);
        const side = wheel % 2;
        const id = wheel < 2 ? car.wheels[2 * axle + side] : car.outerWheels[axle][side];
        world.state(spindles[axle][side]).position.forEach((x, k) => close(x, p[k], `${name} spindle ${axle} ${wheel} ${k}`));
        world.wheelState(id).position.forEach((x, k) => close(x, p[3 + k], `${name} wheel ${axle} ${wheel} ${k}`));
        seen++;
    }
    assert.equal(seen, name.startsWith("CityBus") ? 6 : 4);
}
// The rear brakes of UAZBUS_Vehicle: the rear classes (1500 N.m) by default, the front classes
// (1600 N.m) that UAZBUS_Vehicle.cpp builds with compiledQuirks.
for (const [quirks, rear] of [[false, 1500], [true, 1600]]) {
    const manifest = models.compiledJson("UAZBUS_Vehicle", quirks), parts = {};
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] });
    const capacity = car.brakes.map(id => {
        system.world.setBraking(id, 1);
        return system.world.brakeState(id).capacity;
    });
    assert.deepEqual(capacity, [1600, 1600, rear, rear]);
}
assert.equal(models.compiledJson("CityBus_Vehicle", true), models.json("CityBus_Vehicle"));
// mrole_VehicleReduced: GetWheelbase gives 4.225 m (compiled), the axles are 3.378 m apart (default).
{
    const manifest = models.json("mrole_VehicleReduced"), parts = {};
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] });
    close(car.wheelbase, (66.59 + 66.4) * 0.0254, "mrole_VehicleReduced axle distance");
    assert.equal(JSON.parse(models.compiledJson("mrole_VehicleReduced", true)).Wheelbase, 4.225);
}
assert.throws(() => models.compiledJson("UAZBUS_Vehicle", 1));
// A catalog without one of the named parts is rejected.
{
    const manifest = models.json("UAZBUS_Vehicle"), parts = {};
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    delete parts.UAZBUS_RotaryArm;
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    assert.throws(() => system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] }));
}
console.log(`${count} values, largest error ${worst.toExponential(2)}`);

// A default smoke replay and the matched 4096-sweep control. The left and
// right spindle torques use the first matching differential, as in
// ChShaftsDriveline4WD::GetSpindleTorque. Both locking clutches are open.
const limits = (await readFile(new URL("support/models-vehicles-run.tsv", import.meta.url), "utf8"))
    .trim().split("\n").slice(1).map(line => line.split(/\s+/));
assert.equal(limits.length, 25);
for (const [sweeps, file] of [[150, "models-vehicles-run.csv"], [4096, "models-vehicles-run-converged.csv"]]) {
    const table = (await readFile(new URL(file, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(table.length, 402);
    for (const [variant, name, omittedMass] of [[0, "Duro", 90], [1, "U401", 30]]) {
        const sim = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        const { world, train } = sim;
        world.setJointSolver("chrono-bb");
        world.setBbContactSettings({ maxIterations: sweeps });
        world.setMaxPenetrationRecoverySpeed(0.6);
        world.resetWheelTerrain(0, Math.fround(0.9));
        const options = { tire: "tmeasy", position: [0, 0, 0.5], compiledQuirks: true, brake: "shafts" };
        if (variant === 0) Object.assign(options, { engine: "shafts", transmission: "automaticShafts" });
        const car = sim.addVehicleModel(name, options);
        world.setCompiledQuirks({ revoluteSphericalJacobian: true });
        const peak = Array(25).fill(0), at = peak.slice();
        // The two shaft differentials follow the central planetary and locking clutches.
        const boxes = [2, 4].map(link => train.phasedPlanetaryState(link).shafts);
        for (const shafts of boxes) assert.deepEqual(shafts.slice(1), [2, 3], name + " rear shafts");
        for (let i = 0; i <= 200; ++i) {
            const s = car.state();
            const carriers = boxes.map(([id]) => train.state(id).speed);
            const reactions = [2, 4].map(link => i ? train.planetaryTorques(link) : [0, 0, 0]);
            const spindle = [0, 1].flatMap(axle => {
                const k = boxes.findIndex(shafts => shafts[1] === 2 * axle);
                return k < 0 ? [0, 0] : reactions[k].slice(1).map(t => -t);
            });
            const actual = [i, i*1e-3, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.driveshaftSpeed,
                ...carriers, ...reactions.map(t => t[1]), ...spindle, s.engineSpeed, s.mass - omittedMass];
            const expected = table[201 * variant + i];
            assert.equal(expected.length, 26);
            assert.deepEqual(expected.slice(0, 2), [variant, i]);
            for (const r of [expected.slice(1), actual]) {
                assert.deepEqual([r[19], r[20], r[15] - r[16], r[17] - r[18]], [0, 0, 0, 0]);
                assert.ok(r[21] === -r[17] && r[22] === -r[18]);
            }
            for (const [k, [quantity, smoke, converged]] of limits.entries()) {
                const delta = Math.abs(actual[k] - expected[k + 1]);
                const limit = Number(sweeps === 150 ? smoke : converged);
                assert.ok(delta <= limit, `${name} ${sweeps} sweeps step ${i} ${quantity} error ${delta} exceeds ${limit}`);
                if (delta > peak[k]) [peak[k], at[k]] = [delta, i];
            }
            if (i === 200) break;
            car.synchronize({ throttle: i >= 50 ? 1 : 0, steering: i >= 120 ? 0.5 : 0 });
            car.advance(1e-3);
        }
        console.log(name, sweeps, peak.map((v, j) => v.toExponential(3) + "@" + at[j]).join(" "));
    }
}
