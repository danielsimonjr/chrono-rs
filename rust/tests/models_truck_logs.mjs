// The truck vehicle classes through Wasm against the same tables as models_truck_logs.rs (generator
// src/tests/rust/models-truck-logs.sh): addTruckVehicle with the descriptions of trucks-vehicles.tsv
// (models-truck-placement.csv), the spring and shock getters (models-truck-queries.csv), debugLog
// (models-truck-violations.csv) and truckHardpoints (models-truck-hardpoints.csv).
// Tolerances, declared before the comparison: as models_truck_logs.rs, and 5e-5 m for the rack actuator, which
// the port measures along the chassis axis and Chrono between two points 2 m apart (ChRackPinion.cpp:82-94;
// the native test compares the distance of those points).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const LENGTH = 4e-15, MASS = 2e-15, FORCE = 1e-9, VIOLATION = 2e-14, AXIS = 5e-5;
const module = await readFile(process.argv[2]);
const rows = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(","));
const largest = { length: 0, force: 0, violation: 0, axis: 0, hardpoint: 0 };
const near = (kind, actual, expected, bound, label) => {
    const e = Math.abs(actual - expected);
    assert.ok(e <= bound, `${label}: ${actual} against ${expected}`);
    largest[kind] = Math.max(largest[kind], e);
};
const norm = v => Math.sqrt(v.reduce((sum, x) => sum + x * x, 0));
const qmul = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const chassis = car => [car.chassis, car.rearChassis ?? car.trailerChassis].filter(id => id !== null);

const placement = await rows("models-truck-placement.csv");
assert.equal(placement.length, 7);
for (const [name, ...text] of placement) {
    const c = text.map(Number);
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addTruckVehicle(name, { position: [1, 2, 0.5], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)],
        speed: 3, spin: [1, 2, 3, 4] });
    const place = id => sim.world.state(id).position;
    near("length", sim.world.massProperties().mass / c[1], 1, MASS, `${name} mass`);
    assert.equal(chassis(car).length, c[9] === 0 ? 1 : 2);
    chassis(car).forEach((id, i) => place(id).forEach((x, k) => near("length", x, c[(i ? 9 : 3) + k], LENGTH, name)));
    assert.equal(c.length, 13 + 8 * c[12]);
    for (let axle = 0; axle < c[12]; axle++) {
        const { spindles, shafts } = car.axle(axle);
        for (const side of [0, 1]) {
            const w = c.slice(13 + 8 * axle + 4 * side), label = `${name} axle ${axle} side ${side}`;
            place(spindles[side]).forEach((x, k) => near("length", x, w[k], LENGTH, label));
            near("length", sim.train.state(shafts[side]).speed, w[3], LENGTH, label);
        }
    }
    assert.throws(() => car.axle(c[12]), RangeError);
    assert.throws(() => car.axle(2 ** 32), RangeError);
}

// `place` of the generator: every chassis body rolled 0.02 rad about the world X axis at 0.3 rad/s.
const placed = async name => {
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addTruckVehicle(name, { position: [0, 0, 0.5] });
    for (const id of chassis(car)) {
        const q = sim.world.state(id).orientation;
        sim.world.setOrientation(id, qmul([Math.cos(0.01), Math.sin(0.01), 0, 0], q));
        sim.world.setAngularVelocity(id, [0.3, 0, 0]);
    }
    return { sim, car };
};
// `displace` of the generator, by the position and mass of each body.
const displace = (world, first, bodies) => {
    for (let id = first; id < bodies; id++) {
        const { position: p, orientation: q } = world.state(id);
        world.setVelocity(id, [1, 0, 0]);
        const a = 37 * p[0] + 11 * p[1] + 5 * p[2] + world.linearMomentum(id)[0];
        const w = [Math.cos(a), Math.cos(2 * a + 1), Math.cos(3 * a + 2)].map(x => 1e-2 * x), angle = norm(w);
        world.setPosition(id, [Math.sin(a), Math.sin(2 * a + 1), Math.sin(3 * a + 2)].map((x, k) => p[k] + 1e-3 * x));
        world.setOrientation(id, qmul([Math.cos(angle / 2), ...w.map(x => x / angle * Math.sin(angle / 2))], q));
    }
};
const bodyCount = world => {
    for (let id = 0; ; id++) try { world.state(id); } catch { return id; }
};

const queries = await rows("models-truck-queries.csv"), violations = await rows("models-truck-violations.csv");
const names = [...new Set(queries.map(r => r[0]))];
assert.equal(names.length, 8);
const count = { queries: 0, violations: 0, hardpoints: 0 };
for (const name of names) {
    const { sim, car } = await placed(name);
    const mine = queries.filter(r => r[0] === name);
    const log = car.debugLog({ constraints: false });
    assert.deepEqual(log.constraints, []);
    assert.equal(mine.length, 2 * log.springs.length);
    assert.equal(mine.length, 2 * log.shocks.length);
    for (const [, axle, side, ...text] of mine) {
        const c = text.map(Number), spring = log.springs[axle][side], shock = log.shocks[axle][side];
        [[spring.length, 0], [spring.deformation, 1], [shock.length, 3], [shock.velocity, 4]]
            .forEach(([x, k]) => near("length", x, c[k], LENGTH, `${name} ${axle} ${side}`));
        [[spring.force, 2], [shock.force, 5]].forEach(([x, k]) => near("force", x, c[k], FORCE, `${name} ${axle} ${side}`));
        // The getters give what debugLog prints.
        assert.deepEqual(car.suspension(Number(axle), Number(side)), {
            springLength: spring.length, springDeformation: spring.deformation, springForce: spring.force,
            shockLength: shock.length, shockVelocity: shock.velocity, shockForce: shock.force,
        });
        count.queries++;
    }
    displace(sim.world, car.chassis, bodyCount(sim.world));
    const { springs, shocks, constraints } = car.debugLog({ springs: false, shocks: false });
    assert.deepEqual([springs, shocks], [[], []]);
    for (const [, index, side, label, ...text] of violations.filter(r => r[0] === name)) {
        const c = text.map(Number);
        const block = constraints.find(b => b.index === Number(index) && (b.side ?? 2) === Number(side));
        const joint = block.joints.find(j => j.name === label), kind = label.split(" ").at(-1);
        assert.ok(joint, `${name}: ${label}`);
        const [position, rotation] = {
            revolute: () => [norm(c.slice(0, 3)), norm(c.slice(3))],
            spherical: () => [norm(c), 0],
            universal: () => [norm(c.slice(0, 3)), Math.abs(c[3] ?? 0)],
            distance: () => [Math.abs(c[0]), 0],
            Actuator: () => [Math.abs(c[0]), 0],
            Prismatic: () => [norm(c.slice(0, 2)), norm(c.slice(2))],
            // Three of the four rows of the guide: e1 bounds the rotation from below.
            prismatic: () => [norm(c.slice(0, 2)), null],
        }[kind]();
        assert.ok(position > 1e-6);
        if (kind === "Actuator") near("axis", joint.position, position, AXIS, `${name} ${label}`);
        else near("violation", joint.position, position, VIOLATION, `${name} ${label}`);
        if (rotation === null) assert.ok(joint.rotation >= Math.abs(c[2]) - VIOLATION);
        else near("violation", joint.rotation, rotation, VIOLATION, `${name} ${label}`);
        count.violations++;
    }
    for (const bad of [{ springs: 1 }, { shocks: null }, { constraints: "yes" }])
        assert.throws(() => car.debugLog(bad), RangeError);
}

// The cylinders of Duro_Vehicle::AddVisualizationLink.
{
    const sim = await createShaftCoupledSystem(module);
    const pose = { position: [1, 2, 0.5], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)] };
    const { stabilizer } = sim.addTruckVehicle("Duro_Vehicle", pose);
    const links = stabilizer.links(), expected = await rows("models-truck-links.csv");
    assert.equal(links.length, expected.length);
    expected.map(r => r.map(Number)).forEach((c, i) => {
        assert.equal(links[i].body, stabilizer.bodies[c[0]]);
        links[i].ends.flat().forEach((x, k) => near("length", x, c[1 + k], LENGTH, `link ${i}`));
        assert.deepEqual([links[i].radius, ...links[i].color], c.slice(7));
    });
}

const models = await createVehicleModels(module);
const hardpoints = await rows("models-truck-hardpoints.csv");
for (const name of names) {
    const mine = hardpoints.filter(r => r[0] === name);
    const flat = axles => axles.flatMap(a => Object.entries(a.points).map(([label, p]) => [a.axle, label, p]));
    const compiled = flat(models.truckHardpoints(name, { compiledQuirks: true }));
    assert.equal(compiled.length, mine.length);
    mine.forEach(([, axle, label, ...p], i) => {
        assert.deepEqual(compiled[i].slice(0, 2), [Number(axle), label]);
        p.forEach((x, k) => near("hardpoint", compiled[i][2][k], Number(x), LENGTH, `${name} ${label}`));
        count.hardpoints++;
    });
    const documented = flat(models.truckHardpoints(name));
    assert.deepEqual(documented.map(r => r[2]), compiled.map(r => r[2]));
    // The toe-bar templates print the point KNUCKLE_CM under the name SPINDLE.
    const toeBar = !name.startsWith("mrole");
    const at = list => list.find(r => r[1] === "SPINDLE")[2];
    assert.equal(JSON.stringify(at(documented)) !== JSON.stringify(at(compiled)), toeBar);
}
assert.deepEqual(count, { queries: 40, violations: 130, hardpoints: 181 });
for (const name of ["Kraz", "Duro", "", "x".repeat(65), 1])
    assert.throws(() => models.truckHardpoints(name), RangeError);
assert.throws(() => models.truckHardpoints("Duro_Vehicle", { compiledQuirks: 1 }), RangeError);

// Refused adds leave the world as it was; a truck of another world is refused.
{
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addTruckVehicle("mrole_VehicleFull", { position: [0, 0, 0.5] });
    const before = [sim.world.massProperties().mass, bodyCount(sim.world), JSON.stringify(car.debugLog())];
    for (const [name, options] of [["mrole", {}], ["LMTV_Vehicle", { position: [NaN, 0, 0] }],
        ["LMTV_Vehicle", { speed: Infinity }], ["UAZBUS_SAEVehicle", { spin: [0, 0, 0, NaN] }], ["MTV_Vehicle", { spin: [0] }]])
        assert.throws(() => sim.addTruckVehicle(name, options), RangeError);
    assert.deepEqual([sim.world.massProperties().mass, bodyCount(sim.world), JSON.stringify(car.debugLog())], before);
}
console.log(`models truck logs: ${JSON.stringify(count)}, largest errors ${JSON.stringify(largest)}`);
