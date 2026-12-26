// The truck vehicle classes through Wasm against the same tables as models_trucks.rs (generator
// src/tests/rust/models-trucks.sh): the roll stabilizer bodies of Duro_Vehicle::Initialize
// (models-trucks-stabilizer.csv, the vehicle at (1, 2, 0.5) turned 0.3 rad about Z) and the spring and shock
// getters of Duro_Vehicle, U401_Vehicle, Kraz_tractor with Kraz_trailer and MTV_Vehicle after Initialize and a
// roll of every chassis body (models-trucks-springs.csv).
// Tolerances, declared before the comparison: positions 1e-12 m, rotations 1e-15, masses exact, spring and shock
// lengths 1e-12 m and speeds 1e-12 m/s, forces 1e-9 N (about 1e4 N from a stiffness or a curve).
// The mrole double wishbones (models-trucks-wishbones.csv, models-trucks-wishbones-forces.csv, generator
// models-wishbones.sh trucks): installed positions, masses and element lengths, and the forces of the spring and
// shock laws through addTsda, 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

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

// `disturb` of models-trucks.sh: a roll of 0.02 rad about the world X axis through the center of mass, multiplied
// from the left on the principal axes of the body, and a roll rate of 0.3 rad/s, so that the sides differ.
const disturb = (world, id) => {
    const [w, x, y, z] = world.state(id).orientation, c = Math.cos(0.01), s = Math.sin(0.01);
    world.setOrientation(id, [c * w - s * x, c * x + s * w, c * y - s * z, c * z + s * y]);
    world.setAngularVelocity(id, [0.3, 0, 0]);
};
const springs = await table("models-trucks-springs.csv");
assert.equal(springs.length, 26);
// Model, the table variants it holds with the axle offset of each, its axle count.
for (const [model, variants, axles] of [["Duro_Vehicle", [[0, 0]], 2], ["U401_Vehicle", [[1, 0]], 2],
    ["Kraz", [[2, 0], [3, 3]], 6], ["MTV_Vehicle", [[4, 0]], 3]]) {
    const sim = await createShaftCoupledSystem(module);
    const car = sim.addTruckVehicle(model, { position: [0, 0, 0.5] });
    for (const id of [car.chassis, car.trailerChassis, car.rearChassis]) if (id !== null) disturb(sim.world, id);
    assert.equal(car.stabilizer === null, model !== "Duro_Vehicle");
    assert.equal(car.trailerChassis === null, model !== "Kraz");
    assert.equal(car.rearChassis === null, model !== "MTV_Vehicle");
    let seen = 0;
    for (const [variant, offset] of variants)
        for (const r of springs.filter(r => r[0] === variant)) {
            const q = car.suspension(r[1] + offset, r[2]);
            const port = [q.springLength, q.springDeformation, q.springForce, q.shockLength, q.shockVelocity, q.shockForce];
            port.forEach((x, k) => {
                const e = Math.abs(x - r[3 + k]);
                assert.ok(e <= (k === 2 || k === 5 ? FORCE : LENGTH), `${model} ${r[1]} ${r[2]} column ${k}: ${x} ${r[3 + k]}`);
                worst = Math.max(worst, e);
            });
            seen++;
        }
    assert.equal(seen, 2 * axles);
    // An axle or side out of range, and an unknown model, are refused.
    assert.throws(() => car.suspension(axles, 0), RangeError);
    assert.throws(() => car.suspension(0, 2), RangeError);
    assert.throws(() => car.suspension(-1, 0), RangeError);
    const bodies = sim.world.massProperties().mass;
    assert.throws(() => sim.addTruckVehicle("Kraz_trailer"), RangeError);
    assert.throws(() => sim.addTruckVehicle(model, { position: [0, 0, NaN] }), RangeError);
    assert.equal(sim.world.massProperties().mass, bodies);
}

// Two trucks in one world: each handle reads the axles of its own vehicle, not those of the truck installed last,
// and an axle or side past the vehicle (also 2^32, which a 32-bit index would wrap to 0) is refused.
{
    const sim = await createShaftCoupledSystem(module);
    const duro = sim.addTruckVehicle("Duro_Vehicle", { position: [0, 0, 0.5] });
    const first = springs.filter(r => r[0] === 0);
    const kraz = sim.addTruckVehicle("Kraz", { position: [30, 0, 0.5] });
    for (const id of [duro.chassis, kraz.chassis, kraz.trailerChassis]) disturb(sim.world, id);
    for (const r of first) {
        const q = duro.suspension(r[1], r[2]);
        assert.ok(Math.abs(q.springLength - r[3]) <= LENGTH, `Duro axle ${r[1]} side ${r[2]} after a second truck`);
    }
    assert.ok(Math.abs(kraz.suspension(0, 0).springLength - springs.find(r => r[0] === 2)[3]) <= LENGTH);
    for (const [axle, side] of [[2, 0], [2 ** 32, 0], [0, 2 ** 32], [2 ** 32 + 1, 1]])
        assert.throws(() => duro.suspension(axle, side), RangeError, `axle ${axle} side ${side}`);
    assert.throws(() => kraz.suspension(6, 0), RangeError);
}

// A world keeps at most 64 trucks (MAX_TRUCKS of rust/src/wasm/trucks.rs): the 65th is refused with the world
// unchanged, so repeated calls stay bounded. The memory is that of the instance that holds the
// trucks, with the largest vehicle: Kraz, a tractor with its trailer.
{
    const instantiate = WebAssembly.instantiate;
    let memory;
    WebAssembly.instantiate = async (...args) => {
        const instance = await instantiate(...args);
        memory = (instance.instance ?? instance).exports.memory;
        return instance;
    };
    const sim = await createShaftCoupledSystem(module);
    WebAssembly.instantiate = instantiate;
    let count = 0, bytes = 0;
    for (; count < 70; count++) {
        bytes = memory.buffer.byteLength;
        // massProperties refuses an empty world.
        const before = count === 0 ? 0 : sim.world.massProperties().mass;
        try {
            sim.addTruckVehicle("Kraz", { position: [20 * count, 0, 0.5] });
        } catch (e) {
            assert.ok(e instanceof RangeError);
            assert.equal(sim.world.massProperties().mass, before);
            break;
        }
    }
    assert.equal(count, 64);
    console.log(`64 trucks: ${bytes} bytes of memory`);
    assert.ok(bytes <= 48 * 2 ** 20, `${bytes} bytes`);
    assert.equal(memory.buffer.byteLength, bytes);
}

// The Duro and U401 wrappers are data of the shared wrapper (addVehicleModel) with the option sets of
// models-trucks-configs.csv. Duro is refused for its roll stabilizer, U401 for the contact mesh
// of a rigid tire; a refused call leaves the world empty.
{
    const defaults = await table("models-trucks-defaults.csv");
    const configs = await table("models-trucks-configs.csv");
    assert.equal(defaults.length, 2);
    assert.equal(configs.length, 34);
    // The option sets of `configure` in models-trucks.sh.
    const sets = [{}, { tire: "tmeasy" }, { tire: "tmsimple" }, { tire: "fiala" }, { tire: "rigidMesh" },
        { engine: "shafts", transmission: "automaticShafts" }, { engine: "shafts", transmission: "automaticSimpleMap" },
        { engine: "simple" }, { brake: "shafts" }, { chassisFixed: true },
        { position: [1, 2, 0.8], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)], speed: 2.5, wheelSpeeds: [1, 2, 3, 4] },
        { tireStepSize: 1e-4, brakeLocking: true, tire: "tmeasy" }, { contactMethod: "smc" },
        { aerodynamicDrag: [0.5, 5, 1.2] }, { engine: "simpleMap", transmission: "manualShafts" },
        { engine: "simpleMap", transmission: "automaticShafts" }, { tire: "pac02" }];
    const sim = await createShaftCoupledSystem(module);
    const built = [];
    for (const r of configs) {
        const name = ["Duro", "U401"][r[0]], options = sets[r[1]];
        // U401 is built but for the contact mesh of a rigid tire and SMC, which this NSC world does not have.
        if (name === "U401" && ![4, 12].includes(r[1])) {
            const own = await createShaftCoupledSystem(module);
            const car = own.addVehicleModel(name, options);
            assert.deepEqual(car.brakes, [null, null, null, null]);
            assert.deepEqual(car.brakeTorques(), [0, 0, 0, 0]);
            assert.equal(car.powertrain, ![5, 6].includes(r[1]) && r[13] === 1);
            built.push(r[1]);
            continue;
        }
        assert.throws(() => sim.addVehicleModel(name, options), RangeError, `${name} option set ${r[1]}`);
    }
    assert.equal(built.length, 15);
    assert.equal(sim.world.addBody(), 0);
}

const models = await createVehicleModels(module);
const wishbones = ["mrole_DoubleWishboneFront", "mrole_DoubleWishboneRear"];
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    assert.ok(error < 1e-12, `${label}: ${actual} against ${expected}`);
    worst = Math.max(worst, error);
};
const distance = (a, b) => Math.hypot(...a.map((x, k) => x - b[k]));
const geometry = await table("models-trucks-wishbones.csv");
assert.equal(geometry.length, 2);
for (const row of geometry) {
    const v = row.slice(1), name = wishbones[row[0]];
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    const axle = system.addDoubleWishbone(chassis, models.json(name));
    let mass = 0;
    for (const [[left, right], at] of [[axle.spindles, 0], [axle.uprights, 9], [axle.upper, 20], [axle.lower, 40]]) {
        const com = v.slice(at + 1, at + 4);
        world.state(left).position.forEach((x, k) => close(x, com[k], `${name} left ${at} ${k}`));
        world.state(right).position.forEach((x, k) => close(x, k === 1 ? -com[k] : com[k], `${name} right ${at} ${k}`));
        mass += 2 * v[at];
    }
    mass += 2 * v[61];
    close(world.massProperties().mass - bare, mass, `${name} mass`);
    for (const [ids, at] of [[axle.springs, 72], [axle.shocks, 78]]) {
        const length = distance(v.slice(at, at + 3), v.slice(at + 3, at + 6));
        for (const id of ids) close(world.springState(id).length, length, `${name} element ${at}`);
    }
}
const laws = wishbones.map(name => {
    const d = JSON.parse(models.json(name));
    return [JSON.stringify(d.Spring), JSON.stringify(d.Shock)];
});
const forces = await table("models-trucks-wishbones-forces.csv");
assert.equal(forces.length, 120);
for (const [variant, element, length, velocity, cls] of forces) {
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true });
    const b = world.addBody({ mass: 1, position: [0, 0, length] });
    world.setVelocity(b, [0, 0, velocity]);
    const id = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], laws[variant][element]);
    close(world.springState(id).force, cls, `${wishbones[variant]} element ${element} at ${length} m, ${velocity} m/s`);
}
// The central differential box inertia of mrole_Driveline6WD, which reaches no shaft, against the compiled getter.
{
    const row = (await table("models-drivelines.csv")).find(r => r[0] === 29);
    assert.equal(row[1], 4);
    assert.equal(JSON.parse(models.json("mrole_Driveline6WD"))["Shaft Inertia"]["Central Differential Box"], row[11]);
}
console.log(`models-trucks: stabilizer, 26 suspension rows and the mrole wishbones through Wasm, largest error ${worst.toExponential(2)}`);
