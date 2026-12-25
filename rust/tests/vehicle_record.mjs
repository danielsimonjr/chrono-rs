// Part and vehicle records against the compiled ChPart, ChAxle, ChVehicle and ChWheeledVehicle.
// Usage: node vehicle_record.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createPartRecord, createVehicleClock, createVehicleRecord, tireVisualization } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const LOG_DIGITS = 1e-5;
const wasm = readFileSync(process.argv[2]);
const table = readFileSync(new URL("vehicle-record.csv", import.meta.url), "utf8").trim().split("\n").map(line => {
    const [, c, name, key, value] = /^(\d),(\w+),([^,]*),(.*)$/.exec(line);
    return { c: Number(c), name, key, value };
});
const rows = (c, name) => table.filter(r => r.c === c && r.name === name);

function input(c) {
    const root = {};
    for (const { key, value } of rows(c, "in")) {
        const path = key.slice(1).split("/");
        let at = root;
        path.forEach((k, i) => {
            if (i === path.length - 1) at[k] = JSON.parse(value);
            else at = at[k] ??= /^\d+$/.test(path[i + 1]) ? [] : {};
        });
    }
    return root;
}

function leaves(path, value, out = []) {
    if (value !== null && typeof value === "object" && Object.keys(value).length > 0)
        for (const [k, v] of Object.entries(value)) leaves(`${path}/${k}`, v, out);
    else out.push([path, value]);
    return out;
}

function compare(c, value) {
    const found = leaves("", value), expected = rows(c, "out");
    assert.equal(found.length, expected.length);
    let worst = 0;
    found.forEach(([path, v], i) => {
        assert.equal(path, expected[i].key);
        const want = JSON.parse(expected[i].value);
        if (typeof want === "number") {
            worst = Math.max(worst, Math.abs(v - want));
            assert.ok(Math.abs(v - want) <= TOLERANCE, `${path}: ${v} ${want}`);
        } else assert.deepEqual(v, want, path);
    });
    return worst;
}

const part = await createPartRecord(wasm, input(0));
assert.equal(part.name, "before");
assert.equal(part.template, "TestPart");
part.create({ Type: "T", Template: "U", Name: "after", Output: true });
part.setVisualization("mesh");
part.setVisualization("primitives");
part.removeVisualizationAsset(0, 1);
const partError = compare(0, part.componentList({ compiledQuirks: true }));
assert.equal(part.componentList()["linear motors"][0].name, "slider");
assert.ok(part.outputEnabled() && part.hasBushings());
assert.equal(part.bodyTag(2), 0x20007);
let kept = part.record;
assert.throws(() => part.create({ Type: "T", Template: "U" }), RangeError);
assert.throws(() => part.setVisualization("solid"), RangeError);
assert.throws(() => part.setOutput(1), RangeError);
assert.throws(() => part.removeVisualizationAsset(0, 9), RangeError);
assert.throws(() => part.addMarker("m", 1, [0, 0, 0, 0, 0, 0, 0]), RangeError);
assert.throws(() => part.setName("x".repeat(2000)), RangeError);
assert.deepEqual(part.record, kept);
part.setOutput(false);
part.setName("part");
part.addMarker("m", 1, [0, 0, 0, 1, 0, 0, 0]);
assert.equal(part.components.markers.at(-1).name, "part m");
assert.equal(part.outputEnabled(), false);
part.removeVisualizationAssets();
assert.deepEqual(part.components.bodies[0].shown, []);
await assert.rejects(createPartRecord(wasm, { title: "a" }), RangeError);
await assert.rejects(createPartRecord(wasm, { name: "x".repeat(1 << 20) }), RangeError);

const car = await createVehicleRecord(wasm, input(1));
assert.deepEqual([car.name, car.template, car.tag], ["HMMWV 17 bodies", "WheeledVehicle", 0]);
assert.equal(car.chassis.name, "HMMWV chassis");
assert.equal(car.powertrain.engine.template, "EngineSimpleMap");
assert.equal(car.driveline.template, "ShaftsDriveline4WD");
assert.equal(car.axles[1].suspension.name, "HMMWV DoubleWishbone Rear");
kept = car.record;
assert.throws(() => car.setAxleOutput(2, true), RangeError);
assert.throws(() => car.setSteeringOutput(1, true), RangeError);
assert.throws(() => car.setSubchassisOutput(0, true), RangeError);
assert.throws(() => car.setOutput({ format: "ascii", name: "run", step: -1 }), RangeError);
assert.throws(() => car.setVisualization("roof", "mesh"), RangeError);
assert.throws(() => car.wheel(0, "left", "inner"), RangeError);
assert.throws(() => car.readCheckpoint("SYSTEM\n0\n0 0\n"), RangeError);
assert.deepEqual(car.record, kept);

const steps = (vehicle, c) => {
    const at = Object.fromEntries(rows(c, "step").map(r => [r.key, Number(r.value)]));
    let frame = 0;
    for (let i = 1; at[`${i}/time`] !== undefined; i++) {
        const due = vehicle.outputDue(at[`${i}/time`]);
        assert.equal(due, at[`${i}/frame`] > frame ? frame : null);
        frame = at[`${i}/frame`];
        assert.equal(vehicle.record.output.next, at[`${i}/next`]);
    }
    const files = rows(c, "file").filter(r => r.key.endsWith("/frames")).map(r => r.key.slice(0, -7));
    assert.deepEqual(vehicle.outputTargets().map(t => t.file).sort(), files);
};
assert.equal(car.outputDue(1), null);
car.setOutput({ format: "ascii", dir: "a", name: "run", step: 2.5e-3 });
car.setAxleOutput(1, true);
car.setSteeringOutput(0, true);
car.setDrivelineOutput(true);
steps(car, 1);
assert.deepEqual(car.outputTargets()[2].parts.map(p => p.name),
    ["HMMWV DoubleWishbone Rear", "HMMWV Brake Rear", "HMMWV Brake Rear"]);
car.setVisualization("chassis", "primitives");
car.setVisualization("steering", "mesh");
car.setVisualization("suspension", "primitives");
const carError = compare(1, car.componentList({ compiledQuirks: true }));
assert.equal(car.componentList().tire.length, 4);
const log = rows(1, "log").map(r => JSON.parse(r.value));
assert.deepEqual(car.subsystemTypes({ compiledQuirks: true }).trimEnd().split("\n"), log);

const groups = car.constraintViolations();
assert.deepEqual(groups.map(g => [g.index, g.side]),
    [[0, "left"], [0, "right"], [1, "left"], [1, "right"], [0, null]]);
for (const { key, value } of rows(1, "viol").filter(r => r.key.includes("/"))) {
    const want = JSON.parse(value).slice(24).trim().split(/\s+/).map(Number);
    assert.ok(groups[key.split("/")[0]].joints.some(j => j.violations.length === want.length &&
        j.violations.every((v, i) => Math.abs(v - want[i]) <= LOG_DIGITS * Math.abs(want[i]))), value);
}

const beam = await createVehicleRecord(wasm, input(2));
beam.setOutput({ format: "ascii", mode: "series", dir: "b", name: "beam", step: 1e-3 });
beam.setChassisOutput(true);
beam.setSubchassisOutput(0, true);
beam.setAxleOutput(0, true);
steps(beam, 2);
assert.deepEqual([beam.rearChassis, beam.connectors, beam.subchassis, beam.steerings].map(l => l.length), [1, 1, 1, 1]);
beam.setVisualization("rearChassis", "mesh");
beam.setVisualization("subchassis", "primitives");
assert.deepEqual([beam.chassis, beam.rearChassis[0], beam.subchassis[0]].map(p => p.visualization),
    ["none", "mesh", "primitives"]);
assert.equal(beam.tire(0, "left"), null);

// The record of a WheeledTrailer: its rear chassis, connector and axles behind the towing chassis.
const trailer = await createVehicleRecord(wasm, input(4));
const query = Object.fromEntries(rows(4, "query").map(r => [r.key, JSON.parse(r.value)]));
assert.deepEqual([trailer.name, trailer.template, trailer.axles.length], ["rear unit", "WheeledTrailer", query.NumberAxles]);
trailer.setName(query.Name);
assert.equal(trailer.name, "Ultra Tow 40x48");
trailer.setVisualization("rearChassis", "primitives");
trailer.setVisualization("suspension", "primitives");
const listed = async record => (await createPartRecord(wasm, record)).componentList({ compiledQuirks: true });
const trailerError = compare(4, {
    chassis: await listed(trailer.rearChassis[0]), suspension: await listed(trailer.axles[0].suspension),
});
trailer.setVisualization("wheel", "primitives");
trailer.setVisualization("tire", "mesh");
assert.deepEqual(trailer.axles[0].wheels.map(w => [w.part.visualization, w.tire.visualization]),
    [["primitives", "mesh"], ["primitives", "mesh"]]);
// The cylinders of the rims and tires of these types on the two spindles.
const data = name => readFileSync(new URL(`../../data/vehicle/ultra_tow/${name}.json`, import.meta.url), "utf8");
let cylinders = 0;
for (const [set, wheel, tire] of [["wheel", "primitives", "none"], ["both", "primitives", "mesh"], ["tire", "none", "mesh"]])
    for (const [i, side] of ["left", "right"].entries()) {
        const { shapes } = await tireVisualization(wasm, data("UT_Wheel"), data("UT_TMeasyTire"), { side, wheel, tire });
        const want = Object.fromEntries(rows(4, "spindle").map(r => [r.key, Number(r.value)]));
        assert.equal(shapes.length, want[`${set}/${i}/count`]);
        shapes.forEach((s, k) => {
            const at = `${set}/${i}/${k}`;
            [s.radius, s.height, ...s.position].forEach((v, n) => assert.ok(
                Math.abs(v - want[`${at}/${["radius", "height", "pos/0", "pos/1", "pos/2"][n]}`]) <= TOLERANCE, at));
            cylinders++;
        });
    }
assert.equal(cylinders, 8);

let numbers = 0;
for (const [c, vehicle] of [[1, car], [2, beam], [3, await createVehicleRecord(wasm, input(3))]]) {
    assert.deepEqual(vehicle.bodyList().map(b => String(b.id)), rows(c, "bodies").map(r => r.value));
    assert.equal(String(vehicle.hasBushings()), rows(c, "query")[0].value);
    const text = rows(c, "check").map(r => `${r.value}\n`).join("");
    const file = vehicle.readCheckpoint(text);
    const [a, b] = [text, file.text].map(t => t.trim().split(/\s+/).slice(1).map(Number));
    assert.deepEqual(a, b);
    numbers += a.length;
    assert.equal(file.parts.length, vehicle.checkpointParts().length);
    assert.throws(() => vehicle.readCheckpoint(text + "1 0\n"), RangeError);
}

assert.equal(car.wheel(1, "right").name, car.axles[1].wheels[1].part.name);
assert.equal(car.tire(0, "left").template, "TMeasyTire");
assert.equal(car.brake(1, "left").name, "HMMWV Brake Rear");
car.setAxleOutput(0, true, { wheels: true });
assert.ok(car.wheel(0, "left").output);
car.setWheelCollide(true);
assert.ok(car.wheel(0, "left").collide && !car.chassis.collide);
car.setChassisCollide(true);
car.setChassisVehicleCollide(true);
assert.ok(car.chassis.collide && car.record.chassisVehicleCollide);
car.setVisualization("wheel", "mesh");
car.setVisualization("tire", "collision");
assert.equal(car.wheel(0, "left").visualization, "mesh");
assert.equal(car.tire(0, "left").visualization, "collision");
car.setName("car");
assert.equal(car.name, "car");

let now = 0;
const clock = await createVehicleClock(wasm, () => now);
assert.deepEqual([clock.nextTag(), clock.nextTag()], [0, 1]);
clock.advance(0.01, () => { now += 0.002; });
assert.ok(Math.abs(clock.rtf - 0.2) < 1e-6 && clock.stepRTF === 0);
now += 0.003;
clock.advance(0.01, () => { now += 0.002; });
assert.ok(Math.abs(clock.stepRTF - 0.5) < 1e-6);
assert.throws(() => clock.advance(0), RangeError);
// The clock advances while the soft real-time wait reads it.
const spin = await createVehicleClock(wasm, () => (now += 1e-4));
spin.enableRealtime(true);
const start = now;
spin.advance(0.01);
assert.ok(now - start >= 0.01 && now - start < 0.012);

console.log(`Vehicle records: part error ${partError}, vehicle error ${carError}, trailer error ${trailerError}, ${numbers} checkpoint numbers`);
