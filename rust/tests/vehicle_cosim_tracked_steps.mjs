// The stepped M113 through Wasm (createSteppedTrackedVehicle), continuously and one step at a time from the
// compiled state against the next one (src/tests/rust/vehicle-cosim-tracked-steps.sh), with the bounds of
// vehicle_cosim_tracked_steps.rs, then the rejections and the memory of the largest input.
// Usage: node rust/tests/vehicle_cosim_tracked_steps.mjs WASM
import assert from "node:assert/strict";
import { readFileSync, readdirSync } from "node:fs";
import { createSteppedTrackedVehicle } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const readTable = name => readFileSync(new URL(name, import.meta.url), "utf8")
    .trim().split("\n").map(l => l.split(",").map((x, i) => i ? Number(x) : x));
const STEPS = 36, STEP = 5e-4, SHOES = [63, 64], GEARS = [1, 77];
// See vehicle_cosim_tracked_steps.rs for the compiled sensitivity to rounding.
const STATE = [9e-9, 1e-7, 2e-5, 4e-4, 4e-8], FORCE = 9e-11, POINT = 1e-14;

function indexRows(table) {
    const by = new Map();
    for (const r of table) {
        const key = `${r[0]},${r[1]}`;
        if (!by.has(key)) by.set(key, []);
        by.get(key).push(r);
    }
    return (kind, step) => by.get(`${kind},${step}`) ?? [];
}
const of = indexRows(readTable("vehicle-cosim-tracked-steps.csv"));
const state = (step, ofRows = of) => ({
    bodies: ofRows("B", step).map(r => ({ position: r.slice(3, 6), rotation: r.slice(6, 10), velocity: r.slice(10, 13), angularVelocity: r.slice(13, 16) })),
    shaftSpeeds: ofRows("S", step)[0].slice(2),
});
const contact = r => ({ a: r[2], b: r[3], point: r.slice(4, 7), pointB: r.slice(7, 10), normal: r.slice(10, 13), distance: r[13] });
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const gap = (a, b) => norm(a.map((x, i) => x - b[i]));
// The vector part of conj(a) b.
const turn = ([w, x, y, z], [W, X, Y, Z]) => norm([w * X - x * W - y * Z + z * Y, w * Y - y * W - z * X + x * Z, w * Z - z * W - x * Y + y * X]);
const onGear = c => GEARS.includes(c.a) || GEARS.includes(c.b);
const differences = (got, want, count = 154, shafts = 8) => {
    assert.equal(got.bodies.length, count);
    assert.equal(got.shaftSpeeds.length, shafts);
    assert.equal(want.shaftSpeeds.length, shafts);
    const e = [0, 0, 0, 0, Math.max(...got.shaftSpeeds.map((s, i) => Math.abs(s - want.shaftSpeeds[i])))];
    got.bodies.forEach((a, i) => {
        const b = want.bodies[i];
        [gap(a.position, b.position), turn(a.rotation, b.rotation), gap(a.velocity, b.velocity), gap(a.angularVelocity, b.angularVelocity)]
            .forEach((d, k) => { e[k] = Math.max(e[k], d); });
    });
    return e;
};

function replayStep(vehicle, contacts, of, step, supplied) {
    if (supplied) vehicle.wheelContacts(contacts.filter(c => !onGear(c)));
    SHOES.forEach((count, side) => {
        for (let shoe = 0; shoe < count; shoe++) {
            const load = of("F", step).find(r => r[2] === side && r[3] === shoe);
            vehicle.shoeForce(side, shoe, load ? load.slice(4, 7) : [0, 0, 0], load ? load.slice(7, 10) : [0, 0, 0]);
        }
    });
    vehicle.advance(STEP);
}

// Under gravity only the free control can move during the integration step.
for (const chassisFixed of [false, true]) {
    const probe = await createSteppedTrackedVehicle(wasm, { location: [0, 0, 5], chassisFixed });
    const before = probe.state().bodies[0];
    probe.wheelContacts([]);
    probe.advance(STEP);
    const after = probe.state().bodies[0];
    if (chassisFixed) {
        assert.deepEqual(after, before);
    } else {
        assert.ok(gap(before.position, after.position) > 0 && gap(before.velocity, after.velocity) > 0);
    }
}
await assert.rejects(createSteppedTrackedVehicle(wasm, { chassisFixed: 1 }));

const place = { location: [5, 0, 0.59], terrainHeight: 0.05 };
// A report contains a projected axis. Substituting it for the solver normal
// changes the trajectory even when all the supplied points are correct.
{
    const probe = await createSteppedTrackedVehicle(wasm, place);
    for (let step = 0; step < 3; ++step) replayStep(probe, of("C", step).map(contact), of, step, true);
    assert(differences(probe.state(), state(3))[0] > STATE[0]);
}

await assert.rejects(createSteppedTrackedVehicle(wasm, { boxCylinderFaces: 1 }));
for (const [supplied, continuous, boxCylinderFaces = false] of [
    [false, false], [true, false], [false, true], [true, true], [false, true, true], [true, true, true],
]) {
    const of = indexRows(readTable(boxCylinderFaces ? "vehicle-cosim-tracked-face.csv" : "vehicle-cosim-tracked-steps.csv"));
    const normals = readTable(boxCylinderFaces ? "vehicle-cosim-tracked-face-inputs.csv" : "vehicle-cosim-tracked-wheel-inputs.csv");
    const rawRows = indexRows(normals);
    let restored = 0;
    const vehicle = await createSteppedTrackedVehicle(wasm, { ...place, boxCylinderFaces });
    const peer = continuous && !supplied ? await createSteppedTrackedVehicle(wasm, { ...place, boxCylinderFaces }) : null;
    assert.deepEqual(vehicle.wheelContactInputs(), []);
    assert(differences(vehicle.state(), state(0, of)).every(e => e <= 1e-15));
    const worst = [0, 0, 0, 0, 0];
    let force = 0, point = 0, onGears = 0, guides = 0, count = 0;
    // The last step is that from state 36 with the sprocket gears moved along their axes: the guide pins touch them.
    for (const step of [...Array(STEPS).keys(), STEPS + 1]) {
        if (!continuous) {
            vehicle.setState(state(step, of));
        } else if (step === STEPS + 1) {
            assert.equal(count, boxCylinderFaces ? 3686 : 3563);
            const live = vehicle.state();
            for (const [i, id] of GEARS.entries()) {
                const gear = live.bodies[id];
                const [w, x, y, z] = gear.rotation;
                const axis = [2 * (y*x - w*z), 1 - 2 * (z*z + x*x), 2 * (w*x + y*z)];
                gear.position = gear.position.map((p, j) => p + axis[j] * (i ? -0.03 : 0.03));
            }
            vehicle.setState(live);
            peer?.setState(live);
        }
        const contacts = of("C", step).map(contact);
        if (continuous) {
            // N rows replace only the input normals, leaving C rows for comparison.
            const inputs = contacts.map(c => ({ ...c }));
            const wheels = inputs.filter(c => !onGear(c));
            for (const row of rawRows("N", step)) {
                assert.equal(row.length, 6);
                const raw = row.slice(3), scale = 1 / norm(raw);
                const wheel = wheels[row[2]];
                assert.notDeepEqual(raw, wheel.normal);
                assert.deepEqual(raw.map(x => x * scale), wheel.normal);
                wheel.normal = raw;
                restored++;
            }
            replayStep(vehicle, inputs, of, step, supplied);
            const raw = vehicle.wheelContactInputs();
            assert.equal(raw.length, wheels.length);
            if (supplied || step === 0) {
                assert.deepEqual(raw, wheels.map(c => ({ ...c, effectiveRadius: 0.1 })));
            }
            if (peer) {
                replayStep(peer, raw, of, step, true);
                assert.deepEqual(peer.wheelContactInputs(), raw);
                assert.deepEqual(peer.state(), vehicle.state());
                // Native wheel detection precedes the sprockets. Overrides run after them.
                const reports = vehicle.contacts();
                assert.deepEqual(peer.contacts(), [...reports.slice(raw.length), ...reports.slice(0, raw.length)]);
            }
        } else {
            replayStep(vehicle, contacts, of, step, supplied);
        }
        differences(vehicle.state(), state(step + 1, of)).forEach((e, k) => { worst[k] = Math.max(worst[k], e); });
        const reports = vehicle.contacts();
        assert.equal(reports.length, contacts.length);
        count += reports.length;
        contacts.forEach((want, i) => {
            const near = reports.filter(c => c.a === want.a && c.b === want.b)
                .reduce((x, y) => gap(x.point, want.point) <= gap(y.point, want.point) ? x : y);
            reports.splice(reports.indexOf(near), 1);
            if (onGear(want)) {
                onGears++;
                if (step === 23) {
                    assert.deepEqual(near.point, want.point);
                    assert.equal(near.distance, want.distance);
                    assert.deepEqual(near.normal, want.normal);
                }
                if (Math.abs(want.normal[1]) > 0.9) guides++;
                point = Math.max(point, gap(near.point, want.point), Math.abs(near.distance - want.distance));
            } else {
                point = Math.max(point, gap(near.point, want.point), gap(near.normal, want.normal), Math.abs(near.distance - want.distance));
            }
            const f = of("C", step)[i].slice(14, 17);
            force = Math.max(force, gap(near.force, f) / (1 + norm(f)));
        });
    }
    console.log(`state ${worst.map(e => e.toExponential(1))} force ${force.toExponential(1)} sprocket contacts ${onGears}, ${point.toExponential(1)}`);
    assert(worst.every((e, k) => e <= STATE[k]));
    assert(force <= FORCE && point <= POINT);
    if (continuous) assert.equal(restored, normals.length);
    assert.equal(count, boxCylinderFaces ? 3880 : 3731);
    assert(onGears > 10);
    assert.equal(guides, 13);
}

// Static step-23 geometry isolates the rotation of the Hertz force into the
// contact frame by GetContactForce, then back to world axes by OnReportContact.
{
    const car = await createSteppedTrackedVehicle(wasm, place);
    const stationary = state(23);
    stationary.shaftSpeeds.fill(0);
    for (const body of stationary.bodies) {
        body.velocity.fill(0);
        body.angularVelocity.fill(0);
    }
    car.setState(stationary);
    car.wheelContacts([]);
    car.advance(STEP);
    const inner = car.contacts().find(c => c.a === 1 && c.b === 18 && c.point[1] < 1);
    assert.deepEqual(inner.force, [994.9312314238474, 0.013137551543499793, 595.1462586505227]);
}

// Rejections keep the vehicle.
const vehicle = await createSteppedTrackedVehicle(wasm, place);
const before = vehicle.state();
const good = of("C", 0).map(contact), edit = (c, change) => ({ ...c, ...change });
const same = () => assert.deepEqual(vehicle.state(), before);
vehicle.wheelContacts([]);
for (const change of [
    { a: 1 }, { b: 77 }, { a: 154 }, { a: -1 }, { a: 13.5 }, { a: good[0].b }, { distance: NaN }, { pointB: [Infinity, 0, 0] },
    { normal: [0, 0, 0] }, { point: [0, 0] }, { effectiveRadius: 0 }, { effectiveRadius: -0.1 },
]) assert.throws(() => vehicle.wheelContacts([good[0], edit(good[0], change)]), JSON.stringify(change));
assert.throws(() => vehicle.wheelContacts(Array(4097).fill(good[0])));
same();
const s = state(3);
for (const bad of [
    { ...s, bodies: s.bodies.slice(1) }, { ...s, shaftSpeeds: [...s.shaftSpeeds, 0] }, { ...s, shaftSpeeds: s.shaftSpeeds.map(() => NaN) },
    { ...s, bodies: s.bodies.map((b, i) => i === 153 ? { ...b, velocity: [0, Infinity, 0] } : b) },
    { ...s, bodies: s.bodies.map((b, i) => i === 0 ? { ...b, rotation: [2, 0, 0, 0] } : b) },
]) assert.throws(() => vehicle.setState(bad));
for (const [side, shoe] of [[2, 0], [0, 63], [1, 64], [0, -1], [0, 0.5]]) assert.throws(() => vehicle.shoeForce(side, shoe, [0, 0, 1]));
assert.throws(() => vehicle.shoeForce(0, 0, [NaN, 0, 0]));
assert.throws(() => vehicle.shoeForce(0, 0, [0, 0, 0], [0, 0, Infinity]));
same();
for (const h of [0, -STEP, NaN, 1e-300, 0.99e-8]) assert.throws(() => vehicle.advance(h));
same();
// Invalid replacements and failed steps preserve the empty override. Detection resumes one step later.
vehicle.advance(STEP);
assert.equal(vehicle.contacts().length, 0);
vehicle.setState(state(0));
vehicle.advance(STEP);
assert.equal(vehicle.contacts().length, good.length);
await assert.rejects(createSteppedTrackedVehicle(wasm, { location: [NaN, 0, 0] }));
await assert.rejects(createSteppedTrackedVehicle(wasm, { yaw: Infinity }));
await assert.rejects(createSteppedTrackedVehicle(wasm, { compiledQuirks: 1 }));

// The largest contact list, stepped, and one above it.
vehicle.setState(state(0));
vehicle.wheelContacts(Array(4096).fill(edit(good[0], { distance: -1e-9, pointB: undefined })));
vehicle.advance(STEP);
assert.equal(vehicle.contacts().length, 4096);
const captured = vehicle.wheelContactInputs();
assert.equal(captured.length, 4096);
captured[0].normal[0] = NaN;
assert.throws(() => vehicle.advance(0));
assert.deepEqual(vehicle.wheelContactInputs()[0], captured[1]);
const adjusted = edit(good[0], { effectiveRadius: 0.075 });
vehicle.wheelContacts([adjusted]);
vehicle.advance(STEP);
assert.deepEqual(vehicle.wheelContactInputs(), [adjusted]);
console.log(`memory ${(vehicle.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
assert(vehicle.memoryBytes() < 96 * 2 ** 20);

function takeNearest(reports, want) {
    const near = reports.filter(c => c.a === want.a && c.b === want.b)
        .reduce((x, y) => gap(x.point, want.point) < gap(y.point, want.point) ? x : y);
    reports.splice(reports.indexOf(near), 1);
    return near;
}

function vehicleFiles(folder) {
    const root = new URL("../../data/vehicle/", import.meta.url);
    const files = {};
    for (const path of readdirSync(new URL(folder, root), { recursive: true })) {
        const key = folder + path.replaceAll("\\", "/");
        if (key.endsWith(".json")) files[key] = readFileSync(new URL(key, root), "utf8");
    }
    return files;
}

// The three-file constructor must read the right idler and both powertrain
// parts from the files. The class constructor places the idler 5 cm away.
{
    const files = vehicleFiles("M113/");
    const options = {
        ...place, files,
        vehicleJSON: files["M113/vehicle/M113_Vehicle_SinglePin.json"],
        engineJSON: files["M113/powertrain/M113_EngineShafts.json"],
        transmissionJSON: files["M113/powertrain/M113_AutomaticTransmissionShafts.json"],
    };
    for (const bad of [{ files: {} }, { engineJSON: "{}" }, { transmissionJSON: undefined }, { engineJSON: "a\0b" }])
        await assert.rejects(createSteppedTrackedVehicle(wasm, { ...options, ...bad }), RangeError);
    const trajectory = indexRows(readTable("vehicle-cosim-tracked-json.csv"));
    for (const [compiledQuirks, file] of [
        [false, "vehicle-cosim-tracked-inertia.csv"],
        [true, "vehicle-cosim-tracked-inertia-legacy.csv"],
    ]) {
        const probe = await createSteppedTrackedVehicle(wasm, { ...options, compiledQuirks });
        const trace = readTable(file);
        assert.equal(trace.length, 5);
        let worst = 0;
        for (const [step, row] of trace.entries()) {
            assert.deepEqual(row.slice(0, 2), ["I", step]);
            assert.equal(row.length, 19);
            if (step) {
                probe.setState(state(step - 1, trajectory));
                replayStep(probe, trajectory("C", step - 1).map(contact), trajectory, step - 1, true);
            }
            const own = probe.inertia();
            assert(own.inertia.every((r, i) => (r[i] < 0) === compiledQuirks));
            assert(Math.abs(own.mass - row[2]) <= 1e-12 * row[2]);
            const largest = Math.max(...row.slice(10).map(Math.abs));
            worst = Math.max(worst, gap(own.com.position, row.slice(3, 6)), gap(own.com.rotation, row.slice(6, 10)),
                ...own.inertia.flat().map((x, i) => Math.abs(x - row[10 + i]) / largest));
        }
        console.log(file, "COM and relative tensor", worst);
        assert(worst <= 1e-9);
    }
    const post = readFileSync(new URL("vehicle-cosim-tracked-output.csv", import.meta.url), "utf8").trim().split("\n");
    assert.equal(post.length, 4);
    for (const [engine, transmission, file, shafts] of [
        ["Shafts", "Shafts", "vehicle-cosim-tracked-json.csv", 8],
        ["Shafts", "SimpleMap", "vehicle-cosim-tracked-shaft-engine.csv", 4],
        ["SimpleMap", "Shafts", "vehicle-cosim-tracked-map-engine.csv", 6],
        ["Simple", "Shafts", "vehicle-cosim-tracked-simple-engine.csv", 6],
    ]) {
        const car = await createSteppedTrackedVehicle(wasm, {
            ...options,
            engineJSON: files[`M113/powertrain/M113_Engine${engine}.json`],
            transmissionJSON: files[`M113/powertrain/M113_AutomaticTransmission${transmission}.json`],
        });
        const table = readTable(file);
        assert.equal(table.length, shafts === 8 ? 1014 : 1012);
        const rows = indexRows(table);
        assert(differences(car.state(), state(0, rows), 154, shafts).every(e => e <= 1e-15));
        function checkDrive(step) {
            const d = car.driveState(), p = d.powertrain;
            const actual = [d.time, ...d.sprocketTorques, d.driveshaftSpeed, p.driveshaftTorque, p.motorSpeed, p.gear];
            const expected = rows("D", step)[0].slice(2);
            const limits = [1e-14, 1e-5, 1e-5, STATE[4], 1e-5, STATE[4], 0];
            actual.forEach((x, i) => assert(Math.abs(x - expected[i]) <= limits[i],
                `${file} step ${step} field ${i}: ${x} vs ${expected[i]}`));
        }
        checkDrive(0);
        for (let step = 0; step < 4; step++) {
            car.setState(state(step, rows));
            replayStep(car, rows("C", step).map(contact), rows, step, true);
            checkDrive(step + 1);
            const e = differences(car.state(), state(step + 1, rows), 154, shafts);
            assert(e.every((d, k) => d <= STATE[k]), `${file} step ${step}: ${e}`);
            if (shafts === 8) {
                const [kind, t, x, y, z, frame] = post[step].trim().split(",");
                assert.equal(kind, "R");
                assert.throws(() => car.output([0, NaN, 0, 0]), RangeError);
                assert.throws(() => car.output([0, 0, 0]), RangeError);
                assert.deepEqual(car.output([1, 0.5, 0.25, 0.125]), {
                    results: [t, x, y, z].join("  ") + "  1.0000000e+00  5.0000000e-01  2.5000000e-01  1.2500000e-01  \n",
                    frame: frame + " \n",
                });
            }
        }
    }
    const simple = await createSteppedTrackedVehicle(wasm, {
        ...options,
        engineJSON: files["M113/powertrain/M113_EngineSimpleMap.json"],
        transmissionJSON: files["M113/powertrain/M113_AutomaticTransmissionSimpleMap.json"],
    });
    assert.equal(simple.state().shaftSpeeds.length, 2);

    const double = { ...options, vehicleJSON: files["M113/vehicle/M113_Vehicle_DoublePin.json"] };
    const shoe = "M113/track_shoe/M113_TrackShoeDoublePin.json";
    const two = { ...files, [shoe]: files[shoe].replace("One Connector", "Two Connectors") };
    const mixed = double.vehicleJSON.replace("M113_TrackAssemblyDoublePin_Right", "M113_TrackAssemblySinglePin_Right");
    for (const bad of [{ files: two }, { vehicleJSON: mixed }, { vehicleJSON: files["M113/vehicle/M113_Vehicle_BandBushing.json"] }])
        await assert.rejects(createSteppedTrackedVehicle(wasm, { ...double, ...bad }), RangeError);

    const compliant = { ...two };
    for (const side of ["Left", "Right"]) {
        const name = `M113/track_assembly/M113_TrackAssemblyDoublePin_${side}.json`;
        compliant[name] = two[name].replace('"Number Shoes":',
            '"Bushing Data": {"Stiffness Linear": 7e7, "Damping Linear": 3500, "Stiffness Rotational": 1e5, "Damping Rotational": 50}, "Number Shoes":');
        if (side === "Left") await assert.rejects(createSteppedTrackedVehicle(wasm, { ...double, files: compliant }), RangeError);
    }
    for (const [separate, compiledQuirks, file] of [
        [false, true, "vehicle-cosim-tracked-double-pin-legacy.csv"],
        [false, false, "vehicle-cosim-tracked-double-pin.csv"],
        [true, false, "vehicle-cosim-tracked-two-connectors.csv"],
    ]) {
        const gear = h => h.a === 1 || h.a === (separate ? 203 : 140);
        const count = separate ? 408 : 281;
        const sample = indexRows(readTable(file));
        const contacts = sample("C", 1).map(contact);
        const tracked = await createSteppedTrackedVehicle(wasm, { ...double, files: separate ? compliant : files, compiledQuirks });
        const start = differences(tracked.state(), state(0, sample), count);
        assert(start.every(e => e <= 1e-15));
        tracked.setState(state(1, sample));
        const wheels = contacts.filter(h => !gear(h));
        assert.equal(wheels.length, 55);
        tracked.wheelContacts(wheels);
        tracked.advance(STEP);
        const reports = tracked.contacts();
        const e = differences(tracked.state(), state(2, sample), count);

        let caps = 0, guides = 0, point = 0, force = 0, normal = 0;
        contacts.forEach((want, i) => {
            const near = takeNearest(reports, want);
            point = Math.max(point, gap(near.point, want.point), Math.abs(near.distance - want.distance));
            normal = Math.max(normal, gap(near.normal, want.normal));
            const f = sample("C", 1)[i].slice(14, 17);
            force = Math.max(force, gap(near.force, f) / (1 + norm(f)));
            if (gear(want)) {
                if (Math.abs(want.normal[1]) > 0.9) guides++;
                else caps++;
            }
        });
        console.log("double-pin contacts", caps, guides, point, force, normal, e);
        assert.deepEqual([caps, guides, reports.length], [compiledQuirks ? 32 : 40, 14, 0]);
        assert(e.every((d, k) => d <= STATE[k]));
        assert(point <= POINT && force <= FORCE && normal <= 3e-14);
    }
}

// The Marder starts above the terrain, with loaded contacts on all six support rollers.
{
    const files = vehicleFiles("Marder/");
    const options = {
        files, location: [5, 0, 1], terrainHeight: 0.05,
        vehicleJSON: files["Marder/vehicle/marder_sp_joints_shafts.json"],
        engineJSON: files["Marder/powertrain/Marder_EngineSimpleMap.json"],
        transmissionJSON: files["Marder/powertrain/Marder_AutomaticTransmissionSimpleMap.json"],
    };
    const rows = indexRows(readTable("vehicle-cosim-tracked-rollers.csv"));
    assert.equal(rows("F", 0).length, 0);
    const contacts = rows("C", 0).map(contact);
    const wheels = contacts.filter(h => h.a !== 1 && h.a !== 96);
    assert.equal(wheels.length, 80);
    for (const supplied of [false, true]) {
        const car = await createSteppedTrackedVehicle(wasm, options);
        assert(differences(car.state(), state(0, rows), 192, 4).every(e => e <= 1e-15));
        if (supplied) car.wheelContacts(wheels);
        car.advance(STEP);
        const e = differences(car.state(), state(1, rows), 192, 4);
        assert(e.every((d, k) => d <= STATE[k]), `Marder supplied=${supplied}: ${e}`);
        const reports = car.contacts();
        assert.equal(reports.length, 124);
        const rollers = Array(6).fill(0);
        contacts.forEach((want, i) => {
            const near = takeNearest(reports, want);
            assert(gap(near.point, want.point) <= POINT && gap(near.normal, want.normal) <= POINT);
            assert(Math.abs(near.distance - want.distance) <= POINT);
            const f = rows("C", 0)[i].slice(14, 17);
            assert(gap(near.force, f) <= FORCE * (1 + norm(f)));
            const roller = [16, 17, 18, 111, 112, 113].indexOf(near.a);
            if (roller >= 0) {
                assert(near.distance < 0 && norm(near.force) > 0);
                rollers[roller]++;
            }
        });
        assert.deepEqual(rollers, [6, 2, 2, 4, 4, 2]);
        assert.equal(reports.length, 0);
    }

    // Each brake shaft follows its own sprocket. A simple brake consumes no shaft slot.
    for (const brakes of [[false, false], [true, false], [false, true], [true, true]]) {
        const parts = { ...files };
        brakes.forEach((shaft, side) => {
            const path = `Marder/track_assembly/assembly_sp_joints_shafts_${side}.json`;
            if (!shaft) parts[path] = parts[path].replace("brake_shafts.json", "brake_simple.json");
        });
        const car = await createSteppedTrackedVehicle(wasm, { ...options, files: parts });
        car.advance(STEP);
        const before = car.state();
        const [left, right] = brakes;
        const rightIndex = left ? 2 : 1;
        const speeds = before.shaftSpeeds;
        assert.equal(speeds.length, 2 + Number(left) + Number(right));
        assert(Math.abs(speeds[0] - speeds[rightIndex]) <= STATE[4]);
        if (left) assert.notEqual(speeds[0], speeds[1]);
        if (right) assert.notEqual(speeds[rightIndex], speeds[rightIndex + 1]);
        const markers = speeds.map((_, i) => i + 1);
        car.setState({ ...before, shaftSpeeds: markers });
        const saved = car.state();
        assert.deepEqual(saved.shaftSpeeds, markers);
        for (const shaftSpeeds of [markers.slice(1), [...markers, 0], [NaN, ...markers.slice(1)]]) {
            assert.throws(() => car.setState({ ...before, shaftSpeeds }), RangeError);
            assert.deepEqual(car.state(), saved);
        }
    }
}
