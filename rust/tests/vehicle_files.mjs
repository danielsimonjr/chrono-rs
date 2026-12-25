// Run against the source tree so every supported vehicle definition is checked.
import assert from "node:assert/strict";
import { readdir, readFile } from "node:fs/promises";
import { dirname, join } from "node:path";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
assert.deepEqual(WebAssembly.Module.imports(wasm), []);

const root = "data/vehicle";
const engines = [], transmissions = [], brakes = [], wheels = [], tires = [], suspensions = [];
const racks = [], pitmanArms = [], wishbones = [], doubleWishbones = [];
const struts = [], multiLinks = [], singleWishbones = [], leafAxles = [], guidedAxles = [];
const solidAxles = [], truckAxles = [], saeAxles = [], genericAxles = [], primaxxAxles = [];
const guidedTemplate = /^(?:ToeBar)?(?:PushPipe|RigidPanhard|DeDion)Axle$/;
const chassisFiles = [], rotaryArms = [], threeLinks = [], semiArms = [], antirollBars = [];
for (const file of (await readdir(root, { recursive: true })).sort()) {
    if (!file.endsWith(".json")) continue;
    const text = await readFile(join(root, file), "utf8");
    // Use just the template for discovery. Some files contain line comments.
    const template = text.match(/"Template"\s*:\s*"([^"]+)"/)?.[1];
    const part = { file, text, template };
    if (["RigidChassis", "RigidChassisRear"].includes(template)) chassisFiles.push(part);
    if (template === "RackPinion") racks.push(part);
    if (template === "RotaryArm") rotaryArms.push(part);
    if (template === "SemiTrailingArm") semiArms.push(part);
    if (["ToeBarLeafspringAxle", "LeafspringAxle"].includes(template)) leafAxles.push(part);
    if (["SAEToeBarLeafspringAxle", "SAELeafspringAxle"].includes(template)) saeAxles.push(part);
    if (template === "GenericWheeledSuspension") genericAxles.push(part);
    if (template === "HendricksonPRIMAXX") primaxxAxles.push(part);
    if (guidedTemplate.test(template)) guidedAxles.push(part);
    if (template === "SolidAxle") solidAxles.push(part);
    if (["SolidThreeLinkAxle", "SolidBellcrankThreeLinkAxle"].includes(template)) truckAxles.push(part);
    if (template === "SingleWishbone") singleWishbones.push(part);
    if (template === "MacPhersonStrut") struts.push(part);
    if (template === "MultiLink") multiLinks.push(part);
    if (template === "ThreeLinkIRS") threeLinks.push(part);
    if (template === "AntirollBarRSD") antirollBars.push(part);
    if (template === "PitmanArm") pitmanArms.push(part);
    if (template === "DoubleWishboneReduced") wishbones.push(part);
    if (template === "DoubleWishbone") doubleWishbones.push(part);
    if (["RigidSuspension", "RigidPinnedAxle"].includes(template)) suspensions.push(part);
    if (template === "Wheel") wheels.push(part);
    if (template === "FialaTire") tires.push(part);
    if (template === "EngineShafts") engines.push(part);
    if (["AutomaticTransmissionShafts", "ManualTransmissionShafts"].includes(template)) transmissions.push(part);
    if (/^(Track)?Brake(Simple|Shafts)$/.test(template)) brakes.push(part);
}
assert.ok(suspensions.length >= 4 && semiArms.length >= 2);
assert.ok(rotaryArms.length >= 9 && threeLinks.length >= 3 && antirollBars.length >= 3);
assert.ok(doubleWishbones.length >= 18);
assert.ok(struts.length >= 1 && multiLinks.length >= 3 && singleWishbones.length >= 1);
assert.ok(leafAxles.length >= 8);
assert.equal(new Set(saeAxles.map(a => a.template)).size, 2);
assert.ok(genericAxles.length >= 2 && primaxxAxles.length >= 1);
assert.ok(solidAxles.some(a => a.file === join("generic", "suspension", "SolidAxle.json")));
assert.ok(truckAxles.length >= 9);
assert.equal(new Set(guidedAxles.map(a => a.template)).size, 6);
assert.ok(racks.length >= 7 && wishbones.length >= 2);
assert.ok(pitmanArms.length >= 6);
assert.ok(wheels.length >= 19 && tires.length >= 3);
assert.ok(engines.length >= 9 && transmissions.length >= 10 && brakes.length >= 45);
assert.ok(chassisFiles.length >= 31);

let contactCount = 0;
for (const { file, text, template } of chassisFiles) {
    const world = await createSystem(wasm); world.setSpringDamper(); world.setJointSolver("psor");
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    if (spec.Contact) {
        contactCount++;
        const before = world.checkpoint();
        assert.throws(() => world.addChassis(text), RangeError, file);
        assert.deepEqual(world.checkpoint(), before, file);
    }
    const { body, reference, driver, front, rear } = world.addChassis(text, { omitContact: !!spec.Contact });
    assert.equal(body, 0, file);
    const mass = spec.Components.reduce((sum, c) => sum + (c.Void ? -c.Mass : c.Mass), 0);
    assert.ok(Math.abs(world.massProperties().mass - mass) < 1e-8, file);
    // At the identity mount, transforming each body-local point recovers the JSON coordinates.
    const point = (local, expected) => {
        const actual = world.pointToWorld(body, local);
        expected.forEach((v, i) => assert.ok(Math.abs(actual[i] - v) < 1e-8, file));
    };
    point(reference.position, [0, 0, 0]);
    point(rear, spec["Rear Connector Location"] ?? [0, 0, 0]);
    if (template === "RigidChassisRear") {
        assert.equal(driver, null, file);
        point(front, spec["Front Connector Location"]);
    } else {
        assert.equal(front, null, file);
        point(driver.position, spec["Driver Position"].Location);
    }
}
assert.ok(contactCount >= 5);

const gator = "gator/json/Gator_Vehicle.json";
const bus = "citybus/vehicle/CityBus_Vehicle.json";
const primaxx = "generic/vehicle/Vehicle_HendricksonPRIMAXX.json";
const manifests = [
    ...["", "_4WD", "_balanced", "_bushings", "_mapShock", "_replica"].map(s => `hmmwv/vehicle/HMMWV_Vehicle${s}.json`),
    ...["DoubleWishbones", "RigidPinnedAxle", "RigidSuspension", "DoubleWishbones_ARB", "ThreeLinkIRS",
        "SemiTrailingArm", "MacPhersonStruts", "MultiLinks", "SolidAxles"].map(s => `generic/vehicle/Vehicle_${s}.json`),
    primaxx, "uaz/vehicle/UAZBUS_Vehicle.json", "uaz/vehicle/UAZ469_Vehicle.json", bus,
    "uaz/vehicle/UAZBUS_SAEVehicle.json", "uaz/vehicle/UAZBUS_SAEVehicle_replica.json",
    "uaz/vehicle/UAZBUS_VehicleT.json", "gclass/vehicle/G500_Vehicle.json", "duro/vehicle/duro_vehicle.json",
    "VW_microbus/json/van_Vehicle.json", "articulated_chassis/ACV_Vehicle.json", gator,
    "fmi/wheeled_vehicle/Vehicle.json", "fmi/wheeled_vehicle_ptrain/Vehicle.json",
    "Nissan_Patrol/json/suv_Vehicle.json", "audi/json/audi_Vehicle.json", "sedan/vehicle/Sedan_Vehicle.json",
];
async function vehicleParts(file) {
    const text = await readFile(join(root, file), "utf8");
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    // The FMI catalogs live beside their manifests. Keep keys exactly as written.
    const folder = file.startsWith("fmi/") ? join(root, dirname(file)) : root;
    const parts = Object.create(null);
    for (const part of [spec.Chassis, ...(spec["Rear Chassis"] ?? []), ...(spec.Subchassis ?? []),
                        ...spec.Axles, ...(spec["Steering Subsystems"] ?? []), spec.Driveline]) {
        for (const [key, name] of Object.entries(part)) {
            if (key.endsWith("Input File")) parts[name] ??= await readFile(join(folder, name), "utf8");
        }
    }
    return { text, spec, parts };
}
// Both chassis use a single OBJ in reference-frame coordinates. Requiring
// an exact part key also keeps untrusted JSON from initiating file reads.
async function loadCollisionPart(sim, add, text, spec, parts) {
    const chassis = JSON.parse(parts[spec.Chassis["Input File"]].replace(/\/\/.*$/gm, ""));
    const key = chassis.Contact.Shapes[0].Filename;
    const before = sim.checkpoint();
    assert.throws(() => add(text, parts), RangeError);
    assert.throws(() => add(text, parts, { omitContact: 1 }), RangeError);
    assert.throws(() => add(text, { ...parts, [key]: "f 1 2 3" }), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
    const omitted = await createShaftCoupledSystem(wasm);
    const method = spec.Axles.length === 2 ? "addWheeledVehicle" : "addXwdVehicle";
    omitted[method](text, parts, { omitContact: true });
    parts[key] = await readFile(join("data", key), "utf8");
}

async function probeChassis(sim, id, point, recess) {
    const restored = await createShaftCoupledSystem(wasm);
    restored.restore(sim.checkpoint());
    assert.deepEqual(restored.checkpoint(), sim.checkpoint());
    const { world } = restored;
    // The analytic contact of the probe sphere with the chassis mesh, as the native chassis test.
    world.setMeshContactMode("auto");
    const gap = world.addBody({ radius: 0.01, position: recess });
    const probe = world.addBody({ radius: 0.01, position: point });
    const hits = world.contacts();
    assert.ok(hits.some(h => h.a === id && h.b === probe && h.depth < -0.00999));
    assert.ok(!hits.some(h => h.a === id && h.b === gap));
}

for (const file of manifests) {
    const { text, spec, parts } = await vehicleParts(file);
    const part = name => JSON.parse(parts[name].replace(/\/\/.*$/gm, ""));
    const arm = spec["Steering Subsystems"]?.[0];
    const steeringSpec = arm && part(arm["Input File"]);
    const rotary = steeringSpec?.Template === "RotaryArm";
    const replica = file.endsWith("_replica.json");
    const sae = file.includes("SAEVehicle");
    const checkSteering = replica || sae || file === primaxx;
    const brakeSpecs = spec.Axles.flatMap(axle =>
        ["Left", "Right"].map(side => part(axle[side + " Brake Input File"])));
    const sim = await createShaftCoupledSystem(wasm);
    const { world, train } = sim;
    world.setJointSolver("bb");
    world.addBody({ fixed: true });
    train.addShaft({ inertia: 1 });
    const options = {};
    if (checkSteering) {
        const before = sim.checkpoint();
        for (const key of new Set(spec.Axles.map(axle => axle["Suspension Input File"]))) {
            assert.throws(() => sim.addWheeledVehicle(text, { ...parts, [key]: "{}" }), RangeError, file);
            assert.deepEqual(sim.checkpoint(), before, file);
        }
        options.spin = [1, 2, 3, 4];
    }
    const articulated = !!spec["Rear Chassis"];
    if (articulated) {
        const before = sim.checkpoint();
        // Defaults use each suspension's own coordinates, even on a rear chassis.
        const defaults = structuredClone(spec);
        delete defaults.Wheelbase;
        delete defaults.Axles[0]["Chassis Index"];
        for (const axle of defaults.Axles) axle["Steering Index"] = -1;
        const temporary = await createShaftCoupledSystem(wasm);
        const car = temporary.addWheeledVehicle(JSON.stringify(defaults), parts);
        assert.equal(car.wheelbase, 1);
        assert.equal(car.steering.link, car.rearChassis.body);
        const connector = spec["Rear Chassis"][0]["Connector Input File"];
        const bad = structuredClone(spec);
        bad.Axles[1]["Chassis Index"] = 1;
        assert.throws(() => sim.addWheeledVehicle(text, { ...parts, [connector]: "{}" }), RangeError);
        assert.throws(() => sim.addWheeledVehicle(JSON.stringify(bad), parts), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
        options.position = [2, 3, 0.4];
    }
    const van = file.startsWith("VW_microbus/");
    if (van) await loadCollisionPart(sim, sim.addWheeledVehicle, text, spec, parts);
    if (file === manifests[0]) {
        const before = sim.checkpoint();
        const missing = { ...parts };
        delete missing[spec.Chassis["Input File"]];
        for (const args of [[text, missing], [text, Object.create(parts)], ["{}", parts],
            [text, { ...parts, "bad\0name": "{}" }], [text, parts, { spin: [0, 0, 0, NaN] }],
            [text, parts, { tire: "{}" }], [text, parts, { rotation: [0, 0, 0, 0] }]]) {
            assert.throws(() => sim.addWheeledVehicle(...args), RangeError);
            assert.deepEqual(sim.checkpoint(), before);
        }
        options.position = [2, 3, 0.466];
        options.tire = await readFile(join(root, "hmmwv/tire/HMMWV_FialaTire.json"), "utf8");
    }
    if (articulated || file === manifests[0]) {
        options.rotation = [Math.SQRT1_2, 0, 0, Math.SQRT1_2];
        options.speed = 1;
        options.spin = [1, 2, 3, 4];
    }
    if (brakeSpecs.some(b => b.Template === "BrakeShafts")) options.spin = [4, 4, 4, 4];
    if (file === bus) {
        const before = sim.checkpoint();
        const mixed = structuredClone(spec);
        mixed.Axles[1]["Right Wheel Input File"] = spec.Axles[0]["Right Wheel Input File"];
        assert.throws(() => sim.addWheeledVehicle(JSON.stringify(mixed), parts), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
        options.spin = [1, 2, 3, 4];
    }
    const model = sim.addWheeledVehicle(text, parts, options);
    const { chassis, steering, front, rear, wheels, brakes, line, wheelbase, driven } = model;
    assert.equal(chassis.body, 1, file);
    if (van) await probeChassis(sim, chassis.body, [0.228544, -0.788628, 1.672509], [-1.1, 0.975, 1.4]);
    assert.deepEqual(model.bars.map(Boolean), spec.Axles.map(a => !!a["Antirollbar Input File"]), file);
    for (const bar of model.bars.filter(Boolean)) {
        assert.equal(new Set([...bar.hinges, ...bar.droplinks]).size, 4, file);
        for (const id of bar.arms) assert.ok(world.state(id).position.every(Number.isFinite), file);
    }
    for (const axle of [front, rear]) {
        if (file.includes("SolidAxles")) checkSolidAxle(world, axle, file);
        if (file.includes("MacPhersonStruts")) assert.equal(axle.cylinders.length, 2, file);
        if (file.includes("MultiLinks")) assert.equal(axle.universals.flat().length, 4, file);
    }
    if (file === gator) {
        assert.deepEqual(driven, [1]);
        assert.equal(front.kingpins.length, 2);
        assert.equal(front.track, 1.12);
    }
    if (brakeSpecs.every(b => b.Template === "BrakeShafts")) {
        for (const field of ["clutch", "shaft", "coupling"]) {
            assert.equal(new Set(brakes.map(brake => brake[field])).size, 4);
        }
    }
    if (file === primaxx) {
        for (const [i, axle] of [front, rear].entries()) {
            checkPrimaxx(world, axle, spec.Axles[i]["Suspension Location"], file);
        }
    }
    if (replica || sae) {
        const [a, b] = spec.Axles;
        const first = part(a["Suspension Input File"]);
        if (replica) checkGenericAxle(world, front, first, a["Suspension Location"], file);
        else checkSaeAxle(world, front, first, file);
        if (sae) checkSaeAxle(world, rear, part(b["Suspension Input File"]), file);
    }
    if (rotary) {
        const [frontSpec, rearSpec] = spec.Axles.map(a => part(a["Suspension Input File"]));
        if (!replica) assert.equal(front.steering.actuated, Number(frontSpec.Knuckle["Location Draglink"][1] < 0), file);
        assert.equal(rear.steering, null);
        if (guidedTemplate.test(frontSpec.Template)) {
            checkGuidance(world, front, frontSpec.Template, file);
            checkGuidance(world, rear, rearSpec.Template, file);
        }
        const pivot = world.pointToWorld(steering.link, steering.draglink);
        steeringSpec["Pitman Arm"]["Point to Draglink"].forEach((v, i) => {
            assert.ok(Math.abs(pivot[i] - arm.Location[i] - v) < 1e-10, file);
        });
    }
    if (file === bus) {
        assert.equal(model.outerWheels[0], null);
        const outside = model.outerWheels[1];
        assert.equal(new Set([...wheels, ...outside]).size, 6);
        for (const [i, id] of outside.entries()) {
            const a = world.wheelState(wheels[i + 2]), b = world.wheelState(id);
            const gap = (i ? -1 : 1) * spec.Axles[1]["Wheel Separation"];
            assert.ok(Math.abs(b.position[1] - a.position[1] - gap) < 1e-10);
            assert.equal(b.omega, a.omega);
        }
    } else {
        assert.deepEqual(model.outerWheels, [null, null]);
    }
    if (file.includes("ThreeLinkIRS")) assert.equal(rear.balls.flat().length, 6, file);
    if (file.includes("SemiTrailingArm") || van) assert.equal(rear.hinges.length, 2, file);
    assert.ok(Math.abs(world.state(chassis.body).velocity[1] - (options.speed ?? 0)) < 1e-9, file);
    assert.deepEqual(driven, spec.Driveline["Suspension Indexes"], file);
    assert.equal(wheelbase, spec.Wheelbase, file);
    assert.equal(line.gears.length, driven.length, file);
    assert.equal(new Set(wheels).size, 4, file);
    assert.equal(new Set(brakes).size, 4, file);
    assert.ok(Number.isFinite(train.state(line.drive).speed), file);
    assert.equal(world.steeringState(steering.actuator).input, 0, file);
    for (const [i, id] of wheels.entries()) {
        const axle = i < 2 ? front : rear;
        const state = world.wheelState(id);
        const expected = options.spin?.[i] ?? 0;
        assert.ok(Math.abs(state.omega - expected) < 1e-9, file);
        assert.ok(Math.abs(train.state(axle.shafts[i % 2]).speed + expected) < 1e-9, file);
        if (brakeSpecs[i].Template === "BrakeShafts") {
            train.setModulation(brakes[i].clutch, 0.125);
            assert.equal(sim.brakeLimit(brakes[i]), 0.125 * brakeSpecs[i]["Maximum Torque"], file);
            assert.ok(Number.isFinite(train.state(brakes[i].shaft).speed));
        } else {
            assert.equal(world.brakeState(brakes[i]).modulation, 0, file);
        }
        assert.equal(state.depth > 0, !!options.tire, file);
    }
    if (articulated) {
        const { rearChassis } = model;
        assert.equal(rearChassis.driver, null);
        assert.notEqual(rearChassis.body, chassis.body);
        assert.equal(steering.link, rearChassis.body);
        assert.ok(Number.isInteger(steering.joint) && steering.joint !== steering.actuator);
        const hitch = world.pointToWorld(chassis.body, chassis.rear);
        const mounted = world.pointToWorld(rearChassis.body, rearChassis.front);
        [2, 2, 0.5].forEach((x, i) => {
            assert.ok(Math.abs(hitch[i] - x) < 1e-10);
            assert.ok(Math.abs(mounted[i] - x) < 1e-10);
        });
        // The declared 1 m wheelbase excludes the 2 m between the chassis origins.
        assert.ok(Math.abs(world.state(front.spindles[0]).position[1] - 3.5) < 1e-10);
        assert.ok(Math.abs(world.state(rear.spindles[0]).position[1] - 0.5) < 1e-10);
        assert.ok(Math.abs(world.state(rearChassis.body).velocity[1] - options.speed) < 1e-10);
        world.setSteering(steering.actuator, 0.001);
    } else {
        assert.equal(model.rearChassis, undefined);
    }
    if (rotary || checkSteering) world.setSteering(steering.actuator, 0.0001);
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(sim.checkpoint());
    // Keep the PRIMAXX linkage under load after the initial steering transient.
    const steps = file === primaxx ? 3 : 1;
    for (const system of [sim, replay]) {
        system.train.setTorque(line.drive, 10);
        for (let i = 0; i < steps; i++) {
            assert.doesNotThrow(() => system.step(0.0001), `${file}, step ${i + 1}`);
        }
        // The driveline handle belongs to the system that installed it; the replay is checked by its checkpoint.
        if (system === sim) assert.equal(system.drivelineSpindleTorques(line).length, 2 * driven.length, file);
    }
    if (checkSteering) {
        const { displacement, target } = world.steeringState(steering.actuator);
        const pivot = steeringSpec[rotary ? "Pitman Arm" : "Revolute Joint"];
        assert.ok(Math.abs(target + 0.0001 * pivot["Maximum Angle (deg)"] * Math.PI / 180) < 1e-12, file);
        assert.ok(Math.abs(displacement - target) < 1e-7, file);
        const torques = sim.drivelineSpindleTorques(line);
        assert.ok(torques.every(Number.isFinite) && torques.some(t => Math.abs(t) > 1e-6), file);
    }
    for (const [i, brake] of brakes.entries()) {
        if (brakeSpecs[i].Template === "BrakeShafts") {
            assert.ok(Number.isFinite(sim.reaction(brake.coupling)), file);
            assert.ok(Math.abs(sim.brakeTorque(brake)) <= sim.brakeLimit(brake) + 1e-8, file);
        }
    }
    if (articulated) {
        const yaw = id => {
            const [x, y] = world.directionToWorld(id, [1, 0, 0]);
            return Math.atan2(y, x);
        };
        const relative = yaw(model.rearChassis.body) - yaw(chassis.body);
        // A constant function: one step of 1e-4 s removes at most 2 * 0.6 rad/s of the residual.
        const half = 0.0005 * Math.PI / 6;
        const expected = 2 * Math.min(Math.sin(half) / 1e-4, 0.6) * 1e-4 / Math.cos(half);
        assert.ok(Math.abs(relative + expected) < 1e-8, `: yaw ${relative} expected ${-expected}`);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint(), file);
}

// A steering subsystem can serve one or both front axles. The driveline
// selects its own subset of axles independently of the steering indices.
const multiManifests = [
    "generic/vehicle/Vehicle_ThreeAxles.json",
    "generic/vehicle_multisteer/Vehicle_DualFront_Independent.json",
    "generic/vehicle_multisteer/Vehicle_DualFront_Shared.json",
];
const truck = "truck/json/truck_Vehicle.json";
const xwdManifests = ["MAN/vehicle/MAN_7t_Vehicle_6WD.json", "MAN/vehicle/MAN_10t_Vehicle_8WD.json", truck];
for (const file of [...multiManifests, ...xwdManifests]) {
    const { text, spec, parts } = await vehicleParts(file);
    const sim = await createShaftCoupledSystem(wasm);
    const { world, train } = sim;
    const xwd = xwdManifests.includes(file);
    const add = xwd ? sim.addXwdVehicle : sim.addMultiAxleVehicle;
    if (file === truck) await loadCollisionPart(sim, add, text, spec, parts);
    world.setJointSolver("bb");
    world.addBody({ fixed: true });
    train.addShaft({ inertia: 1 });
    const before = sim.checkpoint();
    const badSteering = structuredClone(spec);
    badSteering.Axles[1]["Steering Index"] = spec["Steering Subsystems"].length;
    const badDrive = structuredClone(spec);
    badDrive.Driveline["Suspension Indexes"][0] = spec.Axles.length;
    const spin = Array.from({ length: 2 * spec.Axles.length }, (_, i) => i + 1);
    if (xwd) assert.throws(() => sim.addMultiAxleVehicle(text, parts), RangeError, file);
    for (const [input, options] of [[JSON.stringify(badSteering), {}], [JSON.stringify(badDrive), {}],
        [text, { spin: spin.slice(0, 4) }], [text, { spin: spin.with(-1, NaN) }]]) {
        assert.throws(() => add(input, parts, options), RangeError, file);
        assert.deepEqual(sim.checkpoint(), before, file);
    }

    const car = add(text, parts, { spin });
    if (file === truck) await probeChassis(sim, car.chassis.body, [-0.789406, -1.663773, 3.336045], [-0.4, 0, 3.7]);
    const { axles, steering, driven, wheels, brakes, line } = car;
    assert.equal(car.chassis.body, 1, file);
    assert.equal(car.wheelbase, spec.Wheelbase, file);
    assert.deepEqual(driven, spec.Driveline["Suspension Indexes"], file);
    assert.equal(steering.length, spec["Steering Subsystems"].length, file);
    assert.equal(new Set(steering.map(s => s.actuator)).size, steering.length, file);
    assert.deepEqual(car.steeringIndices, spec.Axles.map(a => a["Steering Index"] ?? null), file);
    assert.deepEqual(car.outerWheels, spec.Axles.map(() => null), file);
    assert.deepEqual(car.bars, spec.Axles.map(() => null), file);
    assert.equal(axles.length, spec.Axles.length, file);
    assert.equal(new Set(wheels).size, spin.length, file);
    assert.equal(new Set(brakes).size, spin.length, file);
    for (const [i, axle] of axles.entries()) {
        const mount = spec.Axles[i];
        const suspension = JSON.parse(parts[mount["Suspension Input File"]]);
        if (xwd) checkTruckAxle(world, axle, suspension, file);
        else if (suspension.Template === "SolidAxle") checkSolidAxle(world, axle, file);
        else assert.equal(axle.cylinders.length, 2, file);
        const [x, y, z] = suspension.Spindle.COM;
        for (const [side, sign] of [1, -1].entries()) {
            const k = 2 * i + side;
            const state = world.wheelState(wheels[k]);
            const center = [x, sign * y, z].map((v, j) => mount["Suspension Location"][j] + v);
            center.forEach((v, j) => assert.ok(Math.abs(state.position[j] - v) < 1e-9, file));
            assert.ok(Math.abs(state.omega - spin[k]) < 1e-9, file);
            assert.ok(Math.abs(train.state(axle.shafts[side]).speed + spin[k]) < 1e-9, file);
            assert.equal(world.brakeState(brakes[k]).modulation, 0, file);
        }
    }

    if (xwd) checkXwdDrive(sim, car, spin, file);
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) {
        if (!xwd) system.train.setTorque(line.drive, 10);
        system.world.setBraking(brakes.at(-1), 0.01);
        steering.forEach(({ actuator }, i) => system.world.setSteering(actuator, i ? -0.0001 : 0.0001));
        system.step(0.0001);
        assert.equal(system.world.brakeState(brakes.at(-1)).modulation, 0.01, file);
        if (xwd || system !== sim) continue;
        const torques = system.drivelineSpindleTorques(line);
        assert.equal(torques.length, 2 * driven.length, file);
        assert.ok(torques.every(Number.isFinite) && torques.some(t => Math.abs(t) > 1e-6), file);
    }
    for (const [i, { actuator }] of steering.entries()) {
        const { target, displacement } = world.steeringState(actuator);
        const arm = parts[spec["Steering Subsystems"][i]["Input File"]];
        const input = JSON.parse(arm.replace(/\/\/.*$/gm, ""));
        const joint = input.Pinion ?? input["Revolute Joint"] ?? input["Pitman Arm"];
        const angle = joint["Maximum Angle (deg)"] * Math.PI / 180;
        const expected = (i ? 0.0001 : -0.0001) * angle * (input.Pinion?.Radius ?? 1);
        assert.ok(Math.abs(target - expected) < 1e-12, file);
        assert.ok(Math.abs(displacement - target) < 1e-7, file);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint(), file);
}

function checkXwdDrive(sim, { line, axles, driven }, spin, file) {
    const shafts = driven.flatMap(i => axles[i].shafts);
    assert.deepEqual(line, { axles: shafts, bias: 2 }, file);
    // Preserve a pre-existing load on the undriven front axle of the 6x4.
    if (file === truck) sim.train.setTorque(axles[0].shafts[0], 17);
    const before = sim.checkpoint();
    // Each axle gets 3 Nm. Its slower left wheel gets twice the torque.
    const split = sim.applyXwdDrive(line, 3 * driven.length);
    const speed = -driven.reduce((sum, i) => sum + spin[2 * i] + spin[2 * i + 1], 0) / shafts.length;
    assert.ok(Math.abs(split.speed - speed) < 1e-12, file);
    assert.deepEqual(split.torques, driven.flatMap(() => [2, 1]), file);
    const loaded = sim.checkpoint();
    for (const bad of [null, { ...line, bias: 0 }, { ...line, axles: [] },
                       { ...line, axles: shafts.slice(1) }, { ...line, axles: shafts.with(-1, shafts[0]) },
                       { ...line, axles: shafts.with(-1, 9999) }]) {
        assert.throws(() => sim.applyXwdDrive(bad, 20), RangeError, file);
        assert.throws(() => sim.releaseXwdDrive(bad), RangeError, file);
    }
    assert.throws(() => sim.applyXwdDrive(line, NaN), RangeError, file);
    assert.deepEqual(sim.checkpoint(), loaded, file);
    sim.releaseXwdDrive(line);
    assert.deepEqual(sim.checkpoint(), before, file);
    shafts.forEach((id, i) => sim.train.setTorque(id, -split.torques[i]));
    assert.deepEqual(sim.checkpoint(), loaded, file);
    assert.deepEqual(sim.applyXwdDrive(line, 0).torques, shafts.map(() => 0), file);
    sim.applyXwdDrive(line, 3 * driven.length);
    assert.deepEqual(sim.checkpoint(), loaded, file);
}

// Repeat the rear solid axle and drive two nonadjacent axles.
{
    const { spec, parts } = await vehicleParts(multiManifests[1]);
    spec.Axles.push(structuredClone(spec.Axles[2]));
    spec.Axles[3]["Suspension Location"][0] = -5;
    const drive = "generic/driveline/Driveline4WD.json";
    spec.Driveline = { "Input File": drive, "Suspension Indexes": [1, 3] };
    parts[drive] = await readFile(join(root, drive), "utf8");
    const sim = await createShaftCoupledSystem(wasm);
    sim.world.setJointSolver("bb");
    const car = sim.addMultiAxleVehicle(JSON.stringify(spec), parts);
    assert.deepEqual(car.driven, [1, 3]);
    assert.equal(car.wheels.length, 8);
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) {
        system.world.setSteering(car.steering[0].actuator, 0.0001);
        system.step(0.0001);
        assert.equal(system.world.time, 0.0001);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

// Count this separately because both shipped rear spindles have singular inertia.
const walkingBeam = "mtv/vehicle/MTV_Vehicle_WalkingBeam.json";
{
    const { text, spec, parts } = await vehicleParts(walkingBeam);
    Object.freeze(parts);
    const sim = await createShaftCoupledSystem(wasm);
    const { world, train } = sim;
    world.setJointSolver("bb");
    world.addBody({ fixed: true });
    train.addShaft({ inertia: 1 });
    const before = sim.checkpoint();
    // MTV_Solid3LinkAxle1.cpp and MTV_Solid3LinkAxle2.cpp use the same inertia.
    const rearSpindleInertia = [0.2700752, 0.4822912, 0.2700752];
    const correction = { rearSpindleInertia };
    const reject = (options, manifest = text, catalog = parts) => {
        assert.throws(() => sim.addWalkingBeamVehicle(manifest, catalog, options), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    };
    reject();
    for (const value of [null, [1, 2], [0, 1, 0], [1, -1, 1], [1, 1, NaN]]) {
        reject({ rearSpindleInertia: value });
    }
    reject({ ...correction, omitContact: true });
    reject({ ...correction, spin: [1, 2, 3, 4] });
    reject({ ...correction, spin: [1, 2, 3, 4, 5, Infinity] });
    const mixed = structuredClone(spec);
    mixed.Axles[2]["Subchassis Index"] = -1;
    reject(correction, JSON.stringify(mixed));
    const ordinary = await vehicleParts(multiManifests[0]);
    reject({}, ordinary.text, ordinary.parts);
    const missing = { ...parts };
    delete missing[spec.Subchassis[0]["Input File"]];
    reject(correction, text, missing);
    const corrected = { ...parts };
    for (const axle of spec.Axles.slice(1)) {
        const key = axle["Suspension Input File"];
        const original = JSON.parse(parts[key]);
        assert.deepEqual(original.Spindle.Inertia, [0, 1.035, 0]);
        original.Spindle.Inertia = rearSpindleInertia;
        corrected[key] = JSON.stringify(original);
        // The override must never silently replace a valid spindle.
        reject(correction, text, { ...parts, [key]: corrected[key] });
    }
    assert.throws(() => sim.addMultiAxleVehicle(text, corrected), RangeError);
    assert.deepEqual(sim.checkpoint(), before);

    const spin = [1, 2, 3, 4, 5, 6];
    const pose = { position: [2, 3, 0.7], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2], speed: 2, spin };
    const car = sim.addWalkingBeamVehicle(text, parts, { ...pose, ...correction });
    const { chassis, rearChassis, connector, balancer, steering, axles, wheels, brakes, line } = car;
    const strict = await createShaftCoupledSystem(wasm);
    strict.restore(before);
    strict.addWalkingBeamVehicle(text, corrected, pose);
    assert.deepEqual(strict.checkpoint(), sim.checkpoint());
    assert.equal(car.wheelbase, 4.1);
    assert.deepEqual(car.driven, [1, 2]);
    assert.deepEqual(car.steeringIndices, [0, null, null]);
    assert.deepEqual(car.outerWheels, [null, null, null]);
    assert.deepEqual(car.bars, [null, null, null]);
    assert.equal(new Set(balancer.beams).size, 2);
    assert.equal(new Set(wheels).size, 6);
    assert.equal(new Set(brakes.map(b => b.clutch)).size, 6);
    assert.equal(new Set([connector.joint, ...balancer.hinges, ...balancer.limits]).size, 5);
    assert.equal(axles[0].steering.actuated, 0);
    assert.equal(rearChassis.driver, null);

    // Both chassis have nonzero products of inertia. Check hardpoints in the
    // translated, yawed vehicle frame, independently of the principal axes.
    const point = (actual, x, y, z) => {
        const expected = [2 - y, 3 + x, 0.7 + z];
        expected.forEach((v, i) => assert.ok(Math.abs(actual[i] - v) < 1e-9, `${actual} vs ${expected}`));
    };
    point(world.state(chassis.body).position, -0.6972, 0, 0.6672);
    point(world.state(rearChassis.body).position, -3.4919, 0, 0.8404);
    for (const id of [chassis.body, rearChassis.body, ...balancer.beams]) {
        assert.ok(Math.abs(world.state(id).velocity[1] - pose.speed) < 1e-9);
    }
    point(world.pointToWorld(chassis.body, chassis.rear), -1.85, 0, 0.45);
    point(world.pointToWorld(rearChassis.body, rearChassis.front), -1.85, 0, 0.45);
    point(world.pointToWorld(steering[0].link, steering[0].draglink), 1, 0.708341392, 0.1);
    for (const [i, axle] of axles.entries()) {
        const mount = spec.Axles[i];
        if (i > 0) checkTruckAxle(world, axle, JSON.parse(parts[mount["Suspension Input File"]]), walkingBeam);
        for (const [side, sign] of [1, -1].entries()) {
            const j = i * 2 + side;
            const state = world.wheelState(wheels[j]);
            point(state.position, mount["Suspension Location"][0], sign * (i ? 1.035 : 1.0025), 0);
            assert.ok(Math.abs(state.omega - spin[j]) < 1e-9);
            assert.ok(Math.abs(train.state(axle.shafts[side]).speed + spin[j]) < 1e-9);
        }
    }
    const torsion = () => world.torsionState(connector.torsion);
    assert.deepEqual(torsion().bodies, [chassis.body, rearChassis.body]);
    world.setAngularVelocity(rearChassis.body, [0, 1, 0]);
    assert.ok(Math.abs(torsion().torques[1][1] + 70.85) < 1e-8);
    world.setAngularVelocity(rearChassis.body, [0, 0, 0]);

    // Pitch one beam at a time. Only its own two springs follow the beam,
    // in opposite directions. The shocks stay attached to the rear chassis.
    for (const [side, beam] of balancer.beams.entries()) {
        point(world.state(beam).position, -4.1, side ? -0.529 : 0.529, 0.26);
        world.setAngularVelocity(beam, [-1, 0, 0]);
        for (const [i, axle] of axles.slice(1).entries()) {
            for (const [j, id] of axle.springs.entries()) {
                const expected = j === side ? (i ? 0.7 : -0.7) : 0;
                assert.ok(Math.abs(world.springState(id).velocity - expected) < 1e-9);
                assert.ok(Math.abs(world.springState(axle.shocks[j]).velocity) < 1e-9);
            }
        }
        world.setAngularVelocity(beam, [0, 0, 0]);
    }
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) {
        system.train.setTorque(line.drive, 10);
        system.train.setModulation(brakes[5].clutch, 0.01);
        system.world.setSteering(steering[0].actuator, 0.0001);
        system.step(0.0001);
        assert.equal(system.brakeLimit(brakes[5]), 75);
        if (system !== sim) continue;
        const torques = system.drivelineSpindleTorques(line);
        assert.equal(torques.length, 4);
        assert.ok(torques.every(Number.isFinite) && torques.some(t => Math.abs(t) > 1e-6));
    }
    const { target, displacement } = world.steeringState(steering[0].actuator);
    assert.ok(Math.abs(target + 0.0001 * 22.7 * Math.PI / 180) < 1e-12);
    assert.ok(Math.abs(displacement - target) < 1e-7);
    assert.ok(world.state(axles[2].tube).velocity[2] < 0);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

// Brake handles can differ on each side, even with the same shaft driveline.
{
    const { spec, parts } = await vehicleParts(gator);
    const hub = "generic/brake/BrakeSimple.json";
    spec.Axles[0]["Left Brake Input File"] = hub;
    spec.Axles[1]["Right Brake Input File"] = hub;
    const mixed = JSON.stringify(spec);
    const sim = await createShaftCoupledSystem(wasm);
    const before = sim.checkpoint();
    assert.throws(() => sim.addWheeledVehicle(mixed, parts), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
    parts[hub] = await readFile(join(root, hub), "utf8");
    const { brakes } = sim.addWheeledVehicle(mixed, parts);
    assert.deepEqual(brakes.map(Number.isInteger), [true, false, false, true]);
    sim.world.setBraking(brakes[0], 0.25);
    sim.train.setModulation(brakes[1].clutch, 0.5);
    assert.equal(sim.world.brakeState(brakes[0]).modulation, 0.25);
    assert.equal(sim.brakeLimit(brakes[1]), 400);
    assert.equal(sim.brakeLimit(brakes[2]), 0);
    assert.equal(sim.world.brakeState(brakes[3]).modulation, 0);
}

const man5t = "MAN/vehicle/MAN_5t_Vehicle_4WD.json";
const simpleManifests = ["Polaris/Polaris.json", "hmmwv/vehicle/HMMWV_Vehicle_simple.json", man5t];
for (const file of simpleManifests) {
    const { text, spec, parts } = await vehicleParts(file);
    const sim = await createShaftCoupledSystem(wasm);
    const { world, train } = sim;
    world.setJointSolver("bb");
    world.addBody({ fixed: true });
    train.addShaft({ inertia: 1 });
    const initial = sim.checkpoint();
    assert.throws(() => sim.addSimpleVehicle(text, {}), RangeError);
    assert.throws(() => sim.addWheeledVehicle(text, parts), RangeError);
    assert.deepEqual(sim.checkpoint(), initial);
    const vehicle = sim.addSimpleVehicle(text, parts, { spin: [1, 2, 3, 4] });
    const { front, rear, line, brakes, bars, wheels, wheelbase } = vehicle;
    assert.deepEqual(vehicle.driven, [0, 1], file);
    assert.deepEqual(line, { axles: [...front.shafts, ...rear.shafts], frontFraction: file === man5t ? 0.33 : 0.5,
        ratios: [0.25, 0.25], biases: [2, 2] }, file);
    if (file === man5t) {
        for (const [i, axle] of [front, rear].entries()) {
            checkTruckAxle(world, axle, JSON.parse(parts[spec.Axles[i]["Suspension Input File"]]), file);
        }
    }
    if (file.startsWith("Polaris/")) {
        // The inferred wheelbase uses suspension origins. The rear offset is in the spindle data.
        assert.equal(wheelbase, 0);
        const [xFront, xRear] = [0, 2].map(i => world.wheelState(wheels[i]).position[0]);
        assert.ok(Math.abs(xFront - xRear - 2.71526) < 1e-9);
        assert.deepEqual(bars.map(Boolean), [false, true]);
        for (const brake of brakes) {
            train.setModulation(brake.clutch, 0.1);
            assert.equal(sim.brakeLimit(brake), 200);
            assert.ok(Number.isFinite(train.state(brake.shaft).speed));
        }
    } else {
        assert.equal(wheelbase, spec.Wheelbase);
        for (const id of brakes) assert.equal(world.brakeState(id).modulation, 0);
    }
    const before = sim.checkpoint();
    for (const bad of [null, { ...line, axles: [1, 1, 2, 3] }, { ...line, ratios: [1] },
                       { ...line, biases: [Infinity, 2] }, { ...line, frontFraction: 2 }]) {
        assert.throws(() => sim.applySimpleTorque(bad, 20), RangeError);
        assert.throws(() => sim.releaseSimpleTorque(bad), RangeError);
    }
    assert.throws(() => sim.applySimpleTorque(line, NaN), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
    const split = sim.simpleDriveline(line.axles, 20, parts[spec.Driveline["Input File"]]);
    assert.deepEqual(sim.applySimpleTorque(line, 20), split);
    assert.ok(Math.abs(split.speed + (file === man5t ? 0.71 : 0.625)) < 1e-12, file);
    const loaded = sim.checkpoint();
    assert.notDeepEqual(loaded, before);
    assert.deepEqual(sim.applySimpleTorque(line, -19), { speed: split.speed, torques: null });
    assert.deepEqual(sim.checkpoint(), loaded);
    sim.releaseSimpleTorque(line);
    assert.deepEqual(sim.checkpoint(), before);
    // Spindle torques have the opposite sign from the corresponding shaft loads.
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(loaded);
    line.axles.forEach((shaft, i) => train.setTorque(shaft, -split.torques[i]));
    for (const system of [sim, replay]) {
        if (file === man5t) {
            system.world.setSteering(vehicle.steering.actuator, 0.0001);
            system.world.setBraking(brakes[3], 0.01);
        }
        system.step(0.0001);
    }
    if (file === man5t) {
        const { displacement, target } = world.steeringState(vehicle.steering.actuator);
        assert.ok(target < 0 && Math.abs(displacement - target) < 1e-7, file);
        assert.equal(world.brakeState(brakes[3]).modulation, 0.01, file);
    }
    for (const brake of brakes) {
        if (typeof brake !== "number") assert.ok(Number.isFinite(sim.reaction(brake.coupling)));
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint(), file);
}

// These combinations test assembly and deterministic restore, independent of
// which engine and transmission a particular vehicle uses in service.
for (const engine of engines) {
    for (const box of transmissions) {
        const system = await createShaftCoupledSystem(wasm);
        const chassis = system.world.addBody({ fixed: true });
        const drive = system.train.addShaft({ inertia: 5 });
        const power = system.addShaftPowertrain(chassis, drive, engine.text, box.text);
        system.controlShaftPowertrain(power, 0.5, box.template.startsWith("Manual") ? 1 : "auto");
        for (let i = 0; i < 40; i++) system.step(0.001);
        const replay = await createShaftCoupledSystem(wasm);
        replay.restore(system.checkpoint());
        replay.step(0.001);
        system.step(0.001);
        assert.deepEqual(replay.checkpoint(), system.checkpoint(), engine.file + " with " + box.file);
    }
}

for (const { file, text, template } of brakes) {
    if (template.endsWith("Simple")) {
        const world = await createSystem(wasm, [0, 0, 0]); world.setSpringDamper(); world.setJointSolver("psor");
        const mount = world.addBody({ fixed: true });
        const wheel = world.addBody({ mass: 1 });
        world.setAngularVelocity(wheel, [0, 40, 0]);
        const hub = world.addRevolute(mount, wheel, [0, 0, 0], [0, 1, 0]);
        const brake = world.addSimpleBrake(hub, text);
        world.setBraking(brake, 0.1);
        world.step(0.001);
        assert.ok(world.driveReaction(brake) < 0, file);
    } else {
        const system = await createShaftCoupledSystem(wasm);
        const mount = system.world.addBody({ fixed: true });
        const axle = system.train.addShaft({ inertia: 1, speed: 40 });
        const brake = system.addBrake(mount, axle, text);
        system.train.setModulation(brake.clutch, 0.1);
        system.step(0.001);
        assert.ok(system.train.state(axle).speed < 40, file);
    }
}

for (const { file, text, template } of suspensions) {
    const system = await createShaftCoupledSystem(wasm);
    const base = system.world.addBody({ fixed: true });
    const axle = system.addRigidAxle(base, text, [0.2, 0, 0], [10, 12]);
    assert.equal(axle.tube !== null, template === "RigidPinnedAxle", file);
    const [left, right] = axle.spindles.map(id => system.world.state(id));
    assert.equal(left.position[1] - right.position[1], axle.track, file);
    system.train.setTorque(axle.shafts[0], -20);
    system.step(0.001);
    assert.ok(system.world.state(axle.spindles[0]).angularVelocity[1] > 10, file);
}

for (const { file, text } of racks) {
    const world = await createSystem(wasm, [0, 0, 0]); world.setSpringDamper(); world.setJointSolver("psor");
    const chassis = world.addBody({ fixed: true });
    const rack = world.addSteering(chassis, text);
    const { Pinion: pinion } = JSON.parse(text);
    // CityBus reverses the direction of travel with a negative pinion radius.
    const input = 0.5;
    const travel = -input * pinion.Radius * pinion["Maximum Angle (deg)"] * Math.PI / 180;
    const start = world.state(rack.link).position[1];
    world.setSteering(rack.actuator, input);
    world.step(0.125);
    const { target, displacement } = world.steeringState(rack.actuator);
    assert.ok(Math.abs(target - travel) < 1e-12, file);
    assert.ok(Math.abs(displacement - travel) < 1e-12, file);
    assert.ok(Math.abs(world.state(rack.link).position[1] - start - travel) < 1e-12, file);
}

for (const { file, text } of pitmanArms) {
    const world = await createSystem(wasm); world.setSpringDamper(); world.setJointSolver("psor");
    const chassis = world.addBody({ fixed: true });
    const { arm, actuator } = world.addPitmanArm(chassis, text);
    const angle = JSON.parse(text)["Revolute Joint"]["Maximum Angle (deg)"] * Math.PI / 180;
    // Chrono commands chassis relative to arm, so the arm rotates in the opposite direction.
    const input = 0.01;
    world.setSteering(actuator, input);
    world.step(0.01);
    const { target, displacement, velocity } = world.steeringState(actuator);
    assert.ok(Math.abs(target + input * angle) < 1e-12, file);
    assert.ok(Math.abs(displacement - target) < 1e-7, file);
    // The motor of a ChLinkMotorRotationAngle removes the residual through the sine of its half angle: speed = 2 tan(target / 2) / dt from rest.
    assert.ok(Math.abs(velocity - 2 * Math.tan(target / 2) / 0.01) < 1e-9, file);
    const [x, y] = world.directionToWorld(arm, [1, 0, 0]);
    assert.ok(Math.abs(Math.atan2(y, x) - target) < 1e-7, file);
}

for (const { file, text } of rotaryArms) {
    const world = await createSystem(wasm); world.setSpringDamper(); world.setJointSolver("psor");
    const chassis = world.addBody({ fixed: true });
    const { link, hinge, actuator, draglink } = world.addRotaryArm(chassis, text);
    assert.notEqual(hinge, actuator, file);
    const arm = JSON.parse(text.replace(/\/\/.*$/gm, ""))["Pitman Arm"];
    const point = world.pointToWorld(link, draglink);
    arm["Point to Draglink"].forEach((x, i) => assert.ok(Math.abs(point[i] - x) < 1e-10, file));
    world.setSteering(actuator, 0.01);
    world.step(0.01);
    const { target, displacement, velocity } = world.steeringState(actuator);
    assert.ok(Math.abs(target + 0.01 * arm["Maximum Angle (deg)"] * Math.PI / 180) < 1e-12, file);
    assert.ok(Math.abs(displacement - target) < 1e-7, file);
    assert.ok(Math.abs(velocity - 2 * Math.tan(target / 2) / 0.01) < 1e-9, file);
}

for (const { file, text, template } of [...threeLinks, ...semiArms]) {
    const system = await createShaftCoupledSystem(wasm);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const three = template === "ThreeLinkIRS";
    const axle = three ? system.addThreeLinkIRS(chassis, text) : system.addSemiTrailingArm(chassis, text);
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    const bodies = [[axle.spindles, spec.Spindle], [axle.arms, spec["Trailing Arm"]]];
    if (three) bodies.push([axle.upper, spec["Upper Link"]], [axle.lower, spec["Lower Link"]]);
    for (const [ids, part] of bodies) {
        const [x, y, z] = part.COM;
        assert.deepEqual(world.state(ids[0]).position, [x, y, z], file);
        assert.deepEqual(world.state(ids[1]).position, [x, -y, z], file);
    }
    checkSprings(world, axle, spec, "Location Arm", file);
}

function checkSprings(world, axle, spec, anchor, file) {
    for (const [ids, part] of [[axle.springs, spec.Spring], [axle.shocks, spec.Shock]]) {
        const length = Math.hypot(...part[anchor].map((x, i) => x - part["Location Chassis"][i]));
        const force = part === spec.Spring ? part["Spring Coefficient"] * (part["Free Length"] - length) : 0;
        for (const id of ids) {
            const state = world.springState(id);
            assert.ok(Math.abs(state.length - length) < 1e-10 && Math.abs(state.force - force) < 1e-7, file);
        }
    }
}

// Verify both the standalone records and the two length-prefixed records in each vehicle.
function checkGuidance(world, axle, template, file) {
    const g = axle.guidance;
    const bodies = [axle.tube, ...axle.spindles];
    const joints = [axle.guide, ...axle.hubs];
    if (template.endsWith("DeDionAxle")) {
        assert.equal(g.kind, "deDion", file);
        bodies.push(g.center, ...g.sides);
        joints.push(g.pivot, ...g.centerBalls, ...g.chassisBalls);
        assert.equal(joints.length, 8, file);
        // The Duro and generic files put the link named Left on the negative Y side.
        const [left, right] = g.sides.map(id => world.state(id).position[1]);
        assert.ok(left < 0 && right > 0, file);
    } else {
        assert.equal(g.kind, "panhard", file);
        bodies.push(g.rod);
        joints.push(...g.balls);
        if (template.endsWith("RigidPanhardAxle")) {
            bodies.push(...g.bar.arms);
            joints.push(...g.bar.hinges, ...g.bar.slides);
            assert.equal(joints.length, 9, file);
            const [left, right] = g.bar.arms.map(id => world.state(id).position[1]);
            assert.ok(left > 0 && right < 0, file);
        } else {
            assert.equal(g.bar, null, file);
            assert.equal(joints.length, 5, file);
        }
    }
    assert.equal(new Set(bodies).size, template.endsWith("PushPipeAxle") ? 4 : 6, file);
    for (const id of bodies) assert.ok(world.state(id).position.every(Number.isFinite), file);
    assert.ok(joints.every(id => Number.isInteger(id) && id >= 0), file);
    assert.equal(new Set(joints).size, joints.length, file);
}

function checkSaeAxle(world, axle, spec, file) {
    const bodies = [axle.tube, ...axle.spindles];
    const joints = [...axle.hubs];
    const torsions = [];
    assert.equal(axle.guide, axle.sides[0].shackleHinge, file);
    for (const [i, side] of axle.sides.entries()) {
        const links = [side.shackle, ...side.leaves, ...side.clamps];
        bodies.push(...links);
        joints.push(side.shackleHinge, ...side.balls, ...side.leafHinges, ...side.clampHinges);
        torsions.push(...side.vertical, ...side.lateral);
        const y = (i ? -1 : 1) * spec.Leafspring["Location Clamp A"][1];
        for (const id of links) assert.ok(Math.abs(world.state(id).position[1] - y) < 1e-10, file);
        // Opposite preload moments bend the two leaf halves. Neither clamp has yaw preload.
        for (const [j, clamp] of side.clamps.entries()) {
            const vertical = world.torsionState(side.vertical[j]);
            const lateral = world.torsionState(side.lateral[j]);
            assert.deepEqual(vertical.bodies, [clamp, side.leaves[j]], file);
            assert.deepEqual(lateral.bodies, [clamp, axle.tube], file);
            assert.ok((j ? -1 : 1) * vertical.torques[1][1] > 0, file);
            assert.ok(Math.hypot(...lateral.torques[1]) < 1e-12, file);
        }
    }
    assert.equal(new Set(bodies).size, 13, file);
    assert.equal(new Set(joints).size, 16, file);
    assert.equal(new Set(torsions).size, 8, file);
    assert.ok([...joints, ...torsions].every(id => Number.isInteger(id) && id >= 0), file);
    // At rest the overlapping bump and rebound stops cancel each other.
    for (const id of axle.springs) {
        const { length, force } = world.springState(id);
        assert.ok(Math.abs(length - spec["Auxiliary Spring"]["Free Length"]) < 1e-10, file);
        assert.ok(Math.abs(force) < 1e-8, file);
    }
}

for (const { file, text, template } of [...leafAxles, ...guidedAxles, ...saeAxles]) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const link = world.addBody({ fixed: true });
    const steered = template.includes("ToeBar");
    const guided = guidedTemplate.test(template);
    const sae = template.startsWith("SAE");
    const add = sae ? system.addSaeAxle : guided ? system.addGuidedAxle : system.addLeafspringAxle;
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    const before = system.checkpoint();
    assert.throws(() => add(chassis, "{}"), RangeError);
    assert.throws(() => add(chassis, text, undefined, [0, NaN]), RangeError);
    if (sae || guided) {
        const bad = structuredClone(spec);
        if (sae) delete bad.Leafspring["Half Clamp"];
        else delete bad[template.endsWith("DeDionAxle") ? "Watt Mechanism" : "Panhard Rod"];
        assert.throws(() => add(chassis, JSON.stringify(bad)), RangeError, file);
        assert.throws(() => system.addLeafspringAxle(chassis, text), RangeError, file);
    }
    if (!steered) {
        assert.throws(() => add(chassis, text, undefined, undefined, link), RangeError);
    }
    assert.deepEqual(system.checkpoint(), before);
    const axle = add(chassis, text, [0, 0, 0.5], [2, -3], steered ? link : undefined);
    if (guided) checkGuidance(world, axle, template, file);
    if (sae) checkSaeAxle(world, axle, spec, file);
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    assert.equal(Boolean(axle.steering), steered, file);
    if (steered) {
        const s = axle.steering;
        assert.equal(s.actuated, Number(spec.Knuckle["Location Draglink"][1] < 0), file);
        const knuckle = template === "ToeBarDeDionAxle" ? s.draglinkKnuckleBall : s.draglinkUniversal;
        assert.ok(Number.isInteger(knuckle), file);
        const joints = [...s.kingpins, s.tierodBall, s.tierodUniversal, s.draglinkBall, knuckle];
        assert.equal(new Set([axle.guide, ...axle.hubs, ...joints]).size, 9, file);
    }
    for (const id of [...axle.springs, ...axle.shocks]) {
        assert.ok(Number.isFinite(world.springState(id).force), file);
    }
    await checkAxleReplay(system, axle, file);
}

function checkGenericAxle(world, axle, spec, location, file) {
    // Each mirrored entry expands to a left/right pair in declaration order.
    const expand = entries => entries.flatMap(part => part.Mirrored ? [part, part] : [part]);
    for (const [ids, parts] of [[axle.bodies, spec.Bodies], [axle.joints, spec.Joints],
        [axle.distances, spec["Distance Constraints"]], [axle.springs, spec.TSDAs], [axle.torsions, spec.RSDAs ?? []]]) {
        assert.equal(new Set(ids).size, expand(parts).length, file);
        assert.ok(ids.every(id => Number.isInteger(id) && id >= 0), file);
    }
    let index = 0;
    for (const part of spec.Bodies) {
        if (part.Name === spec["Antiroll Body"]) assert.deepEqual(axle.antiroll, axle.bodies.slice(index, index + 2), file);
        for (const sign of part.Mirrored ? [1, -1] : [1]) {
            const [x, y, z] = part.Position;
            const actual = world.state(axle.bodies[index++]).position;
            [x, sign * y, z].forEach((v, j) => assert.ok(Math.abs(actual[j] - location[j] - v) < 1e-9, file));
        }
    }
    if (!spec["Antiroll Body"]) assert.equal(axle.antiroll, null, file);
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    for (const [i, part] of expand(spec.TSDAs).entries()) {
        const length = Math.hypot(...part.Point1.map((v, j) => v - part.Point2[j]));
        const state = world.springState(axle.springs[i]);
        assert.ok(Math.abs(state.length - length) < 1e-10, file);
        assert.ok(part["Spring Curve Data"] ? state.force > 0 : Math.abs(state.force) < 1e-8, file);
    }
    for (const [i, part] of expand(spec.RSDAs ?? []).entries()) {
        const { angle, torques } = world.torsionState(axle.torsions[i]);
        const preload = part.Preload ?? 0;
        assert.ok(Math.abs(angle) < 1e-12, file);
        assert.ok(Math.abs(Math.hypot(...torques[1]) - Math.abs(preload)) < 1e-9, file);
        assert.ok(torques[0].every((v, j) => v === -torques[1][j]), file);
    }
}

function checkPrimaxx(world, axle, location, file) {
    const [housing, transverse] = axle.bodies;
    assert.equal(new Set([...axle.bodies, ...axle.spindles]).size, 10, file);
    assert.equal(new Set([...axle.joints, ...axle.hubs, ...axle.distances]).size, 14, file);
    assert.equal(axle.distances.length, 2, file);
    assert.equal(axle.antiroll, null, file);
    assert.equal(axle.track, 1.82, file);
    const point = (id, expected) => {
        const actual = world.state(id).position;
        expected.forEach((v, i) => assert.ok(Math.abs(actual[i] - location[i] - v) < 1e-9, file));
    };
    point(housing, [0, 0, 0]);
    point(transverse, [-0.376, 0, -0.197]);
    for (const [i, sign] of [1, -1].entries()) {
        const [knuckle, rod, beam] = axle.bodies.slice(2 + 3 * i);
        point(knuckle, [-0.006, sign * 0.834, 0.015]);
        point(axle.spindles[i], [0, sign * 0.91, 0]);
        for (const id of [rod, beam]) point(id, [0, sign * 0.65, 0]);
        assert.ok(Math.abs(world.directionToWorld(rod, [0, 0, 1])[0] - 1) < 1e-10, file);
        const rise = 0.197 / Math.hypot(0.629, 0.197);
        assert.ok(Math.abs(world.directionToWorld(beam, [0, 0, 1])[2] - rise) < 1e-10, file);
    }
    // ChHendricksonPRIMAXX initializes both elements at their installed length. The springs follow the order of its
    // ReportSuspensionForce: ShockLB (0.347 m), then ShockAH (0.25 m), per side.
    for (const [i, length] of [0.347, 0.25, 0.347, 0.25].entries()) {
        const state = world.springState(axle.springs[i]);
        assert.ok(Math.abs(state.length - length) < 1e-10 && Math.abs(state.force) < 1e-7, file);
    }
}

for (const { file, text, template } of [...genericAxles, ...primaxxAxles]) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const link = world.addBody({ fixed: true });
    const location = [1, 0, 0.5];
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    const before = system.checkpoint();
    const bad = structuredClone(spec);
    const hendrickson = template === "HendricksonPRIMAXX";
    if (hendrickson) {
        delete bad["Transverse Beam"];
        // A tie rod body (HendricksonPRIMAXX::UseTierodBodies) needs a positive mass.
        const tierod = { ...spec.Tierod, Mass: -1, Inertia: [1, 1, 1], Radius: 0.02 };
        assert.throws(() => system.addGenericAxle(chassis, JSON.stringify({ ...spec, Tierod: tierod })), RangeError, file);
    } else {
        bad.Joints.at(-1).Body2 = "Unknown";
        assert.throws(() => system.addGenericAxle(chassis, text), RangeError, file);
    }
    assert.throws(() => system.addGenericAxle(chassis, text, location, [0, NaN], link), RangeError, file);
    assert.throws(() => system.addGenericAxle(chassis, JSON.stringify(bad), location, [0, 0], link), RangeError, file);
    assert.deepEqual(system.checkpoint(), before, file);
    const axle = system.addGenericAxle(chassis, text, location, [2, -3], hendrickson ? undefined : link);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    if (hendrickson) {
        checkPrimaxx(world, axle, location, file);
        // Both shocks act on the housing, including the one labelled Lower Beam.
        const [housing, transverse] = axle.bodies;
        world.setVelocity(housing, [0, 0, 1]);
        for (const [i, id] of axle.springs.entries()) {
            const { velocity, force } = world.springState(id);
            assert.ok(Math.abs(velocity + 1) < 1e-10, file);
            assert.ok(Math.abs(force - (i % 2 ? 22459 : 0)) < 1e-7, file); // ShockAH second, as above
        }
        world.setVelocity(housing, [0, 0, 0]);
        // The C++ transverse beam is a free 1 kg body.
        world.applyForce(transverse, [100, 0, 0]);
        system.step(0.0001);
        assert.ok(Math.abs(world.state(transverse).velocity[0] - 0.01) < 1e-10, file);
        assert.ok(Math.abs(world.state(housing).velocity[0]) < 1e-10, file);
    } else {
        checkGenericAxle(world, axle, spec, location, file);
        await checkAxleReplay(system, axle, file);
    }
}

// A spherical joint lets the arm tilt away from the torsion spring's Z axis.
{
    const system = await createShaftCoupledSystem(wasm);
    const chassis = system.world.addBody({ fixed: true });
    const mount = { Mirrored: false, Position: [0, 0, 0], Rotation: [1, 0, 0, 0] };
    const link = { Mirrored: false, Position: mount.Position, Body1: "Chassis", Body2: "Arm" };
    const axle = system.addGenericAxle(chassis, JSON.stringify({
        Name: "Tilt", Type: "Suspension", Template: "GenericWheeledSuspension", Independent: false, Steerable: false,
        Spindle: { "Attachment Body": "Arm", Mass: 1, COM: [0, 1, 0], Inertia: [1, 1, 1], Radius: 0.1, Width: 0.1 },
        Axle: { Inertia: 0.4 },
        Bodies: [{ ...mount, Name: "Arm", Mass: 1, "Moments of Inertia": [1, 1, 1], "Products of Inertia": [0, 0, 0] }],
        Joints: [{ ...link, Name: "Pivot", Type: "Spherical", Rotation: mount.Rotation }],
        RSDAs: [{ ...link, Name: "Spring", Axis: [0, 0, 1], "Spring Coefficient": 100, "Free Angle": 0 }],
    }));
    const s = Math.sin(0.25) * Math.SQRT1_2;
    system.world.setOrientation(axle.bodies[0], [Math.cos(0.25), s, s, 0]);
    const expected = Math.asin((1 - Math.cos(0.5)) / 2);
    const state = system.world.torsionState(axle.torsions[0]);
    assert.ok(Math.abs(state.angle - expected) < 1e-12, `tilted spring angle ${state.angle}`);
    assert.ok(Math.abs(state.torques[1][2] + 100 * expected) < 1e-10);
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(system.checkpoint());
    assert.deepEqual(replay.world.torsionState(axle.torsions[0]), state);
}

async function checkAxleReplay(system, axle, file) {
    const replay = await createShaftCoupledSystem(wasm);
    replay.restore(system.checkpoint());
    for (const scene of [system, replay]) {
        scene.world.applyForce(axle.spindles[0], [0, 0, 1000]);
        scene.step(0.0001);
    }
    const [left, right] = axle.spindles.map(id => system.world.state(id).velocity[2]);
    assert.ok(left > right, file);
    assert.deepEqual(system.checkpoint(), replay.checkpoint(), file);
}

function checkSolidAxle(world, axle, file) {
    const bodies = [axle.tube, axle.trackbar, axle.tierod, axle.draglink, axle.bellCrank,
        ...axle.spindles, ...axle.knuckles, ...axle.upper, ...axle.lower];
    const joints = [...axle.hubs, ...axle.kingpins, ...axle.balls.flat(), ...axle.universals.flat(),
        ...axle.trackbarBalls, axle.tierodBall, axle.tierodUniversal, axle.draglinkBall,
        axle.draglinkUniversal, axle.bellHinge, axle.bellPlane];
    assert.equal(new Set(bodies).size, 13, file);
    assert.equal(new Set(joints).size, 20, file);
    assert.ok(joints.every(id => Number.isInteger(id) && id >= 0), file);
    for (const id of bodies) assert.ok(world.state(id).position.every(Number.isFinite), file);
}

let solidCount = 0;
for (const { file, text } of solidAxles) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const link = world.addBody({ fixed: true });
    const before = system.checkpoint();
    const spec = JSON.parse(text);
    // The two older CityBus files lack the trackbar required by SolidAxle::Create.
    if (file.startsWith(join("citybus", "suspension")) && !spec.Trackbar) {
        assert.throws(() => system.addSolidAxle(chassis, text), RangeError, file);
        assert.deepEqual(system.checkpoint(), before, file);
        continue;
    }
    const bad = structuredClone(spec);
    delete bad["Bell Crank"];
    assert.throws(() => system.addSolidAxle(chassis, JSON.stringify(bad)), RangeError, file);
    assert.throws(() => system.addSolidAxle(chassis, text, undefined, [NaN, 0]), RangeError, file);
    assert.throws(() => system.addSolidAxle(chassis, text, undefined, undefined, 2), RangeError, file);
    assert.deepEqual(system.checkpoint(), before, file);
    const axle = system.addSolidAxle(chassis, text, [1.25, 0, -0.21], [2, -3], link);
    checkSolidAxle(world, axle, file);
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    const spring = spec.Spring;
    const length = Math.hypot(...spring["Location Axle"].map((v, i) => v - spring["Location Chassis"][i]));
    const force = spring["Spring Coefficient"] * (spring["Free Length"] - length);
    for (const id of axle.springs) assert.ok(Math.abs(world.springState(id).force - force) < 1e-7, file);
    // The preloaded springs push the axle tube down against the dampers.
    system.step(0.0001);
    assert.ok(world.state(axle.tube).velocity[2] < 0, file);
    for (const id of axle.shocks) {
        const state = world.springState(id);
        assert.ok(Math.abs(state.force + spec.Shock["Damping Coefficient"] * state.velocity) < 1e-7, file);
    }
    solidCount++;
}

function checkTruckAxle(world, axle, spec, file) {
    const bodies = [axle.tube, axle.triangle, ...axle.links, ...axle.spindles];
    const joints = [axle.triangleHinge, axle.triangleBall, ...axle.hubs, ...axle.balls, ...axle.universals];
    const s = axle.steering;
    if (spec.Template === "SolidBellcrankThreeLinkAxle") {
        bodies.push(s.bellCrank, s.draglink, ...s.knuckles, ...s.tierods);
        joints.push(s.bellHinge, s.draglinkBall, s.draglinkUniversal, ...s.kingpins, ...s.knuckleBalls, ...s.bellBalls);
    } else {
        assert.equal(s, null, file);
    }
    assert.equal(new Set(bodies).size, s ? 12 : 6, file);
    assert.equal(new Set(joints).size, s ? 17 : 8, file);
    assert.ok(joints.every(id => Number.isInteger(id) && id >= 0), file);
    for (const id of bodies) assert.ok(world.state(id).position.every(Number.isFinite), file);
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    // Interpolate the nonlinear spring curve at the installed length.
    const spring = spec.Spring;
    const length = Math.hypot(...spring["Location Axle"].map((x, i) => x - spring["Location Chassis"][i]));
    const extension = length - spring["Free Length"];
    const curve = spring["Spring Curve Data"];
    const k = curve.findIndex(([x]) => x >= extension);
    const [[x0, f0], [x1, f1]] = curve.slice(k - 1, k + 1);
    const force = -(f0 + (f1 - f0) * (extension - x0) / (x1 - x0));
    for (const id of axle.springs) assert.ok(Math.abs(world.springState(id).force - force) < 1e-7, file);
}

let truckCount = 0;
for (const { file, text, template } of truckAxles) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const link = world.addBody({ fixed: true });
    const before = system.checkpoint();
    const spec = JSON.parse(text);
    // Both MTV spindles specify zero inertia about X and Z.
    if (file.startsWith(join("mtv", "suspension")) && spec.Spindle.Inertia.includes(0)) {
        assert.throws(() => system.addTruckAxle(chassis, text), RangeError, file);
        assert.deepEqual(system.checkpoint(), before, file);
        continue;
    }
    const steered = template === "SolidBellcrankThreeLinkAxle";
    const bad = structuredClone(spec);
    delete bad[steered ? "Bellcrank" : "Triangular Link"];
    assert.throws(() => system.addTruckAxle(chassis, JSON.stringify(bad)), RangeError, file);
    assert.throws(() => system.addTruckAxle(chassis, text, undefined, [0, NaN]), RangeError, file);
    assert.throws(() => system.addTruckAxle(chassis, text, undefined, undefined, steered ? 2 : link), RangeError, file);
    assert.deepEqual(system.checkpoint(), before, file);
    const axle = system.addTruckAxle(chassis, text, [1, 0, 0.5], [2, -3], steered ? link : undefined);
    checkTruckAxle(world, axle, spec, file);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    assert.deepEqual(world.state(axle.tube).position, [1, 0, 0.5], file);
    system.step(0.0001);
    assert.ok(world.state(axle.tube).velocity[2] < 0, file);
    for (const id of axle.shocks) {
        const { force, velocity } = world.springState(id);
        assert.ok(force * velocity < 0, file);
    }
    truckCount++;
}

for (const { file, text } of singleWishbones) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const steering = world.addBody({ fixed: true });
    const before = system.checkpoint();
    assert.throws(() => system.addSingleWishbone(chassis, "{}"), RangeError);
    assert.throws(() => system.addSingleWishbone(chassis, text, undefined, [0, NaN]), RangeError);
    assert.throws(() => system.addSingleWishbone(chassis, text, undefined, undefined, 2), RangeError);
    assert.deepEqual(system.checkpoint(), before, file);
    const axle = system.addSingleWishbone(chassis, text, [0.97, 0, 0], [2, -3], steering);
    const spec = JSON.parse(text);
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    assert.equal(new Set([...axle.hubs, ...axle.hinges, ...axle.kingpins, ...axle.tierods]).size, 8, file);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    for (const [ids, part] of [[axle.spindles, spec.Spindle], [axle.uprights, spec.Upright],
                               [axle.arms, spec["Control Arm"]]]) {
        const [x, y, z] = part.COM;
        assert.deepEqual(world.state(ids[0]).position, [x + 0.97, y, z], file);
        assert.deepEqual(world.state(ids[1]).position, [x + 0.97, -y, z], file);
    }
    const shock = spec.Shock;
    const length = Math.hypot(...shock["Location Arm"].map((x, i) => x - shock["Location Chassis"][i]));
    const force = shock["Spring Coefficient"] * (shock["Free Length"] - length);
    for (const id of axle.shocks) assert.ok(Math.abs(world.springState(id).force - force) < 1e-7, file);
    world.applyForce(axle.spindles[0], [0, 0, 1000]);
    system.step(0.0001);
    const [left, right] = axle.spindles.map(id => world.state(id).velocity[2]);
    assert.ok(left > right, file);
    for (const id of axle.couplings) assert.ok(Number.isFinite(system.reaction(id)), file);
}

for (const { file, text, template } of [...struts, ...multiLinks]) {
    const system = await createShaftCoupledSystem(wasm);
    const { world, train } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const steering = world.addBody({ fixed: true });
    const strut = template === "MacPhersonStrut";
    const add = strut ? system.addMacPhersonStrut : system.addMultiLink;
    const before = system.checkpoint();
    assert.throws(() => add(chassis, "{}"), RangeError);
    assert.throws(() => add(chassis, text, undefined, [1, NaN]), RangeError);
    assert.throws(() => add(chassis, text, undefined, undefined, 9), RangeError);
    assert.deepEqual(system.checkpoint(), before, file);

    const axle = add(chassis, text, [0, 0, 0.1], [2, -3], steering);
    const spec = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    assert.equal(axle.track, 2 * spec.Spindle.COM[1], file);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3], file);
    const joints = [...axle.hubs, ...axle.hinges, ...axle.tierods, ...axle.balls.flat(),
        ...axle.universals.flat(), ...(axle.cylinders ?? [])];
    assert.equal(new Set(joints).size, strut ? 12 : 16, file);
    const bodies = [[axle.spindles, spec.Spindle.COM], [axle.uprights, spec.Upright.COM]];
    if (strut) {
        const spring = spec.Spring;
        const midpoint = spring["Location Chassis"].map((x, i) => (x + spring["Location Upright"][i]) / 2);
        bodies.push([axle.lower, spec["Control Arm"].COM], [axle.struts, midpoint]);
    } else {
        bodies.push([axle.upper, spec["Upper Arm"].COM], [axle.lateral, spec.Lateral.COM],
            [axle.trailing, spec["Trailing Link"].COM]);
    }
    for (const [ids, [x, y, z]] of bodies) {
        ids.forEach((id, side) => {
            const p = world.state(id).position;
            [x, side ? -y : y, z + 0.1].forEach((v, i) => assert.ok(Math.abs(p[i] - v) < 1e-10, file));
        });
    }
    checkSprings(world, axle, spec, strut ? "Location Upright" : "Location Link", file);
    system.step(0.0001);
    for (const id of axle.spindles) assert.ok(Math.abs(world.state(id).velocity[2]) > 1e-8, file);
    for (const id of axle.couplings) assert.ok(Number.isFinite(system.reaction(id)), file);
}

for (const { file, text } of antirollBars) {
    const world = await createSystem(wasm); world.setSpringDamper(); world.setJointSolver("psor");
    const chassis = world.addBody({ fixed: true });
    const supports = [world.addBody(), world.addBody()];
    const { arms } = world.addAntirollBar(chassis, supports, text);
    const { Arm } = JSON.parse(text.replace(/\/\/.*$/gm, ""));
    assert.deepEqual(world.state(arms[0]).position, [0, Arm.Length / 2, 0], file);
    assert.deepEqual(world.state(arms[1]).position, [0, -Arm.Length / 2, 0], file);
}

for (const { file, text } of wishbones) {
    const system = await createShaftCoupledSystem(wasm);
    const chassis = system.world.addBody({ fixed: true });
    const axle = system.addReducedAxle(chassis, text);
    const { Spindle, Upright } = JSON.parse(text);
    for (const [ids, part] of [[axle.spindles, Spindle], [axle.uprights, Upright]]) {
        const [x, y, z] = part.COM;
        assert.deepEqual(system.world.state(ids[0]).position, [x, y, z], file);
        assert.deepEqual(system.world.state(ids[1]).position, [x, -y, z], file);
    }
    assert.equal(axle.track, 2 * Spindle.COM[1], file);
}

for (const { file, text } of doubleWishbones) {
    const system = await createShaftCoupledSystem(wasm, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const axle = system.addDoubleWishbone(chassis, text);
    const bodies = [...axle.spindles, ...axle.uprights, ...axle.upper, ...axle.lower];
    const compliant = text.includes('"Bushing Data"');
    const rods = compliant || text.includes('"Map Data"');
    if (rods) {
        assert.deepEqual(axle.tierods, [null, null], file);
        bodies.push(...axle.links.map(link => link.body));
    } else {
        assert.equal(axle.links, null, file);
        assert.ok(axle.tierods.every(Number.isInteger), file);
    }
    assert.equal(new Set(bodies).size, rods ? 10 : 8, file);
    assert.ok(axle.bushings.flat().every(id => compliant ? Number.isInteger(id) : id === null), file);
    assert.ok(axle.hinges.flat().every(id => compliant ? id === null : Number.isInteger(id)), file);
    assert.equal(new Set([...axle.springs, ...axle.shocks]).size, 4, file);
    for (const pair of [axle.springs, axle.shocks]) {
        const [left, right] = pair.map(id => world.springState(id));
        assert.ok(left.length > 0 && Math.abs(left.length - right.length) < 1e-12, file);
    }
    const dt = compliant ? 0.00001 : 0.0001;
    system.step(dt);
    assert.equal(world.time, dt, file);
    for (const id of bodies) assert.ok(world.state(id).velocity.every(Number.isFinite), file);
    for (const id of [...axle.springs, ...axle.shocks]) {
        assert.ok(Number.isFinite(world.springState(id).force), file);
    }
}

for (const tire of tires) {
    const radius = Number(tire.text.match(/"Unloaded Radius"\s*:\s*([.\d]+)/)?.[1]);
    for (const rim of wheels) {
        const world = await createSystem(wasm); world.setSpringDamper(); world.setJointSolver("psor");
        const spindle = world.addBody({ mass: 10, position: [0, 0, radius - 0.01] });
        const id = world.addWheel(spindle, rim.text, tire.text);
        const { depth, force } = world.wheelState(id);
        assert.ok(Math.abs(depth - 0.01) < 1e-12 && force[2] > 0, rim.file + " with " + tire.file);
        world.step(0.0001);
        assert.ok(world.state(spindle).velocity[2] > 0);
    }
}
const vehicles = [...manifests, ...simpleManifests, ...multiManifests, ...xwdManifests];
assert.equal(new Set(vehicles).size, vehicles.length);
assert.ok(!vehicles.includes(walkingBeam));
console.log("Checked", vehicles.length, "vehicle manifests plus 1 MTV with explicit spindle inertia,",
    chassisFiles.length, "chassis,",
    engines.length * transmissions.length, "shaft powertrain combinations,",
    brakes.length, "brakes,", suspensions.length, "rigid suspensions,", racks.length, "steering racks,",
    semiArms.length, "semi-trailing arm suspensions,", rotaryArms.length, "rotary arms,",
    struts.length, struts.length === 1 ? "MacPherson strut," : "MacPherson struts,", multiLinks.length, "multi-link suspensions,",
    threeLinks.length, "three-link suspensions,", antirollBars.length, "antiroll bars,",
    pitmanArms.length, "Pitman arms,", singleWishbones.length, "single wishbone,", leafAxles.length, "leaf spring axles,",
    saeAxles.length, "SAE leaf spring axles,", genericAxles.length, "generic suspensions,",
    primaxxAxles.length, "Hendrickson PRIMAXX suspension,",
    guidedAxles.length, "guided axles,", solidCount, solidCount === 1 ? "solid axle," : "solid axles,",
    truckCount, "solid three-link axles,",
    wishbones.length, "reduced and", doubleWishbones.length, "full double wishbone suspensions and",
    wheels.length * tires.length, "wheel and tire combinations");
