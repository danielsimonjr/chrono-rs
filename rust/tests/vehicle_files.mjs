// Run against the source tree so every supported vehicle definition is checked.
import assert from "node:assert/strict";
import { readdir, readFile } from "node:fs/promises";
import { join } from "node:path";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
assert.deepEqual(WebAssembly.Module.imports(wasm), []);

const root = "data/vehicle";
const engines = [], transmissions = [], brakes = [], wheels = [], tires = [], suspensions = [];
const racks = [], wishbones = [], doubleWishbones = [], unsupportedWishbones = [];
for (const file of (await readdir(root, { recursive: true })).sort()) {
    if (!file.endsWith(".json")) continue;
    const text = await readFile(join(root, file), "utf8");
    // Use just the template for discovery. Some files contain line comments.
    const template = text.match(/"Template"\s*:\s*"([^"]+)"/)?.[1];
    const part = { file, text, template };
    if (template === "RackPinion") racks.push(part);
    if (template === "DoubleWishboneReduced") wishbones.push(part);
    if (template === "DoubleWishbone") {
        // The four HMMWV variants with massive tie rods also specify bushings or shock maps.
        if (/"(?:Bushing Data|Map Data)"\s*:/.test(text)) unsupportedWishbones.push(part);
        else doubleWishbones.push(part);
    }
    if (["RigidSuspension", "RigidPinnedAxle"].includes(template)) suspensions.push(part);
    if (template === "Wheel") wheels.push(part);
    if (template === "FialaTire") tires.push(part);
    if (template === "EngineShafts") engines.push(part);
    if (["AutomaticTransmissionShafts", "ManualTransmissionShafts"].includes(template)) transmissions.push(part);
    if (/^(Track)?Brake(Simple|Shafts)$/.test(template)) brakes.push(part);
}
assert.ok(suspensions.length >= 4);
assert.ok(doubleWishbones.length >= 14 && unsupportedWishbones.length >= 4);
assert.ok(racks.length >= 7 && wishbones.length >= 2);
assert.ok(wheels.length >= 19 && tires.length >= 3);
assert.ok(engines.length >= 9 && transmissions.length >= 10 && brakes.length >= 45);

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
        const world = await createSystem(wasm, [0, 0, 0]);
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
    const world = await createSystem(wasm, [0, 0, 0]);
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

for (const { file, text } of unsupportedWishbones) {
    const system = await createShaftCoupledSystem(wasm);
    const chassis = system.world.addBody({ fixed: true });
    const before = system.checkpoint();
    assert.throws(() => system.addDoubleWishbone(chassis, text), RangeError, file);
    assert.deepEqual(system.checkpoint(), before, file);
}

for (const { file, text } of doubleWishbones) {
    const system = await createShaftCoupledSystem(wasm, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const axle = system.addDoubleWishbone(chassis, text);
    const bodies = [...axle.spindles, ...axle.uprights, ...axle.upper, ...axle.lower];
    assert.equal(new Set(bodies).size, 8, file);
    assert.equal(new Set([...axle.springs, ...axle.shocks]).size, 4, file);
    for (const pair of [axle.springs, axle.shocks]) {
        const [left, right] = pair.map(id => world.springState(id));
        assert.ok(left.length > 0 && Math.abs(left.length - right.length) < 1e-12, file);
    }
    system.step(0.0001);
    assert.equal(world.time, 0.0001, file);
    for (const id of bodies) assert.ok(world.state(id).velocity.every(Number.isFinite), file);
    for (const id of [...axle.springs, ...axle.shocks]) {
        assert.ok(Number.isFinite(world.springState(id).force), file);
    }
}

for (const tire of tires) {
    const radius = Number(tire.text.match(/"Unloaded Radius"\s*:\s*([.\d]+)/)?.[1]);
    for (const rim of wheels) {
        const world = await createSystem(wasm);
        const spindle = world.addBody({ mass: 10, position: [0, 0, radius - 0.01] });
        const id = world.addWheel(spindle, rim.text, tire.text);
        const { depth, force } = world.wheelState(id);
        assert.ok(Math.abs(depth - 0.01) < 1e-12 && force[2] > 0, rim.file + " with " + tire.file);
        world.step(0.0001);
        assert.ok(world.state(spindle).velocity[2] > 0);
    }
}
console.log("Checked", engines.length * transmissions.length, "shaft powertrain combinations,",
    brakes.length, "brakes,", suspensions.length, "rigid suspensions,", racks.length, "steering racks,",
    wishbones.length, "reduced and", doubleWishbones.length, "full double wishbone suspensions,",
    unsupportedWishbones.length, "unsupported suspension rejections and",
    wheels.length * tires.length, "wheel and tire combinations");
