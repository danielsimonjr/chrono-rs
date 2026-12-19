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
for (const file of (await readdir(root, { recursive: true })).sort()) {
    if (!file.endsWith(".json")) continue;
    const text = await readFile(join(root, file), "utf8");
    // Use just the template for discovery. Some files contain line comments.
    const template = text.match(/"Template"\s*:\s*"([^"]+)"/)?.[1];
    const part = { file, text, template };
    if (["RigidSuspension", "RigidPinnedAxle"].includes(template)) suspensions.push(part);
    if (template === "Wheel") wheels.push(part);
    if (template === "FialaTire") tires.push(part);
    if (template === "EngineShafts") engines.push(part);
    if (["AutomaticTransmissionShafts", "ManualTransmissionShafts"].includes(template)) transmissions.push(part);
    if (/^(Track)?Brake(Simple|Shafts)$/.test(template)) brakes.push(part);
}
assert.ok(suspensions.length >= 4);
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
    brakes.length, "brakes,", suspensions.length, "rigid suspensions and", wheels.length * tires.length, "wheel and tire combinations");
