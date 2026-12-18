// Run against the source tree so every supported vehicle definition is checked.
import assert from "node:assert/strict";
import { readdir, readFile } from "node:fs/promises";
import { join } from "node:path";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
assert.deepEqual(WebAssembly.Module.imports(wasm), []);

const root = "data/vehicle";
const engines = [], transmissions = [], brakes = [];
for (const file of (await readdir(root, { recursive: true })).sort()) {
    if (!file.endsWith(".json")) continue;
    const text = await readFile(join(root, file), "utf8");
    // Use just the template for discovery. Some files contain line comments.
    const template = text.match(/"Template"\s*:\s*"([^"]+)"/)?.[1];
    const part = { file, text, template };
    if (template === "EngineShafts") engines.push(part);
    if (["AutomaticTransmissionShafts", "ManualTransmissionShafts"].includes(template)) transmissions.push(part);
    if (/^(Track)?Brake(Simple|Shafts)$/.test(template)) brakes.push(part);
}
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
console.log("Checked", engines.length * transmissions.length, "shaft powertrain combinations and", brakes.length, "brakes");
