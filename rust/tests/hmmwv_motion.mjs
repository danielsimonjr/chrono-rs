// Both HMMWV wrappers with two custom chassis materials and fixed obstacles.
// See src/tests/rust/hmmwv-motion.sh for the reference and variant bits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rows = (await readFile(new URL("hmmwv-motion.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 80);
const limits = [2e-9, 2e-9, 5e-10, 2e-10, 2e-10, 2e-10, 2e-10, 3e-5];
for (let variant = 0; variant < 8; variant++) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setCompiledQuirks({ revoluteSphericalJacobian: true });
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 150 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    if (variant & 1) world.setSmc();
    const chassisGeometry = { materials: [{ mu: 0.125, cr: 0.25, young: 1e7 }, { mu: 0.5, cr: 0.125 }],
        collSpheres: [{ position: [-0.5, 0, 0], radius: 0.4, material: 1 }, { position: [0.5, 0, 0], radius: 0.4, material: 0 }] };
    const name = variant < 4 ? "HMMWV_Full" : "HMMWV_Reduced";
    const { chassis } = models.vehicleModelContact(name, { chassisGeometry, contactMethod: variant & 1 ? "smc" : "nsc" });
    assert.deepEqual(chassis[0].shapes.map(s => s.material.friction), [0.5, 0.125]);
    const car = system.addVehicleModel(name, { position: [0, 0, 1], chassisGeometry, tire: "tmeasy", compiledQuirks: true });
    for (const x of [0.5, -0.5]) {
        const stop = world.addBody({ position: [x, 0, variant & 2 ? 0.401 : 0.3], fixed: true, radius: 0.2 });
        world.setHertzMaterial(stop, { young: 2e7, poisson: 0.3 });
    }
    for (let step = 1; step <= 10; step++) {
        car.synchronize();
        car.advance(1e-4);
        const s = car.state();
        const actual = [...s.position, ...s.rotation, s.speed];
        const expected = rows[(variant % 4 * 2 + (variant >> 2)) * 10 + step - 1];
        const hits = variant & 2 ? 2 : 0;
        assert.deepEqual(expected.slice(0, 3), [variant, step, hits]);
        assert.equal(world.contactReports().length, hits);
        assert.equal(actual.length, limits.length);
        actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i + 3]) <= limits[i],
            `${variant} step ${step} field ${i}: ${v} vs ${expected[i + 3]}`));
    }
}
