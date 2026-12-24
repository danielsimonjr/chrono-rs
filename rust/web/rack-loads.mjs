// Measure gear tooth forces from a free rack's momentum change. The
// pinion is fixed, with its pitch point at the rack's centre of mass.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const module = await WebAssembly.compile(bytes);
const mass = 2, radius = 0.05, dt = 0.001, degree = Math.PI / 180;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-6, `expected ${expected}, got ${actual}`);
}

async function measure(pressure, helix, load) {
    const scene = await createSystem(module, [0, 0, 0]);
    const pinion = scene.addBody({ fixed: true });
    const rack = scene.addBody({ mass, position: [0, radius, 0] });
    const mesh = scene.addRackPinion(pinion, rack, [0, 0, 1], [1, 0, 0], radius, pressure, helix);
    const radialRatio = Math.tan(pressure) / Math.cos(helix);
    const axialRatio = Math.tan(helix);

    // The previous reaction selects the active flank. For a positive
    // external load, seat the opposite flank with a negative reaction.
    // Loading along the initial constraint normal keeps the rack at rest.
    if (load > 0) {
        scene.applyForce(rack, [load, load * radialRatio, load * axialRatio]);
        scene.step(dt);
        near(scene.driveReaction(mesh), -load);
        near(Math.hypot(...scene.state(rack).velocity), 0);
    }
    const before = scene.state(rack).velocity;
    scene.applyForce(rack, [load, 0, 0]);
    scene.step(dt);
    const after = scene.state(rack);
    const force = after.velocity.map((v, i) => mass * (v - before[i]) / dt);
    force[0] -= load;

    // The free rack removes only the projection of the applied force onto
    // the tooth normal. Its unit normal has X component cos(p) cos(h).
    const tangent = -load * (Math.cos(pressure) * Math.cos(helix)) ** 2;
    const radial = Math.abs(tangent) * radialRatio;
    const axial = tangent * axialRatio;
    near(scene.driveReaction(mesh), tangent);
    near(force[0], tangent);
    near(force[1], radial);
    near(force[2], axial);
    near(Math.hypot(...after.angularVelocity), 0);
    return [...force, tangent, radial, axial];
}

console.log("pressure_deg,helix_deg,load_x_N,mesh_x_N,mesh_y_N,mesh_z_N,expected_x_N,expected_y_N,expected_z_N");
for (const pressure of [0, 14.5, 20, 25]) {
    for (const helix of [-30, -15, 0, 15, 30]) {
        for (const load of [-100, -50, 50, 100]) {
            const result = await measure(pressure * degree, helix * degree, load);
            console.log([pressure, helix, load, ...result.map(x => x.toFixed(8))].join(","));
        }
    }
}
