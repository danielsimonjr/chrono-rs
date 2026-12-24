// Coefficients of the pair, wall and mesh surfaces through Wasm, the mesh
// material and the mesh adhesion, on the scenes of rust/tests/dem_surfaces.rs
// (tolerance 1e-12).
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, `${a} != ${b}`);
const plate = { positions: [-4, -4, 5, 4, -4, 5, -4, 4, 5, 4, 4, 5], indices: [0, 1, 2, 1, 3, 2], mass: 1e9 };
const base = { radius: 1, mass: 2, gravity: [0, 0, 0], min: [-10, -10, 0], max: [10, 10, 10] };

const sim = await createDem(module, { ...base, stiffness: 100, damping: 0, meshes: [plate],
    particles: [{ position: [-6, 0, 3] }, { position: [-4.5, 0, 3] }, { position: [6, 0, 0.75] }, { position: [-2, -2, 5.75] }] });
for (const s of ["pair", "wall", "mesh"]) {
    assert.deepEqual(sim.surfaceCoefficients(s), { normalStiffness: 100, normalDamping: 0, friction: 0,
        tangentialStiffness: 0, tangentialDamping: 0, spinning: 0 });
}
sim.setSurfaceCoefficients("pair", { normalStiffness: 400 });
sim.setSurfaceCoefficients("wall", { normalStiffness: 900 });
sim.setSurfaceCoefficients("mesh", { normalStiffness: 1600, spinning: 0.25 });
assert.equal(sim.surfaceCoefficients("mesh").spinning, 0.25);
for (const bad of [{ normalStiffness: 0 }, { normalStiffness: 1, normalDamping: -1 }, { normalStiffness: NaN }]) {
    assert.throws(() => sim.setSurfaceCoefficients("wall", bad), RangeError);
}
assert.throws(() => sim.setSurfaceCoefficients("floor", { normalStiffness: 1 }), RangeError);
assert.equal(sim.surfaceCoefficients("wall").normalStiffness, 900);
await sim.step(0.01);
const hertz = (k, delta) => k * delta * Math.sqrt(delta);
near(sim.particle(1).velocity[0], hertz(400, 0.5) * 0.01 / 2);
near(sim.particle(2).velocity[2], hertz(900, 0.25) * 0.01 / 2);
near(sim.mesh(0).force[2], -hertz(1600, 0.25));
const back = await resumeDem(module, sim.checkpoint());
assert.deepEqual(back.surfaceCoefficients("mesh"), sim.surfaceCoefficients("mesh"));

// The mesh material and adhesion of the material-based law.
const soft = { young: 1e4, poisson: 0, restitution: 1 };
const law = await createDem(module, { ...base, gravity: [0, 0, -1], material: soft, meshes: [plate],
    particles: [{ position: [-2, -2, 5.75] }] });
assert.throws(() => law.setSurfaceCoefficients("pair", { normalStiffness: 1 }), RangeError);
law.setMeshMaterial({ ...soft, young: 4e4 });
assert.throws(() => law.setMeshMaterial({ ...soft, poisson: 0.5 }), RangeError);
await law.step(0.01);
near(law.mesh(0).force[2], -4 / 3 * 8000 * 0.25 ** 1.5);
law.setMeshMaterial(null);
law.setMeshAdhesion(0.5);
assert.throws(() => law.setMeshAdhesion(-1), RangeError);
law.setMeshAdhesion(null);
// EnableMeshCollision.
assert.equal(law.meshCollision, true);
law.setMeshCollision(false);
assert.throws(() => law.setMeshCollision(1), RangeError);
assert.equal(law.meshCollision, false);
await law.step(0.01);
assert.equal(law.mesh(0).force[2], 0);
law.setMeshCollision(true);
await law.step(0.01);
assert.ok(law.mesh(0).force[2] < 0);
console.log("dem_surfaces.mjs passed");
