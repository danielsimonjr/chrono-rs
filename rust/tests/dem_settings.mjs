// SetMaxSafeVelocity_SU, GetRTF, UseMeshNormals and EstimateMemUsage through
// Wasm. The memory estimates equal dem-memory.csv for its grains, with the
// subdomains of the units made here.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, createDemUnits, resumeDem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const scene = { radius: 0.5, mass: 2, stiffness: 1e4, damping: 0, gravity: [0, 0, 0], min: [-5, -5, -5], max: [5, 5, 5],
    particles: [{ position: [0, 0, 0], velocity: [0, -3, 1] }] };
const sim = await createDem(module, scene);
assert.equal(sim.maxSafeVelocity, null);
sim.setMaxSafeVelocity(3);
assert.equal(sim.maxSafeVelocity, 3);
await assert.rejects(sim.step(1e-3), RangeError);
assert.equal(sim.lastStepError(), "unsafeVelocity");
assert.equal(sim.time, 0);
assert.equal((await resumeDem(module, sim.checkpoint())).maxSafeVelocity, 3);
sim.setCompiledQuirks(true);
await sim.step(1e-3);
sim.setCompiledQuirks(false);
for (const bad of [0, -1, NaN, Infinity, "3"]) assert.throws(() => sim.setMaxSafeVelocity(bad), RangeError);
sim.setMaxSafeVelocity(null);
assert.equal(sim.maxSafeVelocity, null);

assert.equal(sim.rtf, 0);
const start = performance.now();
const advanced = await sim.advance(0.05);
const longest = (performance.now() - start) / 1e3;
assert.ok(sim.rtf > 0 && sim.rtf <= Math.fround(longest / advanced), `${sim.rtf}`);
const factor = sim.rtf;
await sim.advance(0);
assert.equal(sim.rtf, factor);

// The second face is against the normal of its first corner.
const mesh = { positions: [0, 0, 0, 1, 0, 0, 0, 1, 0], indices: [0, 1, 2, 0, 1, 2], mass: 1,
    normals: [0, 0, 1, 0, 0, -1], normalIndices: [0, 1, 1, 1, 0, 0] };
const cells = file => file.split("CELLS")[1].split("\n").slice(1, 3);
const plain = await createDem(module, { ...scene, meshes: [mesh] });
assert.deepEqual(cells(plain.meshFile(0)), ["3 0 1 2", "3 0 1 2"]);
const oriented = await createDem(module, { ...scene, meshes: [{ ...mesh, useNormals: true }] });
assert.deepEqual(cells(oriented.meshFile(0)), ["3 0 1 2", "3 0 2 1"]);
for (const bad of [{ normalIndices: [0, 1, 1] }, { normalIndices: [0, 1, 1, 2, 0, 0] }, { normals: [] }, { useNormals: 1 }]) {
    await assert.rejects(createDem(module, { ...scene, meshes: [{ ...mesh, useNormals: true, ...bad }] }), RangeError);
}

const units = await createDemUnits(module, { radius: 0.1, density: 1, size: [1, 1, 1], gravity: [0, 0, -9.81], normalStiffness: [1, 1] });
const subdomains = units.units.subdomains.reduce((a, b) => a * b);
const text = await readFile(new URL("dem-memory.csv", import.meta.url), "utf8");
const modes = ["frictionless", "singleStep", "multiStep"];
let rows = 0;
for (const line of text.trim().split("\n")) {
    const [grains, count, mode, recording, rolling, chung, triangles, bytes] = line.split(",").map(Number);
    const estimate = units.memoryEstimate({ grains, frictionMode: modes[mode], recording: recording === 1, rolling: rolling === 1,
        integrator: chung ? "chung" : "centeredDifference", triangles: triangles < 0 ? null : triangles });
    // 12 bytes for each subdomain, 20 with mesh support.
    const each = triangles < 0 ? 12 : 20;
    assert.equal(estimate - each * subdomains, bytes - each * count, line);
    rows++;
}
assert.equal(rows, 228);
for (const bad of [{ grains: -1 }, { grains: 1, frictionMode: "none" }, { grains: 1, triangles: 0.5 }, { grains: 1, recording: 1 }]) {
    assert.throws(() => units.memoryEstimate(bad), RangeError);
}
console.log("dem_settings.mjs passed");
