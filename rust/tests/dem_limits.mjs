// MAX_SPHERES_TOUCHED_BY_SPHERE of ChDemDefines.h through Wasm: twelve
// grain partners step, thirteen fail with "tooManyPartners" and leave the
// state unchanged, and box walls share the slots under multi-step friction
// (the cases of rust/tests/dem_limits.rs).
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const directions = count => Array.from({ length: count }, (_, k) => {
    const z = 1 - 2 * (k + 0.5) / count, r = Math.sqrt(1 - z * z), a = Math.PI * (3 - Math.sqrt(5)) * k;
    return [r * Math.cos(a), r * Math.sin(a), z];
});
const base = { radius: 0.5, mass: 1, stiffness: 1e4, damping: 0, gravity: [0, 0, 0], min: [0, 0, 0], max: [10, 10, 10] };
const cluster = (count, extra = {}) => createDem(module, { ...base, ...extra,
    particles: [{ position: [5, 5, 5] }, ...directions(count).map(n => ({ position: n.map(x => 5 + 0.95 * x) }))] });

const ok = await cluster(12);
await ok.step(1e-4);
assert.equal(ok.lastStepError(), null);
assert.equal(ok.limits.partners, 12);

for (const friction of [undefined, { coefficient: 0.5, stiffness: 1e3, damping: 0, mode: "multi" }]) {
    const crowded = await cluster(13, { friction });
    const before = crowded.checkpoint();
    await assert.rejects(crowded.step(1e-4), RangeError);
    assert.equal(crowded.lastStepError(), "tooManyPartners");
    assert.deepEqual(crowded.checkpoint(), before);
    assert.equal(crowded.time, 0);
}

// A grain in a box corner with four partners: three walls take slots only
// with multi-step friction; nine planes behind the X wall fill the rest.
const corner = [0.45, 0.45, 0.45];
const open = directions(64).map(n => n.map((x, k) => corner[k] + 0.95 * x)).filter(p => p.every(x => x > 0.55));
const partners = [];
for (const p of open) {
    if (partners.length < 4 && partners.every(q => Math.hypot(...q.map((x, k) => x - p[k])) > 0.3)) partners.push(p);
}
assert.equal(partners.length, 4);
const planes = count => Array.from({ length: count }, (_, k) => ({ position: [0.01 * k, 0, 0], normal: [1, 0, 0] }));
const multi = { coefficient: 0.5, stiffness: 1e3, damping: 0, mode: "multi" };
const box = (count, friction) => createDem(module, { ...base, friction, planes: planes(count),
    particles: [{ position: corner }, ...partners.map(position => ({ position }))] });
await (await box(6, undefined)).step(1e-4);
await (await box(5, multi)).step(1e-4);
const full = await box(6, multi);
await assert.rejects(full.step(1e-4), RangeError);
assert.equal(full.lastStepError(), "tooManyPartners");
console.log("dem_limits.mjs passed");
