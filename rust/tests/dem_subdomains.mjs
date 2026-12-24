// Replays dem-subdomains.csv through Wasm: figureOutTouchedSD of
// ChDemSMC.cuh (exact integers, tolerance zero), then the bound of
// MAX_COUNT_OF_SPHERES_PER_SD on getNumberOfSpheresTouchingEachSD and the
// largest occupancy call against the 96 MiB memory budget.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, createDemUnits, demTouchedSubdomains } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const text = await readFile(new URL("dem-subdomains.csv", import.meta.url), "utf8");
let rows = 0, skipped = 0;
for (const line of text.trim().split("\n")) {
    const v = line.split(",").map(Number);
    const [nx, ny, nz, sx, sy, sz, radius, ox, oy, oz, lx, ly, lz] = v.slice(1, 14);
    const slots = await demTouchedSubdomains(module, { subdomains: [nx, ny, nz], subdomainSize: [sx, sy, sz], radius,
        owner: [ox, oy, oz], offset: [lx, ly, lz] });
    assert.deepEqual(slots, v.slice(14).map(s => s < 0 ? null : s), line);
    const owner = (ox * ny + oy) * nz + oz;
    if (!slots.includes(owner)) skipped++;
    rows++;
}
assert.equal(rows, 3244);
assert.ok(skipped > 0);
await assert.rejects(demTouchedSubdomains(module, { subdomains: [1, 1, 1], subdomainSize: [4, 4, 4], radius: 1,
    owner: [0, 0, 0], offset: [0.5, 0, 0] }), RangeError);
await assert.rejects(demTouchedSubdomains(module, { subdomains: [1, 1, -1], subdomainSize: [4, 4, 4], radius: 1,
    owner: [0, 0, 0], offset: [0, 0, 0] }), RangeError);

// Occupancy on the units of a 10 m box of 1 cm grains.
const settings = { radius: 0.01, density: 2500, size: [10, 10, 10], gravity: [0, 0, -9.81], normalStiffness: [1e5, 1e5] };
const { units, local, subdomainOccupancy } = await createDemUnits(module, settings);
// About 3.5 diameters per subdomain: ceil(10 / 0.07) = 143, rounded up to even.
assert.deepEqual(units.subdomains, [144, 144, 144]);
const sim = await createDem(module, { radius: 1, mass: 1, stiffness: 1, min: [0, 0, 0], max: [4, 4, 4],
    particles: [{ position: [2, 2, 2] }] });
const limits = sim.limits;
assert.deepEqual(limits, { partners: 12, fixedPerCell: 256, spheresPerSubdomain: 256, subdomainsPerSphere: 8 });
const centre = local([0, 0, 0]);
const inner = { subdomain: centre.subdomain, offset: units.subdomainSize.map(e => Math.floor(e / 2)) };
const full = Array(limits.spheresPerSubdomain).fill(inner);
assert.deepEqual([...subdomainOccupancy(full)], [[inner.subdomain, 256]]);
assert.throws(() => subdomainOccupancy([...full, inner]), new RegExp(`subdomain ${inner.subdomain} holds 257 grains`));
assert.equal(subdomainOccupancy([]).size, 0);
assert.throws(() => subdomainOccupancy([{ subdomain: 1e9, offset: [0, 0, 0] }]), RangeError);
// A grain at a subdomain corner counts in the eight around it.
const corner = { subdomain: centre.subdomain, offset: [0, 0, 0] };
assert.equal(subdomainOccupancy([corner]).size, 8);

// The largest call: 65,536 grains, each at a corner of its own subdomain so
// that each counts in eight, within 96 MiB of Wasm memory; one more is refused.
const { exports: wasm } = await WebAssembly.instantiate(module);
const inputs = [0.01, 2500, 10, 10, 10, 0, 0, 0, 0, 0, -9.81, 1e-4, 32, 16, 1, 1, 0, 1e5, 1e5, ...Array(21).fill(0)];
assert.equal(inputs.length, 40);
const at = wasm.input_buffer(8 * inputs.length) >>> 0;
const view = new DataView(wasm.memory.buffer, at, 8 * inputs.length);
inputs.forEach((x, k) => view.setFloat64(8 * k, x, true));
assert.ok(wasm.dem_units() > 0);
const [nx, ny, nz] = units.subdomains;
const write = count => {
    const offset = wasm.mesh_values(4 * count) >>> 0;
    const values = new Float64Array(wasm.memory.buffer, offset, 4 * count);
    for (let k = 0; k < count; k++) {
        // Every other subdomain, so that no two grains share one.
        const [a, b, c] = [nx, ny, nz].map(n => Math.floor(n / 2) - 1);
        const t = [1 + 2 * (k % a), 1 + 2 * (Math.floor(k / a) % b), 1 + 2 * (Math.floor(k / (a * b)) % c)];
        values.set([(t[0] * ny + t[1]) * nz + t[2], 0, 0, 0], 4 * k);
    }
};
assert.ok((nx / 2 - 1) * (ny / 2 - 1) * (nz / 2 - 1) >= 65536, `${units.subdomains}`);
write(65536);
const size = Number(wasm.dem_units_occupancy(65536));
assert.equal(size, 2 * 8 * 65536);
const used = wasm.memory.buffer.byteLength;
assert.ok(used < 96 * 2 ** 20, `${used} bytes`);
write(65537);
assert.equal(Number(wasm.dem_units_occupancy(65537)), -1);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`dem_subdomains.mjs: ${rows} rows, ${skipped} without their owner; ${size / 2} subdomains for 65536 grains in ${(used / 2 ** 20).toFixed(1)} MiB`);
