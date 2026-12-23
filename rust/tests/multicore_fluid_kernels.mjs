// Every function of ChFluidKernels.h at 81 compiled points
// (multicore-fluid-kernels.csv) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { multicoreFluidKernels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-fluid-kernels.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 81);

// Declared before any comparison: differences relative to the largest
// magnitude of the same function at the same smoothing length. Native
// results agree to the last bit; pow of the Wasm math library may differ
// in the last bits.
const TOL = 1e-14;
const flat = k => [k.mpmWeight, k.cubicSpline, ...k.gradCubicSpline, k.poly6, ...k.gradPoly6, k.spiky, ...k.gradSpiky,
    k.unormalizedSpiky, ...k.unormalizedGradSpiky, ...k.viscosity, ...k.grad2Viscosity, k.kernel, k.grad2Poly6];
const scale = (h, j) => rows.filter(r => r[0] === h).reduce((m, r) => Math.max(m, Math.abs(r[5 + j])), Number.MIN_VALUE);
let worst = 0;
for (const row of rows) {
    const [h, distance, ...rest] = row;
    const got = flat(await multicoreFluidKernels(module, { h, distance, displacement: rest.slice(0, 3), compiledQuirks: true }));
    assert.equal(got.length, 25);
    got.forEach((v, j) => {
        const e = Math.abs(v - row[5 + j]) / scale(h, j);
        worst = Math.max(worst, e);
        assert.ok(e < TOL, `h ${h} d ${distance} value ${j}: ${v} vs ${row[5 + j]}`);
    });
    // Documented: poly6 vanishes past h; grad_spiky is divided by d.
    const documented = await multicoreFluidKernels(module, { h, distance, displacement: rest.slice(0, 3) });
    if (distance > h) assert.equal(documented.poly6, 0);
    else assert.ok(Math.abs(documented.poly6 - row[10]) / scale(h, 5) < TOL);
}

// Rejections.
for (const bad of [{ h: 0, distance: .1 }, { h: 1, distance: -.1 }, { h: 1, distance: NaN }, { h: 1, distance: 0 }]) {
    await assert.rejects(multicoreFluidKernels(module, { ...bad, displacement: [0, 0, 0] }));
}
console.log(`multicore fluid kernels: 81 points, largest error ${worst}`);
