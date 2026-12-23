// Run from the repository root after building the Wasm module. Replays sph-splashsurf.csv (the particle files and
// command lines of the real ChFsiSplashsurfSPH) through createSplashsurf: the texts are equal byte for byte.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSplashsurf } from "../web/chrono.mjs";

const wasmFile = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const s = await createSplashsurf(await readFile(wasmFile));
const parse = csv => csv.trim().split("\n").map(l => l.split(",").map(Number));
const text = v => new TextDecoder().decode(Uint8Array.from(v));
const cases = new Map();
const at = id => cases.get(id) ?? cases.set(id, { points: [] }).get(id);
for (const r of parse(await readFile(new URL("sph-splashsurf.csv", import.meta.url), "utf8"))) {
    const c = at(r[1]), v = r.slice(2);
    if (r[0] === 2) c.points.push(v);
    else if (r[0] === 3) c.file = text(v);
    else if (r[0] === 4) c.settings = v;
    else if (r[0] === 5) c.args = text(v);
    else if (r[0] === 6) c.command = text(v);
}
let n = 0;
for (const c of cases.values()) {
    if (c.file !== undefined) { assert.equal(s.particleFile(c.points), c.file); n++; }
    if (c.command !== undefined) {
        const [radius, smoothingLength, cubeSize, surfaceThreshold, quiet] = c.settings;
        assert.equal(s.command({ radius, smoothingLength, cubeSize, surfaceThreshold, arguments: c.args }, "fluid.json", "surface.obj", { quiet: quiet !== 0 }), c.command);
        n++;
    }
}
assert.equal(n, 7);
assert.throws(() => s.particleFile([]));
assert.throws(() => s.command({ radius: -1 }, "a", "b"));
// The largest accepted file (2^16 particles) and one above it.
const big = Array.from({ length: 2 ** 16 }, (_, i) => [i * 1e-3, -i, 0.5]);
assert.ok(s.particleFile(big).length > 2 ** 16);
assert.throws(() => s.particleFile([...big, [0, 0, 0]]));
console.log(`sph_splashsurf: ${n} texts equal`);
