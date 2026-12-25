// Replay the SPH sprites of ChFsiSphRender through Wasm: the same table (fsi-sph-render.csv) and the same
// exact f32 comparison as fsi_sph_render.rs, then sprites in the scene of a manager.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fsi-sph-render.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const sm = await createSensorManager(module);

let compared = 0;
for (const c of rows.filter(r => r[0] === 0)) {
    const [, id, markers, count, templates, spacing, jx, jy, jz, ox, oy, oz] = c;
    const points = [];
    for (let i = 12 + 3 * templates; i < c.length; i += 3) points.push(c.slice(i, i + 3));
    assert.equal(points.length, markers);
    const sprites = sm.fsiSprites(points, { count, templates, spacing, jitter: [jx, jy, jz], origin: [ox, oy, oz] });
    const expected = rows.filter(r => r[0] === 1 && r[1] === id);
    assert.equal(sprites.length, expected.length);
    sprites.forEach((s, i) => {
        const r = expected[i];
        assert.equal(s.template, r[3]);
        assert.deepEqual(s.position, [r[5], r[6], r[7]].map(Math.fround));
        compared++;
    });
}
assert.equal(compared, 169);
let estimates = 0;
// The compiled C++ for every row; the documented default saturates where the estimate overflows to infinity.
for (const r of rows.filter(r => r[0] === 2)) {
    assert.equal(sm.fsiRenderCount(r[1], r[2], r[3], { compiledQuirks: true }), r[4]);
    const infinite = r[1] * (r[2] / Math.max(Math.fround(r[3]), 1e-12)) ** 3 === Infinity;
    assert.equal(sm.fsiRenderCount(r[1], r[2], r[3]), infinite ? 2 ** 64 : r[4]);
    estimates++;
}
assert.equal(estimates, 18);
assert.equal(sm.fsiRenderCount(5, 1e300, 1e-30), 2 ** 64);
assert.equal(sm.fsiRenderCount(5, 1e300, 1e-30, { compiledQuirks: true }), 1);
// The largest sprite count and one above.
assert.equal(sm.fsiSprites([[0, 0, 0]], { count: 1 << 16, templates: 1 }).length, 1 << 16);
assert.throws(() => sm.fsiSprites([[0, 0, 0]], { count: (1 << 16) + 1, templates: 1 }));

// Two markers drawn as squares of 2 cm, found by rays from above.
const m = sm.manager();
const square = { vertices: [[-0.01, -0.01, 0], [0.01, -0.01, 0], [0.01, 0.01, 0], [-0.01, 0.01, 0]], faces: [[0, 1, 2], [0, 2, 3]] };
const markers = [[0.25, 0, 1], [-0.25, 0.125, 1.5]];
const handle = m.attachFsiSphSystem({ markers, initialSpacing: 0.01, spriteShapes: [square], spritePositionJitter: [0, 0, 0],
    renderParticleSpacing: 0.01 });
assert.equal(handle, 0);
assert.deepEqual(m.fsiSphMarkers(handle), markers);
assert.equal(m.fsiSphMarkers(7), null);
assert.equal(m.reconstructScenes(), 2);
assert.ok(Math.abs(m.ray([0.25, 0, 5], [0, 0, -1]) - 4) < 1e-6);
assert.ok(Math.abs(m.ray([-0.25, 0.125, 5], [0, 0, -1]) - 3.5) < 1e-6);
assert.equal(m.ray([0, 0, 5], [0, 0, -1]), null);
assert.equal(m.updateFsiSphMarkers(handle, [[0, 0, 2], [1, 1, 1]]), true);
assert.throws(() => m.updateFsiSphMarkers(handle, [[0, 0]]), RangeError);
assert.equal(m.updateFsiSphMarkers(7, [[0, 0, 0]]), false);
assert.equal(m.reconstructScenes(), 2);
assert.ok(Math.abs(m.ray([0, 0, 5], [0, 0, -1]) - 3) < 1e-6);
assert.deepEqual(m.fsiSphMarkers(handle), [[0, 0, 2], [1, 1, 1]]);
assert.equal(m.detachFsiSphSystem(handle), true);
assert.equal(m.fsiSphMarkers(handle), null);
assert.equal(m.detachFsiSphSystem(handle), false);
assert.equal(m.reconstructScenes(), 0);
assert.equal(m.numReconstructions(), 3);
assert.throws(() => m.attachFsiSphSystem({ markers, initialSpacing: 0.01, spriteShapes: [{ ...square, faces: [[0, 1, 9]] }],
    renderParticleSpacing: 0.01 }));
// A cloud of too many sprites keeps the old scene.
m.attachFsiSphSystem({ markers, initialSpacing: 1, spriteShapes: [square], renderParticleSpacing: 0.01 });
assert.throws(() => m.reconstructScenes());
assert.equal(m.numReconstructions(), 3);
m.dispose();
// The largest scene of sprites, 2^16, and one above, within 96 MiB of memory.
const big = sm.manager();
const count = 1 << 16;
const cloud = Array.from({ length: count }, (_, i) => [(i % 512) * 0.05, Math.floor(i / 512) * 0.05, 0]);
big.attachFsiSphSystem({ markers: cloud, initialSpacing: 0.01, spriteShapes: [square], spritePositionJitter: [0, 0, 0],
    renderParticleSpacing: 0.01 });
assert.equal(big.reconstructScenes(), count);
// A rebuild holds the old and the new scene at once.
assert.equal(big.reconstructScenes(), count);
assert.ok(Math.abs(big.ray([0.05, 0.05, 5], [0, 0, -1]) - 5) < 1e-6);
// One marker more is refused by the source; a second source passes the sprite limit of the scene.
assert.equal(big.updateFsiSphMarkers(0, [...cloud, [0, 0, 1]]), false);
big.attachFsiSphSystem({ markers: [[0, 0, 1]], initialSpacing: 0.01, spriteShapes: [square], renderParticleSpacing: 0.01 });
assert.throws(() => big.reconstructScenes());
assert.equal(big.numReconstructions(), 2);
const memory = sm.memoryBytes();
assert.ok(memory < 96 * 2 ** 20, `${memory} bytes`);
big.dispose();
console.log(`fsi_sph_render.mjs: ${compared} sprites, ${estimates} counts`);

// Repeated attachments stay bounded: the SPH budget of all managers (2^20 units, one for each marker) refuses
// the source that would exceed it, the memory stays below 96 MiB, and a clear frees the budget again.
{
    const big = Array.from({ length: 1 << 16 }, (_, i) => [i, 0, 0]);
    const tri = { vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]], faces: [[0, 1, 2]] };
    const managers = [sm.manager(), sm.manager()];
    let attached = 0;
    let refused = false;
    for (let k = 0; k < 64 && !refused; k++) {
        try {
            managers[k % 2].attachFsiSphSystem({ markers: big, initialSpacing: 0.01, spriteShapes: [tri] });
            attached++;
        } catch {
            refused = true;
        }
    }
    assert.ok(refused && attached >= 14 && attached <= 15, `${attached} sources`);
    assert.equal(managers[0].updateFsiSphMarkers(0, [...big, ...big]), false);
    assert.ok(sm.memoryBytes() < 96 * 2 ** 20, `${sm.memoryBytes()} bytes`);
    managers.forEach(m => m.clearFsiSphSystems());
    assert.ok(managers[0].attachFsiSphSystem({ markers: big, initialSpacing: 0.01, spriteShapes: [tri] }) >= 0);
    managers.forEach(m => m.dispose());
}
