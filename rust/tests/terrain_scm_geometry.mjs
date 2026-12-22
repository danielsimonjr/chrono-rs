// Replays terrain-scm-geometry.csv (src/tests/rust/terrain-scm-geometry.sh)
// through Wasm: SCMTerrain GetHeight, GetNormal, GetInitHeight, GetInitNormal
// and GetPoint of a bump64.bmp height map and a flat patch in a raised, yawed
// and rolled reference frame, inside the patch and beyond its edge, and a
// height map in the identity frame queried exactly halfway between nodes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Double node levels on both sides (CH_USE_SCM_DOUBLE=ON in the generator);
// the same bound as terrain_scm_geometry.rs.
const TOL = 1e-11;
const rows = (await readFile(new URL("terrain-scm-geometry.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 340);

// bump64.bmp: 8-bit gray palette, rows stored bottom-up, top row first here.
const bmp = await readFile(new URL("../../data/vehicle/terrain/height_maps/bump64.bmp", import.meta.url));
const view = new DataView(bmp.buffer, bmp.byteOffset);
const [offset, width, height] = [view.getUint32(10, true), view.getInt32(18, true), view.getInt32(22, true)];
assert.equal(view.getUint16(28, true), 8);
const stride = Math.ceil(width / 4) * 4;
const pixels = new Uint8Array(width * height);
for (let r = 0; r < height; r++)
    for (let c = 0; c < width; c++) pixels[r * width + c] = bmp[54 + 4 * bmp[offset + (height - 1 - r) * stride + c]];

const half = Math.PI / 360;
const [cz, sz, cx, sx] = [Math.cos(20 * half), Math.sin(20 * half), Math.cos(3 * half), Math.sin(3 * half)];
// Rotation of 20 degrees about Z, then 3 degrees about X.
const referenceFrame = { position: [1, -2, 0.5], rotation: [cz * cx, cz * sx, sz * sx, sz * cx] };
// SCMLoader::Initialize(sizeX, sizeY, delta): 2 nx + 1 by 2 ny + 1 nodes, spacing sizeX / (2 nx).
function lattice(sizeX, sizeY, delta) {
    const [nx, ny] = [Math.ceil(sizeX / 2 / delta), Math.ceil(sizeY / 2 / delta)];
    const spacing = sizeX / (2 * nx);
    return { origin: [-nx * spacing, -ny * spacing, 0], columns: 2 * nx + 1, rows: 2 * ny + 1, spacing };
}
const heightMap = { width, height, pixels, min: -0.3, max: 0.5 };
const terrains = [
    { ...lattice(6.1, 4.3, 0.125), heightMap, referenceFrame },
    { ...lattice(5, 3, 0.1), referenceFrame },
    // Identity frame, for queries exactly halfway between nodes.
    { ...lattice(6, 4, 0.125), heightMap },
];

const world = await createSystem(module);
assert.throws(() => world.scmTerrainQuery([0, 0, 0]), RangeError);
// A grid needs a participant; this one stays far above the soil and no step runs.
const probe = world.addBody({ fixed: true, position: [0, 0, 50], box: [0.2, 0.2, 0.2] });
let worst = 0;
// The compiledQuirks option of the grid selects the compiled GetPoint; without it
// the documented GetPoint stays on the surface.
for (const compiledQuirks of [true, false]) {
    let current = -1;
    for (const r of rows) {
        if (r[0] !== current) {
            current = r[0];
            world.setScm({ ...terrains[current], bodies: [probe], compiledQuirks });
        }
        const s = world.scmTerrainQuery(r.slice(2, 5));
        const actual = [s.height, ...s.normal, s.initialHeight, ...s.initialNormal, ...s.point];
        actual.forEach((a, k) => {
            // The documented point lies on the surface: its Z is the height. In the tilted
            // frame its X and Y move with the level; the table holds only the compiled point.
            if (!compiledQuirks && (k === 8 || k === 9)) return;
            const expected = !compiledQuirks && k === 10 ? r[5] : r[5 + k];
            const err = Math.abs(a - expected);
            assert.ok(err <= TOL, `terrain ${r[0]} query ${r[1]} field ${k}: ${a} vs ${expected}`);
            worst = Math.max(worst, err);
        });
    }
}
console.log(`SCMTerrain geometry Wasm: ${rows.length} queries, largest error ${worst}`);

// After one step a plate has pressed node (1, 1) of a sloped 3 x 3 grid (the
// scene of scm_heights.mjs): the current and the initial fields now differ,
// and each matches the node geometry that scmWorldSurface reports.
{
    const plate = world.addBody({ fixed: true, position: [2.5, -0.5, 13 / 16], box: [0.2, 0.2, 0.25] });
    const heightMap = { width: 2, height: 2, pixels: [64, 192, 0, 128], min: -3 / 16, max: -3 / 16 + 255 / 512 };
    world.setScm({ columns: 3, rows: 3, spacing: 0.5, origin: [2, -1, 0.75], heightMap,
        soil: { kPhi: 1000, n: 1, elastic: 10000 }, bodies: [plate] });
    world.step(0.01);
    let pressed = 0, tilted = 0;
    for (let row = 0; row < 3; row++) for (let column = 0; column < 3; column++) {
        const node = world.scmWorldSurface(column, row);
        const q = world.scmTerrainQuery([node.position[0], node.position[1], 5]);
        assert.equal(q.height, node.position[2]);
        assert.equal(q.initialHeight, node.initialPosition[2]);
        assert.deepEqual(q.normal, node.normal);
        assert.deepEqual(q.initialNormal, node.initialNormal);
        assert.deepEqual(q.point, node.position);
        if (q.height !== q.initialHeight) pressed++;
        if (q.normal.some((v, i) => v !== q.initialNormal[i])) tilted++;
    }
    assert.equal(pressed, 1);
    assert.equal(tilted, 4);
}
world.setScm({ ...terrains[1], bodies: [probe] });

// Rejected queries leave the terrain unchanged.
const before = world.checkpoint();
for (const location of [[NaN, 0, 0], [0, 0, Infinity], [0, 0], [0, 0, 0, 0], "000"])
    assert.throws(() => world.scmTerrainQuery(location), RangeError);
assert.deepEqual(world.checkpoint(), before);
// Far beyond the flat patch the plane and its normal continue.
const far = world.scmTerrainQuery([1e300, -1e300, 0]);
assert.deepEqual(far.normal, world.scmTerrainQuery([1, -2, 0]).normal);
assert.ok(far.normal.every(Number.isFinite) && Number.isFinite(far.height));
