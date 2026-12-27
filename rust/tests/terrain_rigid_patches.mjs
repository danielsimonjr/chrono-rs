// Replays terrain-rigid-patches.csv (RigidTerrain.cpp) through Wasm: patch
// records and ground bodies, RemovePatch and BindPatch, the ChTerrain
// functors, the point-cloud patch and the mesh exports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRigidTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("terrain-rigid-patches.csv", import.meta.url), "utf8");
const obj = await readFile(new URL("../../data/vehicle/terrain/meshes/halfround_100mm.obj", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 5028);
// Same declarations and reasons as terrain_rigid_patches.rs.
const TOL = 1e-11;
const SOUP_TOL = 5e-7;

const f = Math.fround;
const z = a => [Math.cos(a / 2), 0, 0, Math.sin(a / 2)];
const x = a => [Math.cos(a / 2), Math.sin(a / 2), 0, 0];
const y = a => [Math.cos(a / 2), 0, Math.sin(a / 2), 0];
const near = (a, e, tol, ctx) => assert.ok(Math.abs(a - e) <= tol, `${ctx}: ${a} vs ${e}`);

function cloud() {
    const points = [];
    for (let i = 0; i <= 40; i++) {
        for (let j = 0; j <= 32; j++) {
            const px = -5.2 + i * 0.26, py = -4.2 + j * 0.2625;
            points.push([px, py, 0.4 * Math.sin(0.9 * px) * Math.cos(0.6 * py) + (px > 1 ? 0.5 : 0) +
                0.002 * ((i * 7 + j * 3) % 5)]);
        }
    }
    return points;
}

function checkPatches(scene, t) {
    let n = 0;
    for (const r of rows.filter(r => r[0] === 1 && r[1] === scene)) {
        const p = t.patch(r[2]);
        const ctx = `scene ${scene} patch ${r[2]}`;
        assert.equal(p.type, ["BOX", "MESH", "HEIGHT_MAP"][r[3]], ctx);
        assert.equal(p.name, `patch_${r[4]}`, ctx);
        assert.equal(p.friction, r[5], ctx);
        assert.equal(p.visualize, r[6] === 1, ctx);
        assert.deepEqual(p.color, [r[7], r[8], r[9]], ctx);
        assert.equal(p.texture !== null, r[10] === 1, ctx);
        assert.deepEqual(p.texture?.scale ?? [1, 1], [r[11], r[12]], ctx);
        near(p.radius, r[24], TOL, ctx);
        if (r[21] === 0) {
            assert.equal(p.groundBody, null, ctx);
        } else {
            const b = t.groundBody(p.groundBody);
            assert.deepEqual(b.position, [r[13], r[14], r[15]], ctx);
            b.rotation.forEach((q, k) => near(q, r[16 + k], TOL, ctx));
            assert.equal(b.fixed, r[20] === 1, ctx);
            assert.equal(b.family, r[21], ctx);
            assert.equal(b.mask, r[22], ctx);
        }
        const shapes = rows.filter(s => s[0] === 2 && s[1] === scene && s[2] === r[2]);
        assert.equal(shapes.length, r[23], ctx);
        if (p.type === "BOX") {
            const tiles = t.tiles(r[2]);
            assert.equal(tiles.length, shapes.length, ctx);
            tiles.forEach((tile, k) => [...tile.center, ...tile.size].forEach((v, m) => near(v, shapes[k][4 + m], TOL, ctx)));
        } else {
            assert.equal(p.tiles, 0, ctx);
        }
        n++;
    }
    return n;
}

function checkQueries(scene, t) {
    let n = 0, worst = 0;
    for (const r of rows.filter(r => r[0] === 3 && r[1] === scene)) {
        const loc = [r[3], r[4], r[5]];
        const q = t.query(loc);
        const ctx = `scene ${scene} query ${r[2]}`;
        assert.equal(q.hit, r[6] === 1, ctx);
        const soup = r[14] === f(0.7) && r[6] === 1;
        [q.height, ...q.point, ...q.normal].forEach((v, k) => {
            near(v, r[7 + k], soup ? SOUP_TOL : TOL, `${ctx} field ${k}`);
            worst = Math.max(worst, Math.abs(v - r[7 + k]));
        });
        assert.equal(q.friction, r[14], ctx);
        assert.equal(t.height(loc), q.height, ctx);
        assert.deepEqual(t.point(loc), q.point, ctx);
        assert.deepEqual(t.normal(loc), q.normal, ctx);
        assert.equal(t.coefficientFriction(loc), q.friction, ctx);
        n++;
    }
    return [n, worst];
}

function fnv48(files) {
    let h = 0xcbf29ce484222325n, bytes = 0;
    for (const text of files) {
        for (const c of new TextEncoder().encode(text)) {
            h ^= BigInt(c);
            h = (h * 0x100000001b3n) & 0xffffffffffffffffn;
        }
        bytes += new TextEncoder().encode(text).length;
    }
    return [bytes, Number(h & ((1n << 48n) - 1n))];
}

{
    const t = await createRigidTerrain(module);
    const a = t.addBoxPatch({ position: [1, 2, 0.3], rotation: z(0.4) }, 6, 4, { thickness: 0.5, friction: f(0.9) });
    const b = t.addBoxPatch({ position: [-5, 0, 0] }, 7, 3.2, { thickness: 2, tile: 1.5, friction: f(0.55) });
    assert.equal(t.addMesh(obj, { position: [3, -2, 0.25], rotation: z(0.4) },
        { sweep: 0.01, friction: f(0.6), name: "halfround_100mm" }), 2);
    const lv = rows.find(r => r[0] === 8);
    const h = t.addHeightMap(Uint16Array.from(lv.slice(4)), lv[2], { position: [0, 6, 0.1], rotation: x(0.1) },
        { length: 4, width: 2, hMin: -0.2, hMax: 0.3, friction: f(0.7), connected: false, name: "slope" });
    t.setVisualization(h, false);
    t.setColor(a, [0.2, 0.4, 0.6]);
    t.setTexture(b, "slope.bmp", 2, 3);
    t.setCollisionFamily(5);
    assert.equal(t.initialize(), true);
    assert.equal(checkPatches(10, t), 4);
    const [n, worst] = checkQueries(10, t);
    assert.equal(n, 102);
    // The envelope moves the height on a slope, and its default gives the compiled values again.
    const slope = rows.find(r => r[0] === 3 && r[1] === 10 && r[6] === 1 && Math.abs(r[13]) < 0.999).slice(3, 6);
    const height = t.height(slope);
    for (const bad of [-1e-9, 1 + 1e-9, NaN, Infinity]) assert.throws(() => t.setMeshEnvelope(bad), RangeError);
    assert.equal(t.height(slope), height);
    t.setMeshEnvelope(0);
    assert.ok(Math.abs(t.height(slope) - height) > 1e-5);
    t.setMeshEnvelope(0.03);
    assert.equal(checkQueries(10, t)[0], 102);
    for (const [kind, files] of [[0, t.exportMeshWavefront()], [1, t.exportMeshPovray(false)]]) {
        const r = rows.find(r => r[0] === 7 && r[2] === kind);
        assert.deepEqual(Object.keys(files), kind === 0 ? ["halfround_100mm.obj", "slope.obj"]
            : ["halfround_100mm.inc", "slope.inc"]);
        assert.deepEqual(fnv48(Object.values(files)), [r[4], r[5]], `export ${kind}`);
    }
    assert.throws(() => t.exportMeshPovray(true));
    // Scene 11: RemovePatch decrements the count; the new box repeats patch_4.
    const removed = t.patch(b).groundBody;
    t.removePatch(b);
    assert.equal(t.groundBody(removed).mask, 0);
    const c = t.addBoxPatch({ position: [4, 4, -0.2] }, 2, 2, { thickness: 0.3, tile: 0.7, friction: f(0.4) });
    assert.equal(t.bindPatch(c), true);
    assert.equal(checkPatches(11, t), 4);
    assert.equal(checkQueries(11, t)[0], 11);
    // Rejections leave the patches unchanged.
    const before = JSON.stringify([0, 1, 2, 3].map(i => t.patch(i)));
    assert.throws(() => t.setCollisionFamily(16));
    assert.throws(() => t.removePatch(9));
    assert.throws(() => t.setColor(9, [1, 1, 1]));
    assert.throws(() => t.setMeshName(0, "box"));
    assert.throws(() => t.setConnectedMesh(0, false));
    assert.throws(() => t.addBoxPatch({}, 2, 2, { thickness: 0 }));
    assert.throws(() => t.addBoxPatch({}, 2e6, 2e6, { tile: 1 }));
    assert.equal(t.patchCount, 4);
    assert.equal(JSON.stringify([0, 1, 2, 3].map(i => t.patch(i))), before);
    console.log(`scene 10: ${n} queries, largest error ${worst}`);
}
{
    const t = await createRigidTerrain(module);
    assert.equal(t.initialize(), false);
    const p = t.addBoxPatch({}, 2, 2, { friction: f(0.8) });
    assert.equal(t.bindPatch(p), false);
    assert.equal(checkPatches(12, t), 1);
    assert.equal(t.initialize(), true);
    assert.equal(checkPatches(13, t), 1);
}
{
    const t = await createRigidTerrain(module);
    t.addBox({ position: [0, 0, 0.2], rotation: y(0.1) }, 4, 4, f(0.5));
    t.initialize();
    t.registerHeightFunctor(l => 0.1 * l[0] - 0.2 * l[1]);
    assert.equal(checkQueries(14, t)[0], 4);
    t.registerPointFunctor(l => [l[0], l[1], 0.3 * l[0]]);
    const n = Math.hypot(-0.1, 0.2, 1);
    t.registerNormalFunctor(() => [-0.1 / n, 0.2 / n, 1 / n]);
    t.registerFrictionFunctor(l => 0.3 + 0.01 * l[0]);
    assert.equal(checkQueries(15, t)[0], 4);
    assert.equal(t.contactFriction([1, 0, 0], 0.2), null);
    t.useLocationDependentFriction(true);
    assert.equal(t.contactFriction([1, 0, 0], 0.9), f(0.31));
}
{
    const t = await createRigidTerrain(module);
    const points = cloud();
    const p = t.addPointCloud(points, { position: [0.5, -0.3, 0.1], rotation: z(0.2) }, { length: 10, width: 8,
        unrefinedResolution: 8, heightmapResolution: 20, maxRefinements: 3, refineAngleLimit: 10,
        smoothingFactor: 0.25, maxEdgeLength: 0.4, sweep: 0.001, compiledQuirks: true, friction: f(0.65) });
    t.addPointCloud(points, { position: [30, 0, 0] }, { length: 10, width: 8, unrefinedResolution: 30,
        heightmapResolution: 20, maxRefinements: 0, refineAngleLimit: 30, smoothingFactor: 0, maxEdgeLength: 1,
        sweep: 0, compiledQuirks: true, friction: f(0.35) });
    assert.equal(t.patch(p).type, "MESH");
    for (const scene of [16, 17]) {
        const head = rows.find(r => r[0] === 4 && r[1] === scene);
        near(t.patch(scene - 16).radius, head[4], TOL, `scene ${scene}`);
    }
    const [n16] = checkQueries(16, t), [n17] = checkQueries(17, t);
    assert.deepEqual([n16, n17], [117, 54]);
    assert.throws(() => t.addPointCloud([], {}, { length: 1, width: 1, unrefinedResolution: 1, heightmapResolution: 1 }));
    assert.throws(() => t.addPointCloud(points, {}, { length: 10, width: 8, unrefinedResolution: 8,
        heightmapResolution: 1025 }));
    assert.equal(t.patchCount, 2);
}
{
    // The largest accepted cloud and grid stay below 96 MiB of Wasm memory; one more point is refused.
    const t = await createRigidTerrain(module);
    const n = 1 << 19, side = 1 << 9;
    const big = Array.from({ length: n }, (_, k) => [(k % side) / side * 10 - 5, Math.floor(k / side) / 1024 * 8 - 4,
        0.1 * Math.sin(k)]);
    const options = { length: 10, width: 8, unrefinedResolution: 8, heightmapResolution: 1024, maxRefinements: 0,
        smoothingFactor: 0 };
    assert.equal(t.addPointCloud(big, {}, options), 0);
    big.push([0, 0, 0]);
    assert.throws(() => t.addPointCloud(big, {}, options));
    assert.equal(t.patchCount, 1);
    const bytes = t.memoryBytes();
    assert.ok(bytes < 96 * 1024 * 1024, `memory ${bytes}`);
}
console.log("terrain-rigid-patches: Wasm replay passed");
