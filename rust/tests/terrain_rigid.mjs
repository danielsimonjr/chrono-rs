// Replays terrain-rigid.csv (FlatTerrain.cpp, RigidTerrain.cpp) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRigidTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("terrain-rigid.csv", import.meta.url), "utf8");
const obj = await readFile(new URL("../../data/vehicle/terrain/meshes/halfround_100mm.obj", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 2908);
// Same declaration and reason as terrain_rigid.rs.
const TOL = 1e-11;

const f = Math.fround;
const z = a => [Math.cos(a / 2), 0, 0, Math.sin(a / 2)];
const y = a => [Math.cos(a / 2), 0, Math.sin(a / 2), 0];
const x = a => [Math.cos(a / 2), Math.sin(a / 2), 0, 0];
const mul = ([aw, ax, ay, az], [bw, bx, by, bz]) => [
    aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw];

async function scene(s) {
    if (s === 0) return createRigidTerrain(module, { height: 0.3, friction: f(0.7) });
    const t = await createRigidTerrain(module);
    if (s === 1) {
        t.addBox({}, 20, 10, f(0.9));
        t.addBox({ position: [12, 3, 0.4], rotation: mul(z(0.5), y(-0.08)) }, 8, 4, f(0.5));
        t.addBox({ position: [-6, -3, 0] }, 6, 3, f(0.3));
    } else if (s === 2) {
        t.addBox({ position: [0, 0, -0.1] }, 30, 30, f(0.45));
        t.addMesh(obj, { position: [3, -2, 0.25], rotation: z(0.4) }, { friction: f(0.6) });
    } else if (s === 6) {
        const deg = Math.PI / 180;
        t.addMesh(obj, { position: [2, -1, 0.3], rotation: mul(x(5 * deg), y(-3 * deg)) }, { friction: f(0.35) });
    } else if (s === 5) {
        t.addMesh(obj, { position: [-1, 1, 0.1], rotation: z(-0.7) }, { sweep: 0.02, friction: f(0.65) });
    } else if (s === 4) {
        const json = await readFile(new URL("../../data/vehicle/terrain/RigidObstacle2.json", import.meta.url), "utf8");
        t.loadJSON(json, { "terrain/meshes/halfround_100mm.obj": obj });
    } else {
        const [, , range, width, height] = rows.find(r => r[0] === 3 && r[1] === -1000);
        assert.equal(range, 65535);
        const levels = new Uint16Array(width * height);
        for (let iy = 0; iy < height; iy++) levels.set(rows.find(r => r[0] === 3 && r[1] === -1 - iy).slice(2), iy * width);
        t.addHeightMap(levels, width, { position: [1, 2, 0.2], rotation: z(-0.3) },
            { length: 30, width: 20, hMin: -0.5, hMax: 1.5, friction: f(0.75) });
    }
    return t;
}

let worst = 0, count = 0;
for (let s = 0; s < 7; s++) {
    const t = await scene(s);
    for (const r of rows.filter(r => r[0] === s && r[1] >= 0)) {
        const q = t.query(r.slice(2, 5));
        if (s > 0) assert.equal(q.hit, r[5] === 1, `scene ${s} row ${r[1]}`);
        [q.height, ...q.point, ...q.normal].forEach((v, k) => {
            const err = Math.abs(v - r[6 + k]);
            assert.ok(err <= TOL, `scene ${s} row ${r[1]} field ${k}: ${v} vs ${r[6 + k]}`);
            worst = Math.max(worst, err);
        });
        assert.equal(q.friction, r[13]);
        count++;
    }
}
console.log(`${count} queries, largest error ${worst}`);

await assert.rejects(createRigidTerrain(module, { friction: -1 }), RangeError);
await assert.rejects(createRigidTerrain(module, { slope: 1 }), RangeError);
const t = await createRigidTerrain(module);
assert.throws(() => t.addBox({ rotation: y(Math.PI / 2) }, 1, 1), RangeError);
assert.throws(() => t.addMesh("v 0 0 0\nf 1 2 3\n", {}), RangeError);
assert.throws(() => t.addHeightMap(new Uint8Array(3), 2, {}, { length: 1, width: 1, hMin: 0, hMax: 1 }), RangeError);
assert.throws(() => t.query([0, NaN, 0]), RangeError);
assert.throws(() => t.loadJSON('{"Template": "RigidTerrain", "Patches": []', {}), RangeError);
assert.deepEqual(t.query([1, 2, 3]), { hit: false, height: 0, point: [1, 2, 0], normal: [0, 0, 1], friction: f(0.8) });
// An 8-bit white map reads as 16-bit 65535: the top lies at hMax.
t.addHeightMap(new Uint8Array([255, 255, 255, 255]), 2, {}, { length: 2, width: 2, hMin: 0, hMax: 1 });
assert.ok(Math.abs(t.query([0.2, 0.1, 5]).height - 1) < 1e-6);
assert.equal(t.query([0.2, 0.1, 0.5]).hit, false);

// Bounded memory: an oversized map is rejected before its mesh is built, and
// repeated patches stop at the patch and mesh-face limits.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const put = bytes => {
        const at = w.input_buffer(bytes.length);
        new Uint8Array(w.memory.buffer, at, bytes.length).set(bytes);
    };
    assert.ok(w.rigid_terrain_new(0, f(0.8)));
    put(new Uint8Array(2 * 4096 * 4096));
    assert.ok(!w.rigid_terrain_height_map(0, 0, 0, 1, 0, 0, 0, 4096, 10, 10, 0, 1, 0, 0.8));
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength} bytes`);
    const n = 181;
    put(new Uint8Array(2 * n * n));
    let maps = 0;
    while (maps < 20 && w.rigid_terrain_height_map(maps, 0, 0, 1, 0, 0, 0, n, 10, 10, 0, 1, 0, 0.8)) maps++;
    assert.equal(maps, 8);
    let boxes = 0;
    while (boxes < 5000 && w.rigid_terrain_box(boxes, 0, 0, 1, 0, 0, 0, 1, 1, 0.8)) boxes++;
    assert.equal(maps + boxes, 4096);
    assert.ok(w.memory.buffer.byteLength < 2 * 96 * 2 ** 20, `${w.memory.buffer.byteLength} bytes`);
}
