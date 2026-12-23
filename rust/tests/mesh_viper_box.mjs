// Replay tests/mesh-viper-box.csv through Wasm: the Viper wheel collision mesh over a fixed
// box (src/tests/rust/mesh-viper-box.sh), the whole mesh and each triangle alone.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, parseConnectedObj } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
// Bullet's single-precision arithmetic is repeated; only the last bit of the envelope removal may differ.
const TOL = 1e-12;

const obj = await readFile(new URL("../../data/robot/viper/col/viper_wheel.obj", import.meta.url), "utf8");
const parsed = (await parseConnectedObj(module, obj, { loadNormals: false })).mesh;
const vertices = [];
for (let i = 0; i < parsed.positions.length; i += 3) vertices.push(Array.from(parsed.positions.subarray(i, i + 3)));
const triangles = [];
for (let i = 0; i < parsed.indices.length; i += 3) triangles.push(Array.from(parsed.indices.subarray(i, i + 3)));

const groups = [];
for (const line of (await readFile(new URL("mesh-viper-box.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const x = line.split(",").map(Number);
    const [kind, face] = x;
    if (!groups.length || groups.at(-1).kind !== kind || groups.at(-1).face !== face) {
        groups.push({ kind, face, corners: x.slice(2, 11), rows: [] });
    }
    if (x[11] > 0) groups.at(-1).rows.push(x.slice(12, 22));
}
assert.equal(groups.length, 1 + triangles.length);

let worst = 0;
for (const { kind, face, corners, rows } of groups) {
    const world = await createSystem(module);
    world.setNsc({});
    // ChSystemNSC solves with PSOR.
    world.setJointSolver("chrono-psor");
    const floor = world.addBody({ fixed: true, box: [4, 4, 0.2], position: [0, 0, -0.1] });
    world.setCollisionEnvelope(floor, 0.01);
    world.setMeshBoxMargin(floor, 0.005);
    let mesh;
    if (kind === 0) {
        mesh = { vertices, triangles, sweepRadius: 0.005 };
    } else {
        const points = triangles[face].map(i => vertices[i]);
        assert.deepEqual(points.flat(), corners, `face ${face}`);
        mesh = { vertices: points, triangles: [[0, 1, 2]], sweepRadius: 0.005 };
    }
    const wheel = world.addBody({ mass: 1, position: [0, 0, 0.2479], mesh });
    world.setCollisionEnvelope(wheel, 0.01);
    const actual = world.contacts().map(h => {
        const [p, q, n] = h.a === wheel ? [h.pointA, h.pointB, h.normal] : [h.pointB, h.pointA, h.normal.map(v => -v)];
        return [h.depth, ...p, ...q, ...n];
    });
    assert.equal(actual.length, rows.length, `kind ${kind} face ${face}`);
    const used = new Array(actual.length).fill(false);
    for (const e of rows) {
        let best = -1, err = Infinity;
        actual.forEach((a, i) => {
            if (used[i]) return;
            const d = Math.max(...a.map((v, k) => Math.abs(v - e[k])));
            if (d < err) [best, err] = [i, d];
        });
        used[best] = true;
        worst = Math.max(worst, err);
        assert.ok(err <= TOL, `kind ${kind} face ${face}: error ${err}`);
    }
}
console.log(`mesh_viper_box: ${groups.length} queries, largest error ${worst}`);
