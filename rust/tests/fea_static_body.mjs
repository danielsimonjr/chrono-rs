// A free rigid body supported by three independent tetrahedral tips.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-static-body.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);

function cross([x, y, z], [u, v, w]) {
    return [y * w - z * v, z * u - x * w, x * v - y * u];
}

function rotate([w, ...axis], vector) {
    const first = cross(axis, vector);
    const second = cross(axis, first);
    return vector.map((v, i) => v + 2 * (w * first[i] + second[i]));
}

const tolerance = 1e-10;
const mesh = await createMesh(module);
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const links = points.slice(0, 3).map(position => {
    const ids = points.map((p, i) => mesh.addNode(p.map((v, j) => v + position[j]), i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    return { node: ids[3], position, rotation: [1, 0, 0, 0], axes: [true, true, true] };
});
let pose = { position: [0, 0, 1], rotation: [1, 0, 0, 0] };

for (const [index, row] of rows.entries()) {
    const trial = index + 1;
    assert.deepEqual([row.length, row[0]], [39, trial]);
    const body = { ...pose, mass: 1, force: row.slice(1, 4), torque: [0, 0, 0] };
    const { position, rotation, corrections, forces } = mesh.solveStaticBody(body, links, 100, tolerance);
    assert.equal(corrections, row[38], `trial ${trial}`);
    assert.deepEqual(forces.map(f => f.length), [3, 3, 3]);
    assert.equal(mesh.time, 0);
    assert.ok(Math.abs(Math.hypot(...rotation) - 1) < 1e-13);
    const tips = links.map(link => mesh.node(link.node).position);
    const [w, x, y, z] = rotation;
    const local = forces.map(f => rotate([w, -x, -y, -z], f));
    const state = [...position, ...rotation, ...tips.flat(), ...local.flat(), ...forces.flat()];
    assert.equal(state.length, 34);
    state.forEach((value, i) => {
        const expected = row[i + 4];
        assert.ok(Math.abs(value - expected) < (i < 16 ? 1e-10 : 1e-9),
            `trial ${trial}, column ${i + 4}: ${value} vs ${expected}`);
    });

    // Reactions act on the tips. Their opposites balance the external
    // body load and must produce no net moment about the moving center.
    const arms = links.map(link => rotate(rotation, link.position));
    const moments = arms.map((r, i) => cross(r, forces[i]));
    const internal = links.map((_, i) => mesh.tetraCorotated(i).forces[3]);
    for (const axis of [0, 1, 2]) {
        for (const i of [0, 1, 2]) {
            assert.ok(Math.abs(tips[i][axis] - position[axis] - arms[i][axis]) <= tolerance);
            assert.ok(Math.abs(internal[i][axis] + forces[i][axis]) <= tolerance);
        }
        assert.ok(Math.abs(body.force[axis] - forces.reduce((sum, f) => sum + f[axis], 0)) <= tolerance);
        assert.ok(Math.abs(moments.reduce((sum, m) => sum + m[axis], 0)) <= tolerance);
    }
    pose = { position, rotation };
}
