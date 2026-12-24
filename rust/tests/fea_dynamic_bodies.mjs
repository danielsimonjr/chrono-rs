// Two moving bodies on deformable supports coupled by an axial bar.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-dynamic-bodies.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 32);

function cross([x, y, z], [u, v, w]) {
    return [y * w - z * v, z * u - x * w, x * v - y * u];
}

function toLocal([w, x, y, z], vector) {
    const axis = [-x, -y, -z];
    const first = cross(axis, vector);
    const second = cross(axis, first);
    return vector.map((v, i) => v + 2 * (w * first[i] + second[i]));
}

const dt = 1 / 128;
const mesh = await createMesh(module);
mesh.setCorotated(true);
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const bodies = [0, 3].map(x => ({
    mass: 2, inertia: [1, 2, 3], position: [x, 0, 1], rotation: [1, 0, 0, 0],
}));
bodies[0].force = [1, 2, -0.5];
bodies[1].inertiaXY = [0.01, -0.02, 0.015];
const links = bodies.flatMap((_, body) => points.slice(0, 3).map(position => {
    const ids = points.map(([x, y, z], i) =>
        mesh.addNode([3 * body + position[0] + x, position[1] + y, z], i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    return { body, node: ids[3], position };
}));
mesh.addBar(3, 15, { area: 0.25, density: 16, young: 400 });

for (const [index, row] of rows.entries()) {
    const { states, forces } = mesh.stepChronoBodies(dt, bodies, links);
    assert.deepEqual([row.length, row[0], row[1]], [100, index + 1, mesh.time]);
    for (const [id, body] of bodies.entries()) {
        const next = states[id];
        const tips = links.filter(link => link.body === id).map(link => mesh.node(link.node));
        const world = forces.slice(3 * id, 3 * id + 3);
        const local = world.map(force => toLocal(body.rotation, force));
        const actual = [next.position, next.rotation, next.velocity, next.angularVelocity,
            ...tips.map(t => t.position), ...tips.map(t => t.velocity), ...local, ...world].flat();
        assert.equal(actual.length, 49);
        for (const [j, value] of actual.entries()) {
            const column = 2 + 49 * id + j;
            assert.ok(Math.abs(value - row[column]) < (j < 31 ? 1e-11 : 1e-9),
                `step ${index + 1}, column ${column}: ${value} vs ${row[column]}`);
        }
        Object.assign(body, next);
    }
}
