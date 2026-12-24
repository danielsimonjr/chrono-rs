// Two triangular surfaces meeting on their crossed edges (fea-surface-pair.sh).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-surface-pair.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 128);
const dt = 1 / 128, radii = [1 / 16, 1 / 16];
const points = [
    [-3 / 8, 0, 1 / 8], [5 / 8, 0, 1 / 8], [0, -1 / 2, 5 / 8],
    [0, -5 / 8, 0], [0, 3 / 8, 0], [-1 / 2, 0, -1 / 2],
];
const upper = [[0, 1, 2]], lower = [[3, 4, 5]];
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };

async function truss() {
    const mesh = await createMesh(module);
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i < 3 ? 1 : -1)], true));
    points.forEach((_, i) => mesh.addBar(i, i + 6, { area: 0.25, density: 16, young: 400, damping: 1 / 64 }));
    return mesh;
}

for (const reverse of [false, true]) {
    const [first, second] = reverse ? [lower, upper] : [upper, lower];
    for (const [run, friction] of [0, 0.5].entries()) {
        const mesh = await truss();
        const edge = { first: first[0].slice(0, 2), second: second[0].slice(0, 2), radii, friction };
        for (let step = 1; step <= 64; step++) {
            const row = rows[run * 64 + step - 1];
            const label = `reverse=${reverse} mu=${friction} step=${step}`;
            assert.deepEqual([row.length, ...row.slice(0, 3)], [43, friction, step, step * dt]);
            mesh.setLoad(0, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
            assert.equal(row[39], Number(step <= 33), label);
            const active = mesh.surfacePairContacts(first, second, radii, friction);
            assert.deepEqual(active, { faces: [], edges: row[39] ? [edge] : [] }, label);
            const reactions = mesh.stepProjectedMixed(dt, [], active.faces, active.edges, options);
            assert.equal(mesh.time, row[2]);
            assert.equal(reactions.length, row[39]);
            const [force = [0, 0, 0]] = reactions;
            assert.equal(Math.hypot(...force) > 0, step <= 32, label);
            const compare = (column, values, tolerance) => values.forEach((x, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(x - expected) < tolerance,
                    `${label}, field ${column + i}: ${x} vs ${expected}`);
            });
            compare(40, reverse ? force.map(v => -v) : force, 2e-12);
            for (let i = 0; i < points.length; i++) {
                const node = mesh.node(i);
                compare(3 + 6 * i, [...node.position, ...node.velocity], 1e-13);
            }
        }
    }
}
