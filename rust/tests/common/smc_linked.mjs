// Shared setup for smooth triangle contact with an attached point mass.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
export const dt = 1 / 128, upper = [0, 1, 2], lower = [3, 4, 5];
export const settings = { model: "hooke", useMaterialProperties: false };
export const surface = { coefficients: { kn: 1024, kt: 512, gn: 0, gt: 0 } };
export const materials = [surface, surface];
export const tip = [0, 0, 7 / 64];

export function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}

export async function scene(point = tip) {
    const mesh = await createMesh(module);
    const points = [
        tip, [0.25, 0, 0.25], [0, 0.25, 0.25],
        [-1, -1, 0], [2, -1, 0], [-1, 2, 0], point,
    ];
    function reset() {
        mesh.reset();
        points.forEach((p, i) => mesh.addNode(p, false, i === 6 ? 1 : 2));
        for (const i of [...upper, 6]) mesh.setVelocity(i, [0.5, 0, -0.125]);
    }
    const contacts = () => mesh.bulletSurfaceContacts([upper], [lower], [1 / 16, 1 / 16], 0.5);
    const nodes = () => points.map((_, i) => mesh.node(i));
    reset();
    return { mesh, contacts, nodes, reset };
}

export async function replay({ mesh, contacts, nodes, reset }, file, activeSteps, links, faces, pointSign) {
    const csv = await readFile(file, "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 32);
    reset();
    for (const [i, row] of rows.entries()) {
        const step = i + 1, label = `${file.pathname} (face ${faces.length}), step ${step}`;
        assert.deepEqual([row.length, row[0], row[1]], [61, step, step * dt]);
        const hits = contacts();
        assert.equal(hits.length, row[44], label);
        assert.equal(hits.length, Number(step <= activeSteps), label);
        if (hits.length) {
            const [hit] = hits;
            compare([hit.distance, ...hit.normal.map(x => -x), ...hit.pointB, ...hit.pointA],
                row.slice(48, 58), 1e-11, `geometry ${label}`);
        } else {
            assert.ok(row.slice(45, 58).every(x => x === 0));
        }
        const before = nodes();
        const out = mesh.stepSmcLinked(dt, hits, settings, materials, links, faces);
        const after = nodes();
        assert.equal(mesh.time, row[1]);
        assert.equal(out.contacts.length, hits.length);
        assert.equal(out.links.length, links.length);
        assert.equal(out.faces.length, faces.length);
        const force = out.contacts[0]?.map(x => -x) ?? [0, 0, 0];
        const pointForce = faces.length ? out.faces[0] : out.links[0].map(x => -x);
        compare(force, row.slice(45, 48), 1e-10, `upper load ${label}`);
        compare(pointForce, row.slice(58).map(x => pointSign * x), 1e-10, `point force ${label}`);
        compare(after.flatMap(n => [...n.position, ...n.velocity]),
            row.slice(2, 44), 1e-11, `motion ${label}`);
        const impulse = ids => [0, 1, 2].map(j => ids.reduce((sum, id) =>
            sum + after[id].mass * (after[id].velocity[j] - before[id].velocity[j]), 0));
        compare(impulse([6]), pointForce.map(x => dt * x), 1e-12, `point impulse ${label}`);
        compare(impulse([...upper, 6]), force.map(x => dt * x), 1e-12, `upper impulse ${label}`);
        compare(impulse(lower), force.map(x => -dt * x), 1e-12, `lower impulse ${label}`);
    }
}
