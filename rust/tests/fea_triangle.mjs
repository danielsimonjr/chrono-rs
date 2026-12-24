// ChSolverLumpedPSOR with a spherical nodal contact against a finite triangle.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-triangle.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, edge = 1 / 32, radius = 1 / 8;
const vertices = [[edge, -1, 0], [edge, 1, 0], [-1, 0, 0]];
const triangle = { node: 1, vertices, radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
const coefficients = [0, 0.25, 1];
assert.equal(rows.length, 128 * coefficients.length);

async function truss(x, z, load) {
    const mesh = await createMesh(module);
    mesh.addNode([x, 0, z + (z < 0 ? -1 : 1)], true);
    mesh.addNode([x, 0, z]);
    mesh.addBar(0, 1, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    mesh.setLoad(1, load);
    return mesh;
}

async function replay(mixed) {
    for (const [id, friction] of coefficients.entries()) {
        const mesh = await truss(0, radius, [4, 0, -8]);
        const fixed = mesh.node(0);
        const face = mixed ? vertices.map(p => mesh.addNode(p, true)) : [];
        const edges = [[0, 1], [2, 3]];
        const duplicates = [];
        const contacts = [{ ...triangle, friction }];
        for (let step = 1; step <= 128; step++) {
            const [mu, index, time, ...data] = rows[id * 128 + step - 1];
            assert.deepEqual([mu, index, time, data.length], [friction, step, dt * step, 10]);
            // In the symmetry plane the closest point lies on the face or its right edge.
            const [x, y, z] = mesh.node(1).position;
            assert.ok(Math.abs(y) < 1e-12 && x >= -1);
            const distance = Math.hypot(Math.max(x - edge, 0), z);
            assert.equal(Number(distance <= radius), data[6], `mu=${mu}, step ${step}, count`);
            let forces;
            if (mixed) {
                // Supply the bar and right edge when the closest triangle feature
                // is that edge. Interior projections need only the face candidate.
                const candidates = x >= edge ? edges : [];
                const selected = mesh.mixedContacts([1], [face], candidates, radius, friction);
                const expected = data[6] ? [{ node: 1, face, radius, friction }] : [];
                assert.deepEqual(selected, { faces: expected, edges: [] });
                if (candidates.length || (friction === 0.25 && step === 32)) {
                    const separate = mesh.edgeContacts(edges, radius, friction);
                    if (x >= edge) {
                        assert.equal(separate.length, data[6]);
                        if (separate.length) duplicates.push(step);
                    } else {
                        // Step 32 has two distinct witnesses. Passing the extra edge
                        // to the solver would change the triangle-only trajectory.
                        assert.equal(separate.length, 1);
                        assert.deepEqual(mesh.mixedContacts([1], [face], edges, radius, friction),
                            { faces: expected, edges: separate });
                    }
                }
                forces = mesh.stepProjectedMixed(dt, [], selected.faces, selected.edges, options);
            } else {
                forces = mesh.stepProjectedTriangles(dt, [], contacts, options);
            }
            assert.equal(mesh.time, time);
            assert.deepEqual(mesh.node(0), fixed);
            assert.ok(Array.isArray(forces) && forces.length === (mixed ? data[6] : 1));
            const [force = [0, 0, 0]] = forces;
            assert.ok(Array.isArray(force) && force.length === 3);
            const { position, velocity } = mesh.node(1);
            [...position, ...velocity].forEach((value, i) => assert.ok(Math.abs(value - data[i]) < 1e-12,
                `mu=${mu}, step ${step}, state ${i}: ${value} vs ${data[i]}`));
            force.forEach((value, i) => assert.ok(Math.abs(value - data[7 + i]) < 5e-12,
                `mu=${mu}, step ${step}, force ${i}: ${value} vs ${data[7 + i]}`));
            if (!data[6]) assert.equal(Math.hypot(...force), 0);
        }
        if (mixed) assert.deepEqual(duplicates, [[25, 26, 28, 30, 33], [37, 46], []][id]);
    }
}

await replay(false);
await replay(true);

// A load into the back of the face must be resisted for either winding.
for (const winding of [vertices, [...vertices].reverse()]) {
    const mesh = await truss(0, -radius, [0, 0, 8]);
    const [reaction] = mesh.stepProjectedTriangles(dt, [], [{ ...triangle, vertices: winding }]);
    assert.equal(reaction[2], -8);
    assert.equal(mesh.node(1).velocity[2], 0);
}

// Exactly coplanar on an oblique face, only the winding selects the side.
for (const sign of [-1, 1]) {
    const tilted = [[-4, -3, sign], [-4, -3, -sign], [4, 3, 0]];
    const tip = await truss(0, 0, [-3 * sign, 4 * sign, 0]);
    const [[x, y, z]] = tip.stepProjectedTriangles(dt, [], [{ ...triangle, vertices: tilted }]);
    assert.ok(Math.hypot(x - 3 * sign, y + 4 * sign, z) < 1e-12);
}

// The closest vertex is (-1,0,0). Its radial normal is (-3,0,4)/5.
// With recovery disabled a radial force exactly cancels the inward load.
const mesh = await truss(-1 - 3 / 64, 4 / 64, [3, 0, -4]);
const snapshot = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.bar(0)];
const before = snapshot();
for (const invalid of [
    { node: -1 }, { node: 0 }, { node: 2 }, { node: 0.5 },
    { vertices: vertices.slice(1) }, { vertices: [...vertices, vertices[0]] },
    { vertices: [[0, 0], ...vertices.slice(1)] }, { vertices: [[0, 0, NaN], ...vertices.slice(1)] },
    { vertices: [[0, 0, 0], [1, 0, 0], [2, 0, 0]] },
    { radius: 0 }, { radius: -1 }, { radius: Infinity }, { friction: -1 }, { friction: NaN },
    ...Object.keys(triangle).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedTriangles(dt, [], [triangle, { ...triangle, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(), before);
}
const reactions = mesh.stepProjectedTriangles(dt, [], [{ ...triangle, radius: 1 / 64 }, triangle]);
assert.equal(reactions.length, 2);
assert.equal(Math.hypot(...reactions[0]), 0);
const [fx, fy, fz] = reactions[1];
assert.ok(Math.hypot(fx + 3, fy, fz - 4) < 1e-12);
assert.ok(Math.hypot(...mesh.node(1).velocity) < 1e-12);
