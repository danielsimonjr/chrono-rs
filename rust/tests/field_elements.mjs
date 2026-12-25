// Replays field-elements.csv (the queries of the field elements, their
// faces, the fallback ComputeJ and the loadable wrappers of
// src/chrono/fea/multiphysics) through WebAssembly with createNodeField, as
// field_elements.rs does natively. Tolerance, declared before the
// comparison: 1e-15 relative (absolute below 1) for the Jacobians, normals
// and shape values; exact for counts, flags, positions and states.
const TOLERANCE = 1e-15;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNodeField } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const fields = await createNodeField(await readFile(path));
const expected = (await readFile(new URL("field-elements.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const tet = [[0.1, 0, 0], [1.2, 0.1, -0.1], [0.2, 0.9, 0.1], [-0.1, 0.2, 1.1]];
const hex = [[-1, -1, -1], [1.1, -0.9, -1], [1, 1.2, -0.9], [-1, 1, -1.1],
    [-0.9, -1, 1], [1, -1.1, 1.2], [1.2, 1, 1], [-1, 0.9, 1]];
const kinds = [null, "tetrahedron", "hexahedron"];
const positions = id => (id === 1 ? tet : hex);
const flag = b => Number(b);
let compared = 0, worst = 0;
function compare(what, got, want, tol) {
    assert.equal(got.length, want.length, `${what}: length`);
    got.forEach((g, i) => {
        const w = want[i];
        if (Number.isNaN(w)) assert.ok(Number.isNaN(g), `${what}[${i}]`);
        else {
            const e = Math.abs(g - w) / Math.max(Math.abs(w), 1);
            assert.ok(e <= tol, `${what}[${i}]: ${g} against ${w}`);
            worst = Math.max(worst, e);
        }
        ++compared;
    });
}

const counts = [0, 0, 0, 0, 0];
for (const row of expected) {
    const what = row.slice(0, 5).join(",");
    ++counts[row[0]];
    if (row[0] === 0) {
        const q = fields.element(kinds[row[1]], positions(row[1])).query();
        compare(what, [q.spatialDimensions, q.manifoldDimensions, q.numNodes, q.numFaces,
            flag(q.isTetrahedronIntegrationCompatible), flag(q.isTrianglePrismIntegrationCompatible), q.quadratureOrder,
            ...q.nodes.flat()], row.slice(2), 0);
    } else if (row[0] === 1) {
        const f = fields.element(kinds[row[1]], positions(row[1])).face(row[2], row[3], row[4], { compiledQuirks: true });
        const refused = ["computedNde", "computeJinv", "numQuadraturePointsForOrder", "materialPointWeight"]
            .map(m => flag(f.refused.includes(m)));
        compare(what, [f.spatialDimensions, f.manifoldDimensions, f.numNodes, flag(f.isTriangleIntegrationCompatible),
            f.scale, ...f.j, ...f.normal, ...f.shape, ...f.nodes.flat(), ...refused], row.slice(5), TOLERANCE);
    } else if (row[0] === 2) {
        const r = row[1] === 1
            ? fields.lineJacobian([[0.5, 1, -1], [2, 1.5, 0]], [-0.5, 0.5])
            : fields.surfaceJacobian([[0, 0, 0.5], [2, 0.5, 0], [0.5, 1.5, 1]], [[-1, -1], [1, 0], [0, 1]],
                { compiledQuirks: true });
        compare(what, [r.manifoldDimensions, r.scale, ...r.j], row.slice(2), TOLERANCE);
    } else {
        const p = positions(row[1]);
        const field = fields.field("displacement");
        p.forEach((_, k) => {
            field.addNode(k);
            field.setState(k, [k, k + 0.1, k + 0.2]);
            field.setStateDt(k, [-k, -k + 1, -k + 2]);
        });
        // Face 1 of the tetrahedron has the element nodes 0, 2, 3; of the
        // hexahedron 1, 5, 6, 2 (GetFaceNodeMapping).
        const nodes = row[2] === 1 ? p.map((_, k) => k) : row[1] === 1 ? [0, 2, 3] : [1, 5, 6, 2];
        const l = field.loadable(kinds[row[1]], p, nodes, row[2] === 1 ? {} : { face: 1 });
        if (row[0] === 4) {
            // SetField: the wrapper made with the displacement field answers for the temperature field.
            const heat = fields.field("temperature");
            p.forEach((_, k) => {
                heat.addNode(k);
                heat.setState(k, [0.5 * k]);
                heat.setStateDt(k, [300 + k]);
            });
            assert.throws(() => l.setField({}));
            assert.equal(l.info().numFieldCoords, 3, "a refused SetField keeps the field");
            l.setField(heat);
        }
        const info = l.info();
        const n = info.numCoordsPosLevel;
        assert.equal(l.variables().length, info.numVariables);
        const xa = new Array(n + 2).fill(0), dv = new Array(n + 2).fill(0);
        for (let i = 0; i < n; ++i) {
            xa[2 + i] = 0.5 * i;
            dv[1 + i] = 1 - i;
        }
        compare(what, [n, info.numCoordsVelLevel, info.density, flag(info.isTetrahedronIntegrationNeeded),
            flag(info.isTrianglePrismIntegrationNeeded), flag(info.isTriangleIntegrationNeeded), info.numVariables,
            info.numFieldCoords, ...l.stateBlockPosLevel(1, new Array(n + 2).fill(-1)),
            ...l.stateBlockVelLevel(1, new Array(n + 2).fill(-1)),
            ...l.stateIncrement(2, new Array(n + 2).fill(0), xa, 1, dv)], row.slice(3), 0);
        fields.clear();
    }
}
assert.deepEqual(counts, [2, 16, 2, 4, 2]);

// The documented results: the tetrahedron face 3 takes its own tangents, and
// the surface fallback returns the area scale.
const e = fields.element("tetrahedron", tet);
assert.notEqual(e.face(3, 0.2, 0.3).scale, e.face(3, 0.2, 0.3, { compiledQuirks: true }).scale);
const tri = [[0, 0, 0.5], [2, 0.5, 0], [0.5, 1.5, 1]], d = [[-1, -1], [1, 0], [0, 1]];
const area = fields.surfaceJacobian(tri, d).scale, quirk = fields.surfaceJacobian(tri, d, { compiledQuirks: true }).scale;
assert.ok(Math.abs(area - Math.sqrt(10.125)) < 1e-15 * area && area !== quirk, `${area}`);

// Rejections leave the field unchanged.
assert.throws(() => e.face(4, 0, 0));
assert.throws(() => e.face(0, NaN, 0));
assert.throws(() => fields.element("prism", tet));
assert.throws(() => fields.element("tetrahedron", tet.slice(1)));
assert.throws(() => fields.element("tetrahedron", [[NaN, 0, 0], ...tet.slice(1)]).query());
assert.throws(() => fields.lineJacobian([[0, 0, 0]], [1, 2]));
const field = fields.field("displacement");
for (let k = 0; k < 3; ++k) field.addNode(k);
const before = [0, 1, 2].map(k => field.nodeData(k));
const l = field.loadable("tetrahedron", tet, [0, 1, 2, 3]);
assert.throws(() => l.info(), "missing node");
assert.throws(() => field.loadable("tetrahedron", tet, [0, 1, 2]).info(), "node count");
assert.throws(() => field.loadable("tetrahedron", tet, [0, 2, 3], { face: 4 }).info(), "face");
field.addNode(3);
assert.throws(() => l.stateBlockPosLevel(3, new Array(14).fill(0)), "out of range");
assert.throws(() => l.stateIncrement(2, new Array(13).fill(0), new Array(13).fill(0), 2, new Array(13).fill(0)));
assert.deepEqual([0, 1, 2].map(k => field.nodeData(k)), before);

// Limits: 64 fallback nodes and one above, the largest vector of a loadable
// and one above it, with the memory below 96 MiB.
const ring = Array.from({ length: 64 }, (_, i) => [Math.cos(i), Math.sin(i), 0]);
assert.equal(fields.lineJacobian(ring, ring.map(() => 1 / 64)).j.length, 9);
assert.throws(() => fields.lineJacobian([...ring, [0, 0, 0]], [...ring, 0].map(() => 0)));
assert.throws(() => fields.surfaceJacobian([...ring, [0, 0, 0]], [...ring, 0].map(() => [0, 0])));
// Empty vectors are refused, and the field stays usable.
assert.throws(() => l.stateBlockPosLevel(0, []));
assert.throws(() => l.stateBlockVelLevel(0, []));
assert.throws(() => l.stateIncrement(0, [], [], 0, []));
assert.equal(l.stateBlockPosLevel(0, new Array(12).fill(0)).length, 12);
const big = 1 << 19;
assert.equal(l.stateBlockPosLevel(big - 12, new Array(big).fill(0)).length, big);
assert.throws(() => l.stateBlockPosLevel(0, new Array(big + 1).fill(0)));
const zeros = new Array(big).fill(0);
assert.equal(l.stateIncrement(big - 12, zeros, zeros, big - 12, zeros).length, big);
assert.throws(() => l.stateIncrement(0, [...zeros, 0], [...zeros, 0], 0, [...zeros, 0]));
fields.clear();
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_elements: ${expected.length} rows, ${compared} values, largest relative error ${worst}`);
