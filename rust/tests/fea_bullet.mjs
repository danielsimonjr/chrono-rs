// ChContactSurfaceMesh with Bullet witnesses on two swept triangles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, radii = [1 / 16, 1 / 16];
const crossing = [
    [-3 / 8, 0, 1 / 8], [5 / 8, 0, 1 / 8], [0, -1 / 2, 5 / 8],
    [0, -5 / 8, 0], [0, 3 / 8, 0], [-1 / 2, 0, -1 / 2],
];
const separated = crossing.map(([x, y, z], i) => [x, y, z + (i < 3 ? 1 / 512 : 0)]);
const patch = [
    [0, 0, 1 / 8], [1 / 4, 0, 1 / 8], [0, 1 / 4, 1 / 8],
    [-1, -1, 0], [2, -1, 0], [-1, 2, 0],
];
const seam = [
    ...patch.slice(0, 3),
    [-1, -1, 0], [9 / 8, -1, 0], [-1, 9 / 8, 0], [9 / 8, 9 / 8, 0],
];
const upper = [[0, 1, 2]], lower = [[3, 4, 5]];
const patches = [...seam, [1 / 4, 1 / 4, 1 / 8]];
const upperFaces = [...upper, [1, 7, 2]], lowerFaces = [...lower, [4, 6, 5]];
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };

async function truss(points = crossing, top = upper, fixedLower = false) {
    const mesh = await createMesh(module);
    const upward = new Set(top.flat());
    points.forEach((p, i) => mesh.addNode(p, fixedLower && !upward.has(i)));
    points.forEach(([x, y, z], i) => {
        if (fixedLower && !upward.has(i)) return;
        const anchor = mesh.addNode([x, y, z + (upward.has(i) ? 1 : -1)], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    return mesh;
}

const free = [...upper[0], ...lower[0]];
const nodes = (mesh, count = free.length) => Array.from({ length: count }, (_, i) => mesh.node(i));
const snapshot = mesh => [mesh.time, ...nodes(mesh), ...free.map(i => mesh.bar(i))];

// The CSV reports reactions on the upper surface. The API reports them
// on the second surface. Chrono puts a rigid lower triangle first.
async function replay(file, points, radii, loaded, settings = {}) {
    const { top = upper, bottom = lower, envelopes, bounce, fixedLower = false } = settings;
    const surfaces = fixedLower ? [bottom, top] : [top, bottom];
    const towardUpper = v => fixedLower ? v : v.map(x => -x);
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    const single = points === crossing || points === separated;
    const expectedHit = envelopes
        ? step => step <= (bounce ? 43 : 44)
        : step => bounce ? [2, 6, 11, 16, 21, 26, 31].includes(step) : step >= 2 && step <= 33;
    const indices = Number(top.length > 1) + Number(bottom.length > 1);
    const nodeCount = fixedLower ? 3 : points.length;
    const header = 4 + 6 * nodeCount;
    // Multi-face surfaces contribute a triangle index before each force, upper first.
    const width = 13 + indices;
    const forceColumn = i => header + width * i + indices;
    for (const [id, friction] of [0, 0.5].entries()) {
        const mesh = await truss(points, top, fixedLower);
        const zeroGaps = [];
        for (let step = 1; step <= 64; step++) {
            const row = rows[id * 64 + step - 1];
            const label = `${file}, mu=${friction}, step ${step}`;
            assert.deepEqual(row.slice(0, 3), [friction, step, step * dt]);
            // The single-contact fixture reserves one record even when separated.
            const end = header + width * (single ? 1 : row[header - 1]);
            assert.equal(row.length, end + (fixedLower ? 6 : 0));
            const compare = (column, values, tolerance) => values.forEach((x, j) => {
                const expected = row[column + j];
                assert.ok(Math.abs(x - expected) < tolerance,
                    `${label}, field ${column + j}: ${x} vs ${expected}`);
            });
            for (const i of loaded) mesh.setLoad(i, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
            const contacts = mesh.bulletSurfaceContacts(...surfaces, radii, friction, envelopes);
            if (single) {
                // Compare like envelopes because Bullet rounds each expanded witness separately.
                const envelope = envelopes && (envelopes[0] + envelopes[1]) / 2;
                const self = mesh.bulletSelfContacts([...upper, ...lower], radii[0], friction, envelope);
                const paired = envelopes
                    ? mesh.bulletSurfaceContacts(upper, lower, radii, friction, [envelope, envelope])
                    : contacts;
                assert.deepEqual(self, paired, label);
                assert.equal(self.length, contacts.length, label);
                if (envelopes && step === 1) {
                    assert.deepEqual(mesh.bulletSurfaceContacts(upper, lower, radii, friction), []);
                    assert.deepEqual(mesh.bulletSelfContacts([...upper, ...lower], radii[0], friction), []);
                    const gap = 1 / 512;
                    assert.equal(contacts[0].distance, gap);
                    // Scalar rounding keeps both queries at the strict boundary.
                    for (const e of [gap / 2, gap / 2 + Number.EPSILON]) {
                        assert.deepEqual(mesh.bulletSurfaceContacts(upper, lower, radii, friction, [e, e]), []);
                        assert.deepEqual(mesh.bulletSelfContacts([...upper, ...lower], radii[0], friction, e), []);
                    }
                    const oneSided = new Float64Array([0, 2 * gap]);
                    assert.deepEqual(mesh.bulletSurfaceContacts(upper, lower, radii, friction, oneSided), contacts);
                }
            }
            assert.equal(contacts.length, row[header - 1], label);
            assert.equal(contacts.length > 0, expectedHit(step));
            for (const [i, hit] of contacts.entries()) {
                const first = surfaces[0].length > 1 ? row[header + i * width] : 0;
                const second = surfaces[1].length > 1 ? row[forceColumn(i) - 1] : 0;
                assert.deepEqual(hit.first, surfaces[0][first], label);
                assert.deepEqual(hit.second, surfaces[1][second], label);
                assert.equal(hit.friction, friction);
                assert.ok(Math.abs(Math.hypot(...hit.normal) - 1) < 1e-13);
                assert.equal(hit.distance > 0, !!envelopes && (!!bounce || step <= 8 || step >= 34));
                // A strict penetration can round to coincident witnesses in Bullet.
                if (fixedLower) assert.equal(hit.distance === 0, step >= 16, label);
                else if (hit.distance === 0) zeroGaps.push(step);
                const [low, high] = fixedLower ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
                compare(forceColumn(i) + 3, [hit.distance, ...towardUpper(hit.normal), ...low, ...high], 1e-13);
            }
            const pairs = bounce ? contacts.map(hit => ({ ...hit, ...bounce })) : contacts;
            const reactions = mesh.stepProjectedMeshContacts(dt, [], pairs, options);
            assert.equal(mesh.time, row[2]);
            assert.equal(reactions.length, contacts.length);
            for (const [i, force] of reactions.entries()) {
                assert.ok(Array.isArray(force) && force.length === 3);
                const active = envelopes && bounce
                    ? [5, 13, 14, 19, 20, 25, 26, 31].includes(step) || (step === 30 && friction === 0)
                    : step <= 32 && (!envelopes || step >= 5);
                assert.equal(Math.hypot(...force) > 0, active, label);
                compare(forceColumn(i), towardUpper(force), 2e-12);
            }
            if (single && !contacts.length) assert.deepEqual(row.slice(header), Array(13).fill(0));
            if (fixedLower) {
                const [floor, panel] = mesh.triangleReactions(contacts, reactions, [0, 0, 0]);
                compare(end, [...floor.force, ...floor.torque], 2e-12);
                floor.force.forEach((x, j) => assert.ok(Math.abs(x + panel.force[j]) < 1e-13));
                for (const j of bottom[0]) {
                    assert.deepEqual(mesh.node(j).position, points[j]);
                    assert.deepEqual(mesh.node(j).velocity, [0, 0, 0]);
                }
            }
            compare(3, nodes(mesh, nodeCount).flatMap(n => [...n.position, ...n.velocity]), 1e-13);
        }
        assert.deepEqual(zeroGaps, !fixedLower && points === patch && friction > 0 ? [16, 18, 20, 22, 25] : []);
    }
}

await replay("fea-bullet.csv", crossing, radii, [0]);
await replay("fea-manifold.csv", patch, [1 / 32, 3 / 32], upper[0]);
await replay("fea-bullet-rigid.csv", patch, [3 / 32, 1 / 32], upper[0], { fixedLower: true });
await replay("fea-bullet-seam.csv", seam, [1 / 32, 3 / 32], upper[0], { bottom: lowerFaces });
await replay("fea-bullet-patches.csv", patches, [1 / 32, 3 / 32], [...upper[0], 7], {
    top: upperFaces, bottom: lowerFaces,
});
const envelopes = [1 / 256, 1 / 128];
await replay("fea-envelope.csv", separated, radii, [0], { envelopes });
const bounce = { restitution: 0.75, bounceThreshold: 1 / 128 };
await replay("fea-bullet-rebound.csv", separated, radii, [0], { envelopes, bounce });
await replay("fea-bullet-bounce.csv", crossing, radii, [0], { bounce });

// Start at exact tangency and advance to a penetrating configuration.
const mesh = await truss();
mesh.setLoad(0, [1, 0, -8]);
assert.deepEqual(mesh.bulletSurfaceContacts(upper, lower, radii, 0), []);
mesh.step(dt);
const before = snapshot(mesh);
const [contact] = mesh.bulletSurfaceContacts(upper, lower, radii, 0.5);
assert.ok(contact.distance < 0);
for (const args of [
    [upper, upper, radii, 0], [upper, [[1, 4, 5]], radii, 0], [[...upper, [2, 1, 0]], lower, radii, 0],
    [[[0, 1, 1]], lower, radii, 0], [upper, [[3, 4, 12]], radii, 0], [upper, lower, radii, -1],
    ...[[0, 0], [-1, 2], [1], [1, NaN], [Infinity, 0], [Number.MAX_VALUE, Number.MAX_VALUE]]
        .map(r => [upper, lower, r, 0]),
]) {
    assert.throws(() => mesh.bulletSurfaceContacts(...args), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}
for (const envelopes of [
    [], [0], [0, 0, 0], [-1, 2], [1, -1], [0, NaN], [Infinity, 1], [Number.MAX_VALUE, Number.MAX_VALUE],
]) {
    assert.throws(() => mesh.bulletSurfaceContacts(upper, lower, radii, 0, envelopes), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}
for (const envelope of [-1, NaN, Infinity, Number.MAX_VALUE]) {
    assert.throws(() => mesh.bulletSelfContacts([...upper, ...lower], radii[0], 0, envelope), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}
for (const invalid of [
    { first: [0, 0, 1] }, { second: [3, 4, 0] }, { second: [3, 4, 12] },
    { normal: [0, 0, 0] }, { normal: [0, 0, 2] }, { normal: [NaN, 0, 1] },
    { pointA: [0, 1] }, { pointB: [0, 0, Infinity] }, { friction: -1 },
    { distance: Infinity }, { distance: NaN },
    { restitution: -1 }, { restitution: 1.01 }, { restitution: NaN },
    { bounceThreshold: -1 }, { bounceThreshold: Infinity }, { bounceThreshold: null },
    ...Object.keys(contact).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedMeshContacts(dt, [], [contact, { ...contact, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}
assert.throws(() => mesh.stepProjectedMeshContacts(Number.MAX_VALUE, [], [contact]), RangeError);
assert.deepEqual(snapshot(mesh), before);

// A supplied zero gap is valid. Swapping both triangles, witnesses and
// normal preserves nodal motion and reverses the reported reaction.
const reversed = await truss();
reversed.setLoad(0, [1, 0, -8]);
reversed.step(dt);
const a = { ...contact, distance: 0 };
const b = {
    ...a, first: a.second, second: a.first, pointA: a.pointB, pointB: a.pointA,
    normal: a.normal.map(x => -x),
};
const [fa] = mesh.stepProjectedMeshContacts(dt, [], [a], options);
const [fb] = reversed.stepProjectedMeshContacts(dt, [], [b], options);
assert.ok(fa[2] < 0 && fb[2] > 0);
fa.forEach((v, j) => assert.ok(Math.abs(v + fb[j]) < 1e-12));
nodes(mesh).forEach((node, i) => {
    const other = reversed.node(i);
    for (const key of ["position", "velocity"]) {
        node[key].forEach((v, j) => assert.ok(Math.abs(v - other[key][j]) < 1e-13));
    }
});

// Two aligned corner nodes of mass 2 give an effective mass of 1.
// The free speed is 2 dt. Restitution acts only above the rebound threshold.
for (const [bounceThreshold, target] of [[dt / 2, dt], [dt, 0]]) {
    const aligned = await truss([...patch.slice(0, 3), [0, 0, 0], [1, 0, 0], [0, 1, 0]]);
    // Translate the full upper face so its predicted plane stays horizontal.
    for (const i of upper[0]) aligned.setLoad(i, [0, 0, -4]);
    const hit = {
        first: upper[0], second: lower[0], pointA: [0, 0, 1 / 16], pointB: [0, 0, 1 / 16],
        normal: [0, 0, -1], distance: 0, friction: 0, restitution: 0.5, bounceThreshold,
    };
    const [force] = aligned.stepProjectedMeshContacts(dt, [], [hit], options);
    const speed = aligned.node(0).velocity[2] - aligned.node(3).velocity[2];
    assert.ok(Math.abs(speed - target) < 1e-13);
    assert.ok(Math.abs(force[2] * dt + 2 * dt + target) < 1e-13);
}
