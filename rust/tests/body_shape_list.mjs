// Replay body-shape-list.csv through Wasm: bodies with several contact shapes, each with its own frame. The twin of
// body_shape_list.rs, which describes the scenes; src/tests/rust/body-shape-list.sh describes the rows. Every step starts
// at the compiled state of the step before. Tolerances, at most ten times the measured error: 2.4e-15 m for points,
// normals, distances and rays, 7e-11 for the reactions relative to the larger of 1 and their size, 1e-13 for the state.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createCollisionModels, createCollisionShape } from "../web/chrono.mjs";

const POINT = 2.4e-15, FORCE = 7e-11, STATE = 1e-13;
// The scene whose mesh has a frame, which the compiled class ignores.
const PLACED = 14;
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("body-shape-list.csv", import.meta.url), "utf8")).trim().split("\n").map(line => {
    const v = line.split(",").map(Number);
    assert.equal(v.length, 17);
    return { scene: v[0], step: v[1], kind: v[2], id: v[3], v: v.slice(4) };
});

const clouds = [
    [[-0.5, -0.3, -0.1], [0.5, -0.3, -0.1], [0.5, 0.3, -0.1], [-0.5, 0.3, -0.1], [-0.4, -0.25, 0.15], [-0.4, 0.25, 0.15]],
    [[-0.3, -0.35, -0.12], [0.3, -0.35, -0.12], [0.3, 0.35, -0.12], [-0.3, 0.35, -0.12], [-0.3, -0.35, 0.12],
        [0.3, -0.35, 0.12], [0.3, 0.35, 0.12], [-0.3, 0.35, 0.12], [0, -0.35, 0.22], [0, 0.35, 0.22], [0, 0, 0]],
    [[0.3, 0.02, -0.15], [-0.2, 0.25, -0.13], [-0.15, -0.28, -0.16], [0.03, 0.01, 0.3]],
];
const range = n => Array.from({ length: n }, (_, i) => i);
const surfaces = [
    {
        vertices: range(25).map(n => {
            const i = n % 5, j = Math.floor(n / 5);
            return [i - 2, j - 2, 0.03125 * ((3 * i + 5 * j) % 4)];
        }),
        faces: range(16).flatMap(n => {
            const a = 5 * Math.floor(n / 4) + n % 4;
            return [[a, a + 1, a + 6], [a, a + 6, a + 5]];
        }),
    },
    {
        vertices: range(8).map(i => [i & 1 ? 0.2 : -0.2, i & 2 ? 0.15 : -0.15, i & 4 ? 0.1 : -0.1]),
        faces: [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6],
            [1, 3, 5], [3, 7, 5]],
    },
    { vertices: clouds[2], faces: [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]] },
];
const meshShape = (k, radius) => ({ type: "triangleMesh", isStatic: false, isConvex: false, radius, ...surfaces[k] });
const ends = [[[-0.3, 0, 0], [0.3, 0.05, 0]], [[0, -0.4, 0.02], [0.05, 0.4, -0.02]]];
const arc = (x, y, radius, angle1, angle2, counterclockwise) =>
    ({ type: "arc", origin: [x, y, 0], radius, angle1, angle2, counterclockwise });
const line = (a, b, c, d) => ({ type: "segment", start: [a, b, 0], end: [c, d, 0] });
// A half disc, a line with a round hole, a rectangle, a disc, a cup and a line with a round hill.
const paths = [
    [arc(0, 0, 0.3, 0, Math.PI, false), line(-0.3, 0, 0.3, 0)],
    [line(-2, 0.1, -0.5, 0), arc(0, 0, 0.5, -Math.PI, 0, true), line(0.5, 0, 2, 0.04)],
    [line(-0.3, -0.15, -0.3, 0.15), line(-0.3, 0.15, 0.3, 0.15), line(0.3, 0.15, 0.3, -0.15), line(0.3, -0.15, -0.3, -0.15)],
    [arc(0, 0, 0.2, 2 * Math.PI, 0, false)],
    [arc(0, 0, 0.35, -2.8, -0.3, true)],
    [line(-2, 0, -0.6, 0), arc(0, -0.8, 1, Math.atan2(0.8, -0.6), Math.atan2(0.8, 0.6), false), line(0.6, 0, 2, 0)],
];
const pathShape = (pieces, sweepRadius = 0.001) => ({ type: "path2D", pieces, sweepRadius });
const barrel = ([yLow, yHigh, axisVert], [axisHor, rOffset]) => ({ type: "barrel", yLow, yHigh, axisVert, axisHor, rOffset });
const hull = k => ({ type: "convexHull", points: clouds[k] });
const shape = v => [
    () => ({ type: "sphere", radius: v[1] }), () => ({ type: "box", lengths: v.slice(1, 4) }),
    () => ({ type: "cylinder", radius: v[1], height: v[2] }), () => ({ type: "capsule", radius: v[1], height: v[2] }),
    () => hull(v[1]), () => meshShape(v[1], v[2]), () => ({ type: "point", point: [0, 0, 0], radius: v[1] }),
    () => ({ type: "cone", radius: v[1], height: v[2] }),
    () => ({ type: "roundedBox", lengths: v.slice(1, 4), sphereRadius: v[11] }),
    () => ({ type: "roundedCylinder", radius: v[1], height: v[2], sphereRadius: v[3] }),
    () => ({ type: "ellipsoid", axes: v.slice(1, 4) }), () => barrel(v.slice(1, 4), v.slice(11, 13)),
    () => ({ ...meshShape(v[1], v[2]), isConvex: true, connected: false }),
    () => ({ type: "segment", points: ends[v[1]], owns: [true, true], radius: v[2] }), () => pathShape(paths[v[1]], v[2]),
][v[0]]();

async function createScene(list) {
    const [[step, friction, ...rest], smc] = [list[0].v, list[0].id === 1];
    const world = await createSystem(source, rest.slice(0, 3));
    const models = world.collisionModels();
    world.setJointSolver("chrono-psor");
    models.setDefaults({ system: smc ? "smc" : "nsc" });
    if (smc) {
        world.setSmc({ useMaterialProperties: false });
    } else {
        world.setNsc({ friction });
        world.setChronoPsorSettings({ maxIterations: 60, tolerance: 0 });
    }
    for (const row of list.filter(r => r.step === -1 && r.kind === 1)) {
        const v = row.v;
        const body = world.addBody({ mass: v[1], fixed: v[0] === 1, inertia: v.slice(2, 5) });
        assert.equal(body, row.id);
        world.setMaterial(body, { friction });
        const model = models.create();
        // A 2D path drops the envelope.
        const flat = list.some(r => r.kind === 2 && r.id === row.id && r.v[0] === 14);
        assert.equal(flat ? 0 : model.state().envelope, v[8]);
        model.setFamily(v[5]);
        model.setFamilyMask(v[6]);
        for (const { v: s, scene } of list.filter(r => r.kind === 2 && r.id === row.id)) {
            const frame = scene === PLACED && s[0] === 5 ? undefined : { position: s.slice(4, 7), rotation: s.slice(7, 11) };
            model.addShape(shape(s), frame);
        }
        world.setCollisionModel(body, model);
    }
    return { world, step };
}

function place(world, { id, v }) {
    world.setPosition(id, v.slice(0, 3));
    world.setOrientation(id, v.slice(3, 7));
    world.setVelocity(id, v.slice(7, 10));
    world.setAngularVelocity(id, v.slice(10, 13));
}

const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const apart = (a, b) => norm(a.map((x, i) => x - b[i]));
let contacts = 0, states = 0, hits = 0, misses = 0;
const worst = [0, 0, 0, 0];
const near = (slot, error, limit, where) => {
    worst[slot] = Math.max(worst[slot], error);
    assert.ok(error < limit, `${where}: ${error}`);
};
for (let id = 0; id <= rows.at(-1).scene; id++) {
    const list = rows.filter(r => r.scene === id);
    const { world, step: dt } = await createScene(list);
    const last = list.at(-1).step;
    const at = range(last + 1).map(() => ({ 3: [], 4: [], 5: [] }));
    for (const row of list) if (row.step >= 0) at[row.step][row.kind].push(row);
    for (let step = 1; step <= last; step++) {
        for (const row of at[step - 1][3]) place(world, row);
        world.step(dt);
        const found = [];
        world.reportAllContacts(c => { found.push(c); });
        const where = `scene ${id} step ${step}`;
        assert.deepEqual(found.map(c => 16 * c.a + c.b), at[step][4].map(r => r.id), where);
        for (const [i, { v }] of at[step][4].entries()) {
            const c = found[i];
            near(0, Math.max(apart(c.pointA, v.slice(0, 3)), apart(c.pointB, v.slice(3, 6)), apart(c.normal, v.slice(6, 9)),
                Math.abs(c.depth - v[9])), POINT, where);
            near(1, apart(c.force, v.slice(10, 13)) / Math.max(1, norm(v.slice(10, 13))), FORCE, where);
            contacts++;
        }
        for (const { id: b, v } of at[step][3]) {
            const { position, orientation, velocity, angularVelocity } = world.state(b);
            const now = [...position, ...orientation, ...velocity, ...angularVelocity];
            near(2, Math.max(...now.map((x, i) => Math.abs(x - v[i]))), STATE, where);
            states++;
        }
    }
    // The rays run against the state after the last step.
    for (const row of at[last][3]) place(world, row);
    for (const { id: ray, v } of at[last][5]) {
        const hit = world.rayHit(v.slice(0, 3), v.slice(3, 6));
        assert.equal(hit?.body ?? -1, v[6], `scene ${id} ray ${ray}`);
        if (!hit) { misses++; continue; }
        near(3, Math.max(apart(hit.point, v.slice(7, 10)), apart(hit.normal, v.slice(10, 13))), POINT, `scene ${id} ray ${ray}`);
        hits++;
    }
}
console.log(`shape lists: ${contacts} contacts, ${states} states, ${hits} ray hits, largest errors ${worst}`);
assert.deepEqual([contacts, states, hits, misses], [12262, 5150, 1063, 25]);

// A refused model leaves the body unchanged.
const world = await createSystem(source, [0, 0, -9.81]);
const models = world.collisionModels();
const body = world.addBody({});
const cube = side => ({ type: "box", lengths: [side, side, side] });
const raised = z => ({ position: [0, 0, z] });
const model = (...shapes) => {
    const m = models.create();
    for (const [s, frame] of shapes) m.addShape(s, frame);
    return m;
};
// One shape at REF gives the plain body, with a checkpoint; a list has none.
world.setCollisionModel(body, model([cube(1)]));
assert.ok(world.checkpoint());
assert.equal(world.contactable(body).collisionModel().shape.type, "box");
const kept = model([cube(1), raised(0.5)], [hull(0), raised(1)]);
kept.setFamily(2);
kept.disallowCollisionsWith(4);
world.setCollisionModel(body, kept);
assert.throws(() => world.checkpoint());
const triangle = { type: "triangle", vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]] };
const soup = (isStatic, isConvex) =>
    ({ ...triangle, type: "triangleMesh", faces: [[0, 1, 2]], isStatic, isConvex, connected: false });
const thin = model([cube(1), raised(1)]);
thin.setSafeMargin(0.6);
const elsewhere = (await createCollisionModels(source)).create();
elsewhere.addShape(cube(1));
for (const refused of [
    model(), model([cube(1), raised(1)], [triangle]), model([soup(true, true), raised(1)]), model([soup(false, false), raised(1)]),
    model([pathShape([line(0, 0, 1, 0), line(1.1, 0, 2, 0)])]),
    model([pathShape([{ type: "segment", start: [0, 0, 0], end: [1, 0, 1] }])]),
    model([cube(1), raised(1)], [pathShape(paths[2])]), model([{ type: "path2D", empty: true }, raised(1)]),
    model([cube(1), raised(1)], [{ ...cube(1), material: "nsc" }]), model([{ type: "box", empty: true }, raised(1)]),
    model([{ type: "convexHull", points: Array(4).fill([0, 0, 0]) }, raised(1)]),
    thin, elsewhere, null, {},
]) {
    assert.throws(() => world.setCollisionModel(body, refused));
    const view = world.contactable(body);
    const { numShapes, family, familyMask } = view.collisionModel();
    assert.deepEqual([numShapes, family, familyMask], [2, 2, 0x7fef]);
    assert.equal(view.collisionShapeInstance(1).shape.type, "convexHull");
    assert.deepEqual(view.collisionShapeInstance(1).frame.position, [0, 0, 1]);
    assert.equal(view.collisionShapeInstance(2), null);
}
assert.throws(() => world.setCollisionModel(7, kept));
assert.throws(() => model([cube(1), { rotation: [2, 0, 0, 0] }]));

// AddShape documents the frame as the pose of the shape; ChCollisionModelBullet drops it for a triangle mesh.
world.setCollisionModel(body, model([meshShape(1, 0.01), raised(3)]));
const { min, max } = world.modelBounds(body);
assert.ok(min[2] > 2.8 && max[2] < 3.2);
assert.ok(Math.abs(world.rayHit([0, 0, 5], [0, 0, 0]).point[2] - 3.11) < 1e-6);

// The depths of the contacts of two bodies that turn together, the second one at `offset`.
const touching = async (shapes, offset, turn = [1, 0, 0, 0]) => {
    const pair = await createSystem(source, [0, 0, 0]);
    const lists = pair.collisionModels();
    for (const [i, s] of shapes.entries()) {
        const id = pair.addBody({});
        const list = lists.create();
        list.addShape(s);
        pair.setCollisionModel(id, list);
        const [w, ...u] = turn;
        const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        const t = cross(u, offset).map(x => 2 * x), n = cross(u, t);
        if (i) pair.setPosition(id, offset.map((x, k) => x + w * t[k] + n[k]));
        pair.setOrientation(id, turn);
    }
    return pair.contacts().map(c => c.depth);
};
const only = depths => assert.ok(depths.length === 1 && Math.abs(depths[0] + 0.01) < 1e-7, `${depths}`);
const disc = pathShape(paths[3]);
// The compiled segment loses this contact in the XZ plane (cbt2DShape.cpp:171-181).
const slope = pathShape([line(-1, -0.4, 1, 0.4)]), normal = [-0.4, 1, 0].map(x => x / Math.sqrt(1.16));
for (const turn of [[1, 0, 0, 0], [Math.sqrt(0.5), Math.sqrt(0.5), 0, 0], [Math.sqrt(0.5), 0, Math.sqrt(0.5), 0], [0.5, 0.5, 0.5, 0.5]]) {
    only(await touching([slope, disc], [0.6, 0.24, 0].map((x, k) => x + 0.19 * normal[k]), turn));
}
// The compiled class finds nothing on a full concave circle.
only(await touching([pathShape(paths[4]), disc], [0, -0.16, 0]));
only(await touching([pathShape([arc(0, 0, 0.35, 0, 2 * Math.PI, true)]), disc], [0, -0.16, 0]));
assert.deepEqual(await touching([pathShape([arc(0, 0, 0.19, 0, 2 * Math.PI, true)]), disc], [0, -0.16, 0]), []);
assert.deepEqual(await touching([pathShape(paths[4]), disc], [0, 0.16, 0]), []);
// A ray passes a path; its frame moves it, which the compiled narrow phase ignores.
world.setCollisionModel(body, model([pathShape(paths[4]), { position: [3, 1, 0] }]));
const other = world.addBody({});
world.setCollisionModel(other, model([disc]));
world.setPosition(other, [0, -0.16, 0]);
assert.equal(world.contacts().length, 0);
world.setPosition(other, [3, 0.84, 0]);
assert.equal(world.contacts().length, 1);
assert.equal(world.rayHit([3, 0.84, 1], [3, 0.84, -1]), null);
// The compiled class drops the position of a point and divides by zero at the poles of a barrel.
world.setPosition(other, [9, 9, 9]);
world.setCollisionModel(body, model([{ type: "point", point: [0, 0, 1], radius: 0.1 }]));
assert.ok(apart(world.rayHit([0, 0, 3], [0, 0, 0]).point, [0, 0, 1.1]) < 1e-6);
assert.equal(world.contactable(body).collisionShapeInstance(0).shape.type, "point");
world.setCollisionModel(body, model([barrel([-0.2, 0.25, 0.8], [0.2, 0.15])]));
assert.ok(Math.abs(world.rayHit([0, 3, 0], [0, 0, 0]).point[1] - 0.29) < 1e-3);
assert.ok(Math.abs(world.rayHit([0, -3, 0], [0, 0, 0]).point[1] + 0.24) < 1e-3);
// A mesh without connectivity has the type of a mesh, and no archive.
const separate = await createCollisionShape(source, { ...meshShape(1, 0.02), isConvex: true, connected: false });
const { type, radius, boundingBox, parameters } = separate.state();
assert.deepEqual([type, radius, boundingBox.max], ["triangleMesh", 0.02, [0.2, 0.15, 0.1].map(v => v + 0.02)]);
assert.deepEqual(parameters.slice(0, 5), [2, 1, 0.02, 36, 12]);
assert.throws(() => separate.archive());
