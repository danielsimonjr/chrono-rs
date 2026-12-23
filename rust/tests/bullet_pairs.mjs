// Replay the C++ Bullet contacts of every primitive pair through Wasm. Same file, scenes and tolerance as
// bullet_pairs.rs: default envelope and margin, scalar contact mode, Chrono PSOR, the pose of every row set as recorded,
// the same contact count, and every coordinate, normal component and distance within 2.2e-15.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./bullet-pairs.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 2.2e-15;
// pi/2 about Y, as the glibc cosine and sine of the C++ generator give it.
const FIXED_CAPSULE = [0.70710678118654757, 0, 0.70710678118654746, 0];

function shape(kind, moving) {
    const body = { mass: 10, inertia: [1, 1, 1] };
    if (kind === 0) body.radius = moving ? 0.25 : 0.5;
    if (kind === 1) body.box = moving ? [0.5, 0.375, 0.25] : [2, 2, 0.5];
    if (kind === 2) body.capsule = moving ? [0.125, 0.375] : [0.25, 1];
    if (kind === 3) body.cylinder = moving ? [0.25, 0.25] : [0.5, 0.5];
    if (!moving) body.fixed = true;
    return body;
}

// The scene of one pair and insertion order, and the ID of the moving body.
async function scene(pair, order) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    const still = shape(pair % 4, false);
    const moving = shape(Math.floor(pair / 4), true);
    let id;
    if (order === 0) {
        const fixed = world.addBody(still);
        id = world.addBody(moving);
        if (pair % 4 === 2) world.setReferenceToWorld(fixed, { position: [0, 0, 0], rotation: FIXED_CAPSULE });
    } else {
        id = world.addBody(moving);
        const fixed = world.addBody(still);
        if (pair % 4 === 2) world.setReferenceToWorld(fixed, { position: [0, 0, 0], rotation: FIXED_CAPSULE });
    }
    assert.equal(world.collisionEnvelope(id), 0.03);
    return { world, id };
}

// Rows of one pose or step, grouped by (part, pair, order, case).
const groups = [];
for (const row of rows) {
    assert.equal(row.length, 23);
    const last = groups.at(-1);
    if (last && row.slice(0, 4).every((x, i) => x === last.key[i])) {
        if (row[11] > 0) last.points.push(row.slice(13));
    } else {
        groups.push({ key: row.slice(0, 4), pose: { position: row.slice(4, 7), rotation: row.slice(7, 11) },
            points: row[11] > 0 ? [row.slice(13)] : [] });
    }
}

function contacts(world, id, pose) {
    world.setReferenceToWorld(id, pose);
    world.setVelocity(id, [0, 0, 0]);
    world.setAngularVelocity(id, [0, 0, 0]);
    const found = world.contacts().map(hit => {
        const [moving, fixed, sign] = hit.a === id ? [hit.pointA, hit.pointB, -1] : [hit.pointB, hit.pointA, 1];
        return [...moving, ...fixed, ...hit.normal.map(x => sign * x), hit.depth];
    });
    world.step(1e-6);
    return found;
}

// Each C++ point against the nearest unused Wasm point.
function largestDifference(wasm, cpp) {
    assert.equal(wasm.length, cpp.length);
    const unused = [...wasm];
    let worst = 0;
    for (const point of cpp) {
        const distance = a => Math.max(...a.map((x, i) => Math.abs(x - point[i])));
        const best = unused.reduce((k, a, i) => (distance(a) < distance(unused[k]) ? i : k), 0);
        worst = Math.max(worst, distance(unused.splice(best, 1)[0]));
    }
    return worst;
}

const poses = groups.filter(g => g.key[0] === 0);
assert.equal(poses.length, 16 * 2 * 40);
let worst = 0;
let touching = 0;
for (const g of poses) {
    const [, pair, order, kase] = g.key;
    const { world, id } = await scene(pair, order);
    const wasm = contacts(world, id, g.pose);
    assert.equal(wasm.length, g.points.length, `pair ${pair} order ${order} case ${kase}`);
    const diff = largestDifference(wasm, g.points);
    assert.ok(diff < TOLERANCE, `pair ${pair} order ${order} case ${kase}: ${diff}`);
    worst = Math.max(worst, diff);
    touching += wasm.length > 0;
}
assert.ok(touching > 800, String(touching));
console.log(`static poses: ${touching} with contacts, largest difference ${worst}`);

worst = 0;
let steps = 0;
for (let pair = 0; pair < 16; ++pair) {
    for (let order = 0; order < 2; ++order) {
        const { world, id } = await scene(pair, order);
        const path = groups.filter(g => g.key[0] === 1 && g.key[1] === pair && g.key[2] === order);
        assert.equal(path.length, 20);
        for (const g of path) {
            const wasm = contacts(world, id, g.pose);
            assert.equal(wasm.length, g.points.length, `pair ${pair} order ${order} step ${g.key[3]}`);
            const diff = largestDifference(wasm, g.points);
            assert.ok(diff < TOLERANCE, `pair ${pair} order ${order} step ${g.key[3]}: ${diff}`);
            worst = Math.max(worst, diff);
            steps += 1;
        }
    }
}
console.log(`trajectories: ${steps} steps, largest difference ${worst}`);

// Thin shapes: Bullet rounds the cylinder and the plate by the whole margin but reports only distances below the
// sum of their clamped margins (0.005 m each); over the thick box the third lift is reported (see bullet_pairs.rs).
worst = 0;
const thin = groups.filter(g => g.key[0] === 2);
assert.equal(thin.length, 2 * 2 * 7);
for (const g of thin) {
    const [, pair, order, kase] = g.key;
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    const plate = { fixed: true, mass: 10, inertia: [1, 1, 1], box: [2, 2, [0.05, 0.5][pair]] };
    const cylinder = { mass: 10, inertia: [1, 1, 1], cylinder: [0.2, 0.05] };
    let id;
    if (order === 0) {
        world.addBody(plate);
        id = world.addBody(cylinder);
    } else {
        id = world.addBody(cylinder);
        world.addBody(plate);
    }
    const wasm = contacts(world, id, g.pose);
    assert.equal(wasm.length, g.points.length, `thin pair ${pair} order ${order} case ${kase}`);
    assert.equal(wasm.length, Number(kase < [2, 3][pair]), `thin pair ${pair} case ${kase}`);
    const diff = largestDifference(wasm, g.points);
    assert.ok(diff < TOLERANCE, `thin pair ${pair} order ${order} case ${kase}: ${diff}`);
    worst = Math.max(worst, diff);
}
console.log(`thin shapes: largest difference ${worst}`);

// Rolling spheres: Bullet clears the sphere-sphere manifold in every pass, so each pose reports one point (see
// bullet_pairs.rs).
worst = 0;
for (let order = 0; order < 2; ++order) {
    const { world, id } = await scene(0, order);
    const path = groups.filter(g => g.key[0] === 3 && g.key[1] === 0 && g.key[2] === order);
    assert.equal(path.length, 8);
    for (const g of path) {
        const wasm = contacts(world, id, g.pose);
        assert.equal(g.points.length, 1, `rolling order ${order} step ${g.key[3]}`);
        assert.equal(wasm.length, 1, `rolling order ${order} step ${g.key[3]}`);
        const diff = largestDifference(wasm, g.points);
        assert.ok(diff < TOLERANCE, `rolling order ${order} step ${g.key[3]}: ${diff}`);
        worst = Math.max(worst, diff);
    }
}
console.log(`rolling spheres: largest difference ${worst}`);

// A plate thinner than twice the safe margin: the compiled class gives it a negative core, the port clamps the
// rounding (see bullet_pairs.rs). Count as compiled, distance equal to the lift and fixed point on the face at 0.005.
const plateLifts = [-0.002, 0.002, 0.01, 0.02, 0.035, 0.05];
const FACE = 1e-7;
const plates = groups.filter(g => g.key[0] === 4);
assert.equal(plates.length, 4 * 2 * 6);
for (const g of plates) {
    const [, moving, order, kase] = g.key;
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    const plate = { fixed: true, mass: 10, inertia: [1, 1, 1], box: [2, 2, 0.01] };
    let id;
    if (order === 0) {
        world.addBody(plate);
        id = world.addBody(shape(moving, true));
    } else {
        id = world.addBody(shape(moving, true));
        world.addBody(plate);
    }
    const wasm = contacts(world, id, g.pose);
    const what = `plate shape ${moving} order ${order} case ${kase}`;
    assert.equal(wasm.length, g.points.length, what);
    assert.equal(wasm.length, [1, 4, 1, 1][moving], what);
    for (const p of wasm) {
        assert.ok(Math.abs(p[9] - plateLifts[kase]) < FACE, `${what}: ${p[9]}`);
        assert.ok(Math.abs(p[5] - 0.005) < FACE, `${what}: ${p[5]}`);
    }
}
console.log("thin plate: counts and faces as compiled");
