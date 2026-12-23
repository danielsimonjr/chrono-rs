// Replay the C++ Bullet contacts of a cylinder on a box floor through Wasm. Same file and tolerance as
// cylinder_floor.rs: the pose of every row is set as recorded, and the points must agree to 2.2e-15.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./cylinder-floor.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 2.2e-15;
const STEPS = 120;

async function scene(mode = "scalar") {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode(mode);
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    world.addBody({ fixed: true, mass: 1, position: [0, 0, -0.5], box: [20, 20, 1] });
    world.addBody({ mass: 10, cylinder: [0.467, 0.254] });
    world.setCollisionEnvelope(0, 0.03);
    world.setCollisionEnvelope(1, 0.03);
    world.setMeshBoxMargin(0, 0.01);
    world.setMeshCylinderMargin(1, 0.01);
    return world;
}

// Rows of one pose or step, grouped by (part, id, extra).
const groups = [];
for (const row of rows) {
    assert.equal(row.length, 22);
    const last = groups.at(-1);
    if (last && last.part === row[0] && last.id === row[1] && last.extra === row[2]) {
        if (row[10] > 0) last.points.push(row.slice(12));
    } else {
        groups.push({ part: row[0], id: row[1], extra: row[2],
            pose: { position: row.slice(3, 6), rotation: row.slice(6, 10) },
            points: row[10] > 0 ? [row.slice(12)] : [] });
    }
}

function contacts(world, pose) {
    world.setReferenceToWorld(1, pose);
    world.setVelocity(1, [0, 0, 0]);
    world.setAngularVelocity(1, [0, 0, 0]);
    const found = world.contacts().map(hit => {
        const [cylinder, floor, sign] = hit.a === 1 ? [hit.pointA, hit.pointB, -1] : [hit.pointB, hit.pointA, 1];
        return [...cylinder, ...floor, ...hit.normal.map(x => sign * x), hit.depth];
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

const staticPoses = groups.filter(g => g.part === 0);
assert.equal(staticPoses.length, 30);
let worst = 0;
for (const g of staticPoses) {
    assert.equal(g.points.length, 1);
    const diff = largestDifference(contacts(await scene(), g.pose), g.points);
    assert.ok(diff < TOLERANCE, `case ${g.id} lift ${g.extra}: ${diff}`);
    worst = Math.max(worst, diff);
}
console.log(`static poses: largest difference ${worst}`);

// The analytic contacts of the default mode: the same gap and normal as Bullet with its rounded rim, and points on the
// cylinder. cylinder_floor.rs describes the rounding and the tolerances.
const turnBack = ([w, x, y, z], v) => {
    const t = [z * v[1] - y * v[2], x * v[2] - z * v[0], y * v[0] - x * v[1]].map(c => 2 * c);
    return [v[0] + w * t[0] + z * t[1] - y * t[2], v[1] + w * t[1] + x * t[2] - z * t[0], v[2] + w * t[2] + y * t[0] - x * t[1]];
};
for (const g of staticPoses) {
    const name = `case ${g.id} lift ${g.extra}`;
    const found = contacts(await scene("auto"), g.pose);
    assert.ok(found.length > 0, name);
    const gap = Math.min(...found.map(point => point[9]));
    const axis = turnBack(g.pose.rotation, g.points[0].slice(6, 9));
    const rounding = 0.01 * (Math.abs(axis[2]) + Math.hypot(axis[0], axis[1]) - 1);
    assert.ok(Math.abs(gap + rounding - g.points[0][9]) < 1e-4, `${name}: ${gap}`);
    assert.ok(Math.abs(gap - g.extra) < 1e-10, `${name}: ${gap}`);
    for (const point of found) {
        for (let k = 6; k < 9; k++) assert.ok(Math.abs(point[k] - g.points[0][k]) < 2e-4, name);
        const on = turnBack(g.pose.rotation, point.slice(0, 3).map((x, i) => x - g.pose.position[i]));
        const outside = Math.max(Math.hypot(on[0], on[1]) - 0.467, Math.abs(on[2]) - 0.127);
        assert.ok(Math.abs(outside) < 1e-8 && Math.abs(point[5]) < 1e-8, `${name}: ${outside} ${point[5]}`);
    }
}
// Every step of both rolling sequences: count, points, normal and distance, as in cylinder_floor.rs.
const rolling = groups.filter(g => g.part === 1);
assert.equal(rolling.length, 2 * STEPS);
worst = 0;
for (const scenario of [0, 1]) {
    const world = await scene();
    let most = 0;
    for (let k = 0; k < STEPS; k++) {
        const g = rolling[scenario * STEPS + k];
        assert.deepEqual([g.id, g.extra], [scenario, k]);
        const found = contacts(world, g.pose);
        const diff = largestDifference(found, g.points);
        assert.ok(diff < TOLERANCE, `scenario ${scenario} step ${k}: ${diff}`);
        worst = Math.max(worst, diff);
        most = Math.max(most, found.length);
    }
    assert.ok(most >= 3);
}
console.log(`rolling: largest difference ${worst}`);
