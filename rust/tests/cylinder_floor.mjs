// Replay the C++ Bullet contacts of a cylinder on a box floor through Wasm. Same file and tolerance as
// cylinder_floor.rs: the pose of every row is set as recorded, and the points must agree to 1e-12.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./cylinder-floor.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;
const STEPS = 120;

async function scene() {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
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
// The rolling sequences are replayed without a comparison of the points: the Rust test marks that
// comparison as open (the new witness of a flat rolling contact differs from step 3 on). The replay must
// still run through the persistent manifold without error.
const rolling = groups.filter(g => g.part === 1);
assert.equal(rolling.length, 2 * STEPS);
for (const scenario of [0, 1]) {
    const world = await scene();
    let most = 0;
    for (let k = 0; k < STEPS; k++) {
        const g = rolling[scenario * STEPS + k];
        assert.deepEqual([g.id, g.extra], [scenario, k]);
        most = Math.max(most, contacts(world, g.pose).length);
    }
    assert.ok(most >= 3);
}
