// Set CHRONO_ROUNDED_TRACE to save full rows for mesh-rounded-drop.py.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const replay = await createSystem(module);
const dt = 1 / 256;
const gravity = [0, 0, -9.81];
const floor = { fixed: true, mesh: {
    vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
    triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
} };
const lower = { sphere: { radius: 0.125 }, capsule: { capsule: [0.125, 0.375] } };
const upper = {
    sphere: { radius: 0.1875 }, capsule: { capsule: [0.1875, 0.5] },
    box: { box: [0.5, 0.375, 0.5] }, cylinder: { cylinder: [0.25, 0.5] },
};
const pairs = ["sphere-box", "sphere-cylinder", "capsule-cylinder", "sphere-sphere",
    "sphere-capsule", "capsule-capsule", "capsule-box"];

function halfHeight(shape) {
    if (shape.radius) return shape.radius;
    if (shape.capsule) return shape.capsule[0] + shape.capsule[1] / 2;
    return (shape.box?.[2] ?? shape.cylinder[1]) / 2;
}

const mobile = mode => mode === "mobile" || mode === "filtered";

// Variants 0 and 1 retain the original forward and reverse insertion order.
// The filtered fixture repeats all six orders with envelopes.
const orders = [[0, 1, 2], [2, 1, 0], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1]];

function setup(pair, friction, variant, mode) {
    world.reset(gravity);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    world.setMeshContactMode("scalar");
    const [first, second] = pair.split("-");
    const a = lower[first], b = upper[second];
    const filtered = mode === "filtered";
    const za = halfHeight(a) + floor.mesh.sweepRadius - 1 / 1024;
    const zb = filtered ? halfHeight(b) + floor.mesh.sweepRadius - 1 / 1024
        : za + halfHeight(a) + halfHeight(b) - 1 / 1024;
    const base = mobile(mode) ? { mesh: floor.mesh, mass: 2 } : floor;
    const layers = [base, { ...a, mass: 2, position: [filtered ? 0.375 : 0.5, 0.5, za] },
        { ...b, mass: 2, position: [filtered ? 0.625 : 0.5, 0.5, zb] }];
    const ids = [];
    for (const layer of orders[variant % orders.length]) {
        const shape = layers[layer];
        const id = addSharp(world, shape);
        ids[layer] = id;
        if (variant >= orders.length) world.setCollisionEnvelope(id, layer === 0 ? 1 / 512 : 1 / 256);
        if (filtered && layer) world.setCollisionFilter(id, 1, 0x7ffd);
        else world.setCollisionFilter(id, 0, 0x7fff);
        if (mode === "cohesive") world.setCohesionImpulse(id, 1 / 256);
        if (mobile(mode) || mode === "both" || mode === "compliant" || (mode === "floor" && layer < 2)) {
            world.setContactResistance(id, { rolling: 1 / 128, spinning: 1 / 256 });
        }
        if (mode === "compliant") {
            world.setContactCompliance(id, {
                normal: 1 / 32768, tangential: 1 / 65536,
                rolling: 1 / 131072, spinning: 1 / 262144, damping: 1 / 64,
            });
        }
        if (!shape.fixed) world.setInertia(id, [1, 1, 1]);
        if (!layer) continue;
        if (shape.box) world.setMeshBoxMargin(id, 1 / 128);
        if (shape.cylinder) world.setMeshCylinderMargin(id, 1 / 128);
        world.setVelocity(id, layer === 1 ? [0.125, 0, -0.375] : [0, 0, -0.75]);
    }
    return ids;
}

function appendHit(row, hit, ids) {
    const a = ids.indexOf(hit.a), b = ids.indexOf(hit.b);
    assert.ok(a >= 0 && b >= 0 && a !== b);
    const [x, y, z] = hit.normal;
    // Match Chrono's second normalization when constructing the contact plane.
    const scale = 1 / Math.sqrt(x * x + y * y + z * z);
    const normal = hit.normal.map(v => v * scale);
    if (a < b) row.push(a, b, hit.depth, ...hit.pointA, ...hit.pointB, ...normal);
    else row.push(b, a, hit.depth, ...hit.pointB, ...hit.pointA, ...normal.map(v => -v));
}

async function compare(mode, suffix, trace) {
    const file = new URL(`./mesh-rounded-drop${suffix}.csv`, import.meta.url);
    const fixtures = (await readFile(file, "utf8")).trim().split("\n");
    const rows = [];
    let scene = 0;
    for (const pair of pairs) {
        for (const friction of [0, 0.5]) {
            const variants = mode === "filtered" ? 2 * orders.length : 2;
            for (let variant = 0; variant < variants; variant++) {
                const [name, mu, order, schedule, ...state] = fixtures[scene++].split(",");
                assert.deepEqual([name, Number(mu), Number(order)], [pair, friction, variant]);
                const expected = schedule.split(" ");
                assert.equal(expected.length, 128);
                const ids = setup(pair, friction, variant, mode);
                const movers = ids.slice(1);
                if (mobile(mode)) movers.push(ids[0]);
                assert.equal(state.length, 13 * movers.length);
                for (let step = 0; step < 128; step++) {
                    const row = [pair, friction, variant, step];
                    const key = row.join("/");
                    const hits = world.contacts();
                    const before = movers.map(id => world.state(id).velocity);
                    replay.restore(world.checkpoint());
                    assert.deepEqual(replay.contacts(), hits, key);
                    world.step(dt);
                    replay.step(dt);
                    assert.deepEqual(replay.checkpoint(), world.checkpoint(), key);
                    for (const id of movers) {
                        const s = world.state(id);
                        row.push(...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity);
                    }
                    for (const [i, id] of movers.entries()) {
                        const velocity = world.state(id).velocity;
                        const impulse = world.contactLoad(id).force.map(f => dt * f);
                        impulse.forEach((v, j) => assert.ok(
                            Math.abs(v - 2 * (velocity[j] - before[i][j] - gravity[j] * dt)) < 1e-10, key));
                        row.push(...impulse);
                    }
                    const iterations = world.contactSolveStats()?.iterations ?? 0;
                    row.push(hits.length, iterations);
                    for (const hit of hits) appendHit(row, hit, ids);
                    assert.equal(row.length, 6 + 16 * movers.length + 12 * hits.length, key);
                    assert.ok(row.slice(1).every(Number.isFinite), key);
                    const sequence = hits.map(hit => {
                        const a = ids.indexOf(hit.a), b = ids.indexOf(hit.b);
                        if (mode === "filtered") {
                            assert.equal(Math.min(a, b), 0, key);
                            return Math.max(a, b) - 1;
                        }
                        assert.equal(Math.abs(a - b), 1, key);
                        return Math.min(a, b);
                    }).join("");
                    assert.equal(iterations + ":" + sequence, expected[step], key);
                    if (step === 127) {
                        state.forEach((value, i) => {
                            const delta = Math.abs(row[i + 4] - Number(value));
                            // Chrono exports its unnormalized quaternion.
                            if (i % 13 >= 3 && i % 13 <= 6) assert.ok(delta < 1e-14, key);
                            else assert.equal(delta, 0, key);
                        });
                    }
                    if (trace) rows.push(row.join(","));
                }
            }
        }
    }
    assert.equal(scene, fixtures.length);
    if (trace) await writeFile(trace, rows.join("\n") + "\n");
}

await compare("none", "", process.env.CHRONO_ROUNDED_TRACE);
await compare("both", "-resistance", process.env.CHRONO_RESISTANCE_TRACE);
await compare("floor", "-mixed-resistance", process.env.CHRONO_MIXED_TRACE);
await compare("compliant", "-compliant", process.env.CHRONO_COMPLIANT_TRACE);
await compare("cohesive", "-cohesive", process.env.CHRONO_COHESIVE_TRACE);
await compare("mobile", "-mobile", process.env.CHRONO_MOBILE_TRACE);
await compare("filtered", "-filtered", process.env.CHRONO_FILTERED_TRACE);
