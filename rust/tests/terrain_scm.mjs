// Replays terrain-scm.csv (the compiled SCMTerrain, SCMTerrain.cpp) through Wasm:
// triangle-mesh bodies with imposed motion on a flat SCM patch.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("terrain-scm.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 10986);
// Same declaration and reasons as terrain_scm.rs.
const TOL = 1e-11;
const DELTA = 0.0625, DT = 0.01, ENVELOPE = 0.0078125, NX = 20, NY = 12;

let worst = 0;
function scaled(what, actual, expected, scale = 1) {
    const err = Math.abs(actual - expected) / Math.max(Math.abs(expected), scale);
    assert.ok(err <= TOL, `${what}: ${actual} vs ${expected}`);
    worst = Math.max(worst, err);
}

const axis = (v, a) => [Math.cos(a / 2), ...v.map(c => c * Math.sin(a / 2))];
const mul = ([aw, ax, ay, az], [bw, bx, by, bz]) => [
    aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw];
const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];
function rotate([w, ...q], v) {
    const t = cross(q, v).map(c => 2 * c);
    const u = cross(q, t);
    return v.map((c, i) => c + w * t[i] + u[i]);
}

function wheel(r, w, n) {
    const vertices = [];
    for (let k = 0; k < n; k++) {
        const a = 2 * Math.PI * (k + 0.5) / n;
        vertices.push([r * Math.cos(a), -w, r * Math.sin(a)], [r * Math.cos(a), w, r * Math.sin(a)]);
    }
    const triangles = [];
    for (let k = 0; k < n; k++) {
        const a = 2 * k, b = 2 * ((k + 1) % n);
        triangles.push([a, b, a + 1], [b, b + 1, a + 1]);
    }
    for (let k = 1; k + 1 < n; k++) triangles.push([0, 2 * (k + 1), 2 * k], [1, 2 * k + 1, 2 * (k + 1) + 1]);
    return { vertices, triangles, margin: ENVELOPE };
}

function cuboid([hx, hy, hz]) {
    const vertices = [];
    for (let k = 0; k < 8; k++) vertices.push([k & 1 ? hx : -hx, k & 2 ? hy : -hy, k & 4 ? hz : -hz]);
    const triangles = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
        [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
    return { vertices, triangles, margin: ENVELOPE };
}

function wheelPose(k, x0, y0) {
    const t = k * DT;
    const [depth, rate] = k < 20 ? [0.002 * k, 0.2] : k < 30 ? [0.04 - 0.003 * (k - 20), -0.3]
        : k < 36 ? [-0.2, 0] : [0.004 * (k - 36), 0.4];
    return [[x0 + 0.5 * t, y0 + 0.03 * t, 0.3 - depth], [0.5, 0.03, -rate], [0.1, 1.2, 0.02],
        mul(axis([1, 0, 0], 0.05 + 0.1 * t), axis([0, 1, 0], 1.2 * t))];
}

function boxPose(k) {
    const t = k * DT;
    const depth = k < 25 ? 0.0015 * k : 0.0375 - 0.0005 * (k - 25);
    return [[-0.5 + 0.3 * t, 0.2 - 0.2 * t, 0.05 - depth], [0.3, -0.2, k < 25 ? -0.15 : 0.05], [0, 0.05, 0.5],
        mul(axis([0, 0, 1], 0.3 + 0.5 * t), axis([1, 0, 0], -0.04))];
}

function guestPose(k) {
    const t = k * DT;
    return [[-0.1 + 0.5 * t, 0.07 + 0.03 * t, 0.05 - 0.001 * k], [0.5, 0.03, -0.1], [0, 0, 0], axis([0, 0, 1], 0.6)];
}

function dozerPose(k) {
    const t = k * DT;
    return [[-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k], [0.4, -0.1, -0.08], [0, 0, 0.2],
        axis([0, 0, 1], 0.3 + 0.2 * t)];
}

function slidePose(k) {
    const t = Math.min(k, 20) * DT;
    return [[-0.3 + 0.5 * t, 0.1 + 0.2 * t, 0.05 - 0.001 * k], k < 20 ? [0.5, 0.2, -0.1] : [0, 0, -0.1], [0, 0, 0],
        axis([0, 0, 1], 0.2)];
}

const soils = [
    { kPhi: 2e5, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30, janosi: 0.01, elastic: 4e7, damping: 3e4 },
    { kPhi: 3e5, kC: 5e4, n: 0.8, cohesion: 800, frictionDegrees: 25, janosi: 0.02, elastic: 2e7, damping: 2e4 },
];
const frames = [
    { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
    { position: [1, -2, 0.5], rotation: mul(axis([0, 0, 1], 0.5), axis([1, 0, 0], 0.2)) },
];

let nodes = 0;
for (const scene of [0, 1, 2, 3, 4, 5, 6]) {
    const world = await createSystem(module);
    const frame = frames[scene === 2 ? 1 : 0];
    const soil = soils[scene === 1 ? 1 : 0];
    const bodies = [world.addBody({ mass: 1000 })];
    const items = [{ body: bodies[0], mesh: scene >= 4 ? cuboid([0.15, 0.1, 0.05]) : wheel(0.3, 0.125, 20) }];
    let activeDomains = [{ body: bodies[0], dimensions: [0.8, 0.5, 0.8] }];
    if (scene === 1) {
        bodies.push(world.addBody({ mass: 1000 }));
        items.push({ body: bodies[1], mesh: cuboid([0.15, 0.1, 0.05]),
            material: { cohesion: 500, frictionDegrees: 25, janosi: 0.02, areaRatio: 0.4 } });
        activeDomains.push({ body: bodies[1], dimensions: [0.5, 0.4, 0.3] });
    } else if (scene >= 4) {
        activeDomains = [{ body: bodies[0], dimensions: [0.5, 0.4, 0.3] }];
    } else if (scene === 3) {
        bodies.push(world.addBody({ mass: 1000 }));
        items.push({ body: bodies[1], mesh: cuboid([0.15, 0.1, 0.05]) });
        activeDomains = [
            { body: bodies[0], center: [0.12, 0, -0.1], dimensions: [0.35, 0.3, 0.5] },
            { body: bodies[0], center: [-0.1, 0, 0], dimensions: [0.2, 0.2, 0.2] },
            { body: bodies[1], center: [0.05, 0, 0], dimensions: [0.2, 0.06, 0.3] },
            { body: bodies[1], center: [0, 0, -0.6], dimensions: [0.4, 0.3, 0.2] },
        ];
    }
    world.setScm({ origin: [-NX * DELTA, -NY * DELTA, 0], columns: 2 * NX + 1, rows: 2 * NY + 1, spacing: DELTA,
        soil, bodies: items, referenceFrame: frame, activeDomains,
        // Scene 6 smooths three times; its generator sweeps the nodes by row, then column.
        ...(scene === 4 || scene === 6 ? { bulldozing: { erosionAngleDegrees: 40, flowFactor: 1.2,
            iterations: scene === 6 ? 3 : 0, propagations: 2 } } : {}),
        // Scene 5 needs the world +X tangent of a zero tangential speed.
        ...(scene === 5 ? { compiledQuirks: true } : {}) });
    const recorded = new Set();
    // Rotation first, then the velocities, as in the generator.
    const impose = (body, [pos, vel, angvel, rot]) => {
        world.setOrientation(body, mul(frame.rotation, rot));
        world.setPosition(body, rotate(frame.rotation, pos).map((c, i) => c + frame.position[i]));
        world.setVelocity(body, rotate(frame.rotation, vel));
        world.setAngularVelocity(body, rotate(frame.rotation, angvel));
    };
    let k = -1;
    for (const r of rows.filter(r => r[1] === scene)) {
        if (r[0] !== 3 && r[2] !== k) {
            k = r[2];
            impose(bodies[0], scene === 5 ? slidePose(k) : scene >= 4 ? dozerPose(k)
                : wheelPose(k, scene === 1 ? 0.2 : -0.4, scene === 1 ? -0.3 : 0.05));
            if (scene === 1) impose(bodies[1], boxPose(k));
            if (scene === 3) impose(bodies[1], guestPose(k));
            world.step(DT);
        }
        if (r[0] === 0) {
            const load = world.scmLoad(bodies[r[3]]);
            [...load.force, ...load.torque].forEach((v, i) => scaled(`load ${scene} ${k}`, v, r[4 + i]));
        } else if (r[0] === 1) {
            const { hits, patches, active } = world.scmStats();
            assert.deepEqual([hits, patches, active], r.slice(3, 6), `scene ${scene} step ${k}`);
        } else if (r[0] === 2) {
            const n = world.scmNode(r[3] + NX, r[4] + NY);
            const what = `node ${scene} ${k} ${r[3]} ${r[4]}`;
            assert.notEqual(n.body, null, what);
            const stiff = soil.elastic * r[6];
            scaled(what, n.pressure, r[9], stiff);
            // The C++ node keeps the soil-only shear stress.
            if (n.body === bodies[0]) scaled(what, n.shear, r[12], stiff);
            [n.level, n.plasticSinkage + n.elasticSinkage, n.plasticSinkage, n.elasticSinkage, n.yieldPressure,
                n.shearDisplacement].forEach((v, i) => scaled(what, v, r[[5, 6, 7, 8, 10, 11][i]]));
            nodes++;
        } else if (r[0] === 4) {
            const n = world.scmNode(r[3] + NX, r[4] + NY);
            assert.ok(n.pressure <= 0);
            scaled(`raised ${k}`, n.level, r[5]);
        } else if (r[0] === 5) {
            assert.equal(world.scmBulldozing().erosionNodes, r[3], `step ${k}`);
        } else {
            recorded.add((r[2] + NX) + "," + (r[3] + NY));
            const n = world.scmNode(r[2] + NX, r[3] + NY);
            [n.level, n.plasticSinkage, n.yieldPressure, n.shearDisplacement]
                .forEach((v, i) => scaled(`history ${scene}`, v, r[4 + i]));
        }
    }
    for (let row = 0; row <= 2 * NY; row++) {
        for (let column = 0; column <= 2 * NX; column++) {
            if (recorded.has(column + "," + row)) continue;
            const n = world.scmNode(column, row);
            assert.deepEqual([n.level, n.plasticSinkage, n.yieldPressure, n.shearDisplacement], [0, 0, 0, 0]);
        }
    }
}
assert.equal(nodes, rows.filter(r => r[0] === 2).length);
console.log(`terrain-scm: ${rows.length} rows, ${nodes} loaded nodes, largest scaled error ${worst.toExponential(3)}`);

// Domain limits: 1024 boxes are accepted, a 1025th, a negative size or an
// unknown body is refused, and a refusal keeps the installed grid.
{
    const world = await createSystem(module);
    const body = world.addBody({ mass: 1 });
    const base = { origin: [0, 0, 0], columns: 3, rows: 3, spacing: 0.1, bodies: [{ body, mesh: cuboid([0.1, 0.1, 0.1]) }] };
    const box = { body, dimensions: [0.2, 0.2, 0.2] };
    world.setScm({ ...base, activeDomains: Array(1024).fill(box) });
    const saved = world.checkpoint();
    for (const activeDomains of [Array(1025).fill(box), [], [{ ...box, dimensions: [0.2, -0.1, 0.2] }],
        [{ ...box, center: [0, Infinity, 0] }], [{ ...box, extra: 1 }], [{ ...box, body: 5 }]]) {
        assert.throws(() => world.setScm({ ...base, activeDomains }), RangeError);
        assert.deepEqual(world.checkpoint(), saved);
    }
    assert.throws(() => world.setScm({ ...base, compiledQuirks: 1 }), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    world.restore(saved);
    assert.deepEqual(world.checkpoint(), saved);
}
// The raw ABI checks the count before reading the boxes and stays small.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    assert.ok(wasm.reset(0, 0, 0));
    assert.equal(wasm.add_body(1, 0, 0, 0, true, 1), 0);
    const setRaw = tail => {
        const data = [0, 0, 0, 1, 1024, 0, 1, 0, 20, 0.01, 4096, 0, 0, 0, 0, 0, 0, ...tail];
        const offset = wasm.mesh_values(data.length) >>> 0;
        new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
        return wasm.scm_set(1, 1, 1);
    };
    const boxes = n => [-3, n, ...Array(n).fill([0, 0, 0, 0, 1, 1, 1]).flat()];
    assert.ok(setRaw(boxes(1024)));
    for (const bad of [boxes(1025), [-3, 0], [-3, 2, ...boxes(1).slice(2)], [-3, 1.5, ...boxes(1).slice(2)],
        [-3, 1, 0, 0, 0, 0, 1, -1, 1], [-3, 1, 2 ** 32, 0, 0, 0, 1, 1, 1],
        // Counts and IDs at the 32-bit limit must not wrap a length check.
        [-3, 4294967295, ...boxes(1).slice(2)], [-3, 1, 4294967295, 0, 0, 0, 1, 1, 1]]) {
        assert.equal(setRaw(bad), 0);
    }
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
}
// setPosition moves the body and refuses a nonfinite position or an unknown
// body without a change.
{
    const world = await createSystem(module);
    const body = world.addBody({ mass: 1, position: [1, 2, 3] });
    world.setVelocity(body, [0.5, 0, 0]);
    world.setPosition(body, [4, 5, 6]);
    const moved = world.checkpoint();
    for (const [i, v] of [[body, [NaN, 0, 0]], [body, [0, Infinity, 0]], [body, [0, 0]], [body + 1, [0, 0, 0]],
        [4294967295, [0, 0, 0]]]) {
        assert.throws(() => world.setPosition(i, v), RangeError);
        assert.deepEqual(world.checkpoint(), moved);
    }
    const { position, velocity } = world.state(body);
    assert.deepEqual([...position, ...velocity], [4, 5, 6, 0.5, 0, 0]);
}
