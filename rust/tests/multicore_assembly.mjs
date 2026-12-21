// Actual ChSystemMulticoreNSC trajectories from multicore-assembly.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSliding } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-assembly.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 192);
const dt = 1 / 256;
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const add = (a, b, k = 1) => a.map((v, i) => v + k * b[i]);
const distance = (a, b) => Math.max(...a.map((x, j) => Math.abs(x - b[j])));
function options(scene) {
    const bodies = [
        { center: [0, 0, 0], half: [1.25, 1, .125], orientation: [1, 0, 0, 0] },
        { center: [.125, -.125, .4375], half: [.5, .375, .25], velocity: [-.25, .125, -1.25] },
    ];
    const [a, b] = bodies;
    if (scene === 0) {
        a.half = b.half = [.5, .5, .125];
        b.center = [0, 0, .265625];
        b.orientation = [8, 0, 0, 1];
    } else if (scene === 1) {
        b.orientation = [32, 0, 1, 0];
        b.angularVelocity = [0, .5, 0];
    } else if (scene === 2) {
        a.angularVelocity = [.125, -.25, .5];
        b.orientation = [64, 1, -1, 1];
        b.angularVelocity = [.25, -.5, .625];
        b.center[2] = .40625;
        bodies.push({
            center: [-.25, .25, -.40625], half: [.375, .5, .25], velocity: [.125, 0, 1.25],
            orientation: [32, 0, -1, 1], angularVelocity: [.375, .25, 0],
        });
    } else {
        a.half = [.875, .125, .125];
        a.orientation = [16, 3, 0, 0];
        a.angularVelocity = [-.125, 0, -.25];
        b.center = [.125, -.0625, .375];
        b.half = [.125, .875, .125];
        b.orientation = [16, 0, -3, 1];
        b.angularVelocity = [.25, -.125, .5];
    }
    const dynamicBoxes = bodies.map((body, i) => ({
        ...body, orientation: body.orientation.map(x => x / Math.hypot(...body.orientation)),
        mass: 3 - .5 * i, inertia: [1.25 + .125 * i, 1.5, 1.875], inertiaXY: [.09375, -.125, .0625],
    }));
    const resistance = scene === 2 ? { rolling: 1 / 32, spinning: 1 / 64, iterations: 12 } : undefined;
    const spheres = scene === 2 ? [{
        position: [.125, -.125, .9375], velocity: [0, .125, -1.875],
        radius: .25, mass: 1, angularVelocity: [.5, 1, .75],
    }] : undefined;
    return { dynamicBoxes, spheres, friction: .45, gravity: [0, 0, -10], normalIterations: 4, iterations: 8, resistance };
}

for (let id = 0; id < 4; ++id) {
    const config = options(id);
    const sim = await createMulticoreSliding(wasm, config);
    const split = await createMulticoreSliding(wasm, { ...config, partitions: 8 });
    let count = 0;
    for (let step = 1; step <= 48; ++step) {
        const row = rows[id * 48 + step - 1];
        const before = sim.state();
        const result = sim.step(dt);
        assert.deepEqual(result, split.step(dt));
        assert.ok(Number.isFinite(result.residual));
        const { boxes, spheres, boxContacts, contacts } = result;
        const centers = [...before.boxes.map(b => b.center), ...before.spheres.map(b => b.position)];
        const loads = centers.map(() => [[0, 0, 0], [0, 0, 0]]);
        const first = 3 + 19 * boxes.length + 15 * spheres.length;
        const pairs = [...boxContacts];
        for (const hit of contacts) {
            const ball = boxes.length + hit.sphere;
            const point = add(centers[ball], hit.normal, -.25);
            pairs.push({
                ...hit, boxes: [hit.partner.box, ball], points: [add(point, hit.normal, -hit.gap), point],
            });
        }
        assert.equal(row.length, first + 18 * pairs.length);
        assert.deepEqual(row.slice(0, 3), [id, step, pairs.length]);
        count += pairs.length;
        const compare = (values, offset, key) => {
            const error = distance(values, row.slice(offset, offset + values.length));
            const bound = { normal: 5e-5, witness: 1e-10, force: 1e-6, torque: 1e-6 }[key] ?? 1e-9;
            assert.ok(error < bound, `scene ${id} step ${step} ${key} error ${error}`);
            // At gaps as small as 5e-11 m PRIMS normalizes the world
            // witness difference. Also bound the displacement error.
            if (key === "normal") assert.ok(error * Math.abs(row[offset - 7]) < 2e-14);
        };
        // Chrono's bin traversal can differ. Match by pair and witness,
        // keeping a separate reference row for each manifold point.
        const remaining = pairs.map((_, i) => first + i * 18);
        for (const { boxes: [a, b], normal, gap, points, impulse, angularImpulse, normalImpulse } of pairs) {
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-13);
            assert.ok(Math.abs(normal.reduce((s, x, i) => s + x * impulse[i], -normalImpulse)) < 1e-13);
            const error = k => row[k] === a && row[k + 1] === b ?
                distance(points[0], row.slice(k + 3, k + 6)) : Infinity;
            const k = remaining.reduce((best, cur) => error(cur) < error(best) ? cur : best);
            assert.ok(Number.isFinite(error(k)));
            remaining.splice(remaining.indexOf(k), 1);
            compare([gap, ...points.flat()], k + 2, "witness");
            compare(normal, k + 9, "normal");
            compare(impulse, k + 12, "impulse");
            compare(angularImpulse, k + 15, "couple");
            for (const [side, i] of [a, b].entries()) {
                const arm = add(points[side], centers[i], -1);
                const moment = add(cross(arm, impulse), angularImpulse);
                const scale = (side ? 1 : -1) / dt;
                loads[i][0] = add(loads[i][0], impulse, scale);
                loads[i][1] = add(loads[i][1], moment, scale);
            }
        }
        for (const [i, body] of [...boxes, ...spheres].entries()) {
            const k = 3 + i * 19;
            compare(loads[i][0], k, "force");
            compare(loads[i][1], k + 3, "torque");
            compare(body.center ?? body.position, k + 6, "position");
            if (body.orientation) compare(body.orientation, k + 9, "rotation");
            const speed = k + (body.orientation ? 13 : 9);
            compare(body.velocity, speed, "velocity");
            compare(body.angularVelocity, speed + 3, "spin");
        }
    }
    assert.equal(count, [384, 108, 261, 42][id]);
}

const config = options(2);
const body = config.dynamicBoxes[0];
for (const change of [
    { dynamicBox: body }, { boxes: [body] }, { dynamicBoxes: [] },
    { dynamicBoxes: Array(65).fill(body) }, { dynamicBoxes: [body, null] },
]) {
    await assert.rejects(createMulticoreSliding(wasm, { ...config, ...change }), RangeError);
}
config.dynamicBoxes[2].inertiaXY = [1, -1, 1];
const bad = await createMulticoreSliding(wasm, config);
const before = bad.state();
assert.throws(() => bad.step(dt), RangeError);
assert.deepEqual(bad.state(), before);

// At exact tangency, the difference between edge witnesses consists
// only of roundoff. Avoid a spurious horizontal normal or division by zero.
const tangent = options(0);
tangent.dynamicBoxes[1].center[2] = .25;
const flat = await createMulticoreSliding(wasm, tangent);
const { boxContacts } = flat.step(dt);
assert.equal(boxContacts.length, 8);
for (const { gap, normal, points } of boxContacts) {
    assert.equal(Math.abs(gap), 0);
    assert.equal(distance(normal, [0, 0, 1]), 0);
    assert.ok(distance(points[0], points[1]) < 1e-15);
}
const strict = await createMulticoreSliding(wasm, { ...tangent, envelope: 0 });
assert.equal(strict.step(dt).boxContacts.length, 0);
