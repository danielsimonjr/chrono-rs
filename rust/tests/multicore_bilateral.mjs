// 200 compiled steps of a chain of link constraints with contacts
// (multicore-bilateral.csv) replayed through Wasm, each from the state
// before it (position, rotation, its derivative and velocity) with the
// rows that the links injected into the descriptor.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-bilateral.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 204);

// Declared before any comparison: the native replay agrees bit for bit;
// the bound leaves room for the math functions of the Wasm build.
const TOL = 1e-12;
const BODIES = 4;
const ROW = 16;

const body = (row, i) => {
    const s = row.slice(6 + 14 * i, 6 + 14 * (i + 1));
    return { position: s.slice(0, 3), rotation: s.slice(3, 7), rotationDt: s.slice(7, 11), velocity: s.slice(11, 14) };
};
const bilaterals = row => Array.from({ length: row[5] }, (_, k) => {
    const r = row.slice(6 + 14 * BODIES + ROW * k, 6 + 14 * BODIES + ROW * (k + 1));
    return { bodies: [r[0], r[1]], jacobian: [r.slice(2, 8), r.slice(8, 14)], rhs: r[14] };
});
const multipliers = row => Array.from({ length: row[5] }, (_, k) => row[6 + 14 * BODIES + ROW * k + 15]);

function chain(row, material, floor) {
    const cube = { type: "box", size: [.15, .04, .04], material };
    return [
        { fixed: true, ...body(row, 0), shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: floor }] },
        { mass: 1, inertia: [.001, .008, .008], ...body(row, 1), shapes: [cube] },
        { mass: .8, inertia: [.0008, .0064, .0062], products: [.0001, 0, -.0002], ...body(row, 2), shapes: [cube] },
        { mass: .5, inertia: [.0013, .0013, .0013], ...body(row, 3), shapes: [{ type: "sphere", size: [.08], material }] },
    ];
}

async function system(scene, row) {
    if (scene === 3) {
        const mat = { friction: .4, young: 1e7 };
        return createMulticoreSmcSystem(module, {
            bilateralIterations: 50, bodies: chain(row, mat, { young: 1e7 }),
        });
    }
    const options = [
        { mode: "sliding", iterations: { normal: 10, sliding: 30 }, bilateralIterations: 100 },
        { mode: "spinning", iterations: { normal: 5, sliding: 10, spinning: 10 }, bilateralIterations: 0, solver: "bb" },
        { mode: "sliding", iterations: { normal: 0, sliding: 20 }, bilateralIterations: 20, solver: "gauss-seidel", fullInertia: false },
    ][scene];
    const mat = scene === 1 ? { friction: .4, rolling: .01, spinning: .005 } : { friction: .4 };
    return createMulticoreSystem(module, { envelope: .005, ...options, bodies: chain(row, mat, { friction: .5 }) });
}

let worst = 0;
for (let scene = 0; scene < 4; ++scene) {
    for (let k = 1; k <= 50; ++k) {
        const [before, row] = [rows[51 * scene + k - 1], rows[51 * scene + k]];
        const what = `scene ${scene} step ${k}`;
        const sys = await system(scene, before);
        sys.setBilaterals(bilaterals(row));
        const out = sys.step(scene === 3 ? 5e-4 : .005);
        assert.deepEqual([out.contacts, out.iterations], [row[2], row[3]], what);
        assert.ok(Math.abs(out.residual - row[4]) <= TOL * Math.abs(row[4]), `${what}: ${out.residual} vs ${row[4]}`);
        const state = out.bodies.flatMap((b, i) => {
            // The step reports the angular velocity; the derivative is
            // compared through the rotation of the next step's start.
            return [...b.position, ...b.rotation, ...b.velocity];
        });
        const expected = Array.from({ length: BODIES }, (_, i) => {
            const s = body(row, i);
            return [...s.position, ...s.rotation, ...s.velocity];
        }).flat();
        const lambda = sys.bilateralImpulses();
        [...state.map((v, j) => [v, expected[j]]), ...lambda.map((v, j) => [v, multipliers(row)[j]])].forEach(([a, b], j) => {
            const e = Math.abs(a - b);
            worst = Math.max(worst, e);
            assert.ok(e < TOL, `${what} value ${j}: ${a} vs ${b}`);
        });
        assert.equal(lambda.length, 11);
    }
}

// Invalid rows are refused and leave the rows unchanged.
const sys = await system(0, rows[0]);
const good = bilaterals(rows[1]);
assert.throws(() => sys.setBilaterals([{ ...good[0], bodies: [1, 1] }]));
assert.throws(() => sys.setBilaterals([{ ...good[0], bodies: [1, 9] }]));
assert.throws(() => sys.setBilaterals([{ ...good[0], rhs: NaN }]));
assert.throws(() => sys.setBilaterals(Array(16385).fill(good[0])));
assert.deepEqual(sys.bilateralImpulses(), []);
sys.setBilaterals(good);
assert.equal(sys.step(.005).iterations, rows[1][3]);

// The largest row count of one step: 16384 independent rows between
// neighbors of 4096 bodies (one velocity component each), and one row more
// is refused.
async function many(count) {
    const bodies = Array.from({ length: 4096 }, (_, i) => ({ position: [i, 0, 10], collide: false }));
    const s = await createMulticoreSystem(module, { bodies, iterations: { sliding: 0 }, bilateralIterations: 2 });
    const list = Array.from({ length: count }, (_, k) => {
        const [axis, i] = [Math.floor(k / 4095), k % 4095];
        const [a, b] = [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]];
        [a[axis], b[axis]] = [1, -1];
        return { bodies: [i, i + 1], jacobian: [a, b], rhs: .001 };
    });
    return [s, list];
}
const [big, list] = await many(16384);
big.setBilaterals(list);
assert.equal(big.step(.005).iterations, 2);
const mib = big.memory() / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
const [, over] = await many(16385);
assert.throws(() => big.setBilaterals(over));
console.log(`multicore bilateral: 200 steps, largest error ${worst}; 16384 rows in ${mib} MiB`);
