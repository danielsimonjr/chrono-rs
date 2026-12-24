// 50 compiled ChSystemMulticoreNSC steps with cache_step_length,
// use_power_iteration, update_rhs and compute_N (multicore-settings.csv)
// replayed continuously through Wasm, with the step lengths and lambda_max
// that the measures keep. Initial poses come from row 0 of each scene, so
// that no trigonometry of the JavaScript engine enters.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-settings.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 9 * 51);

// Declared before any comparison: the native replay agrees bit for bit;
// the bound leaves room for sin and cos of the rotation increment. Values
// are compared relative to their size, absolute below 1.
const TOL = 1e-12;
const STEP = 0.005;

const material = (friction, compliance = 0, rolling = 0, spinning = 0) => ({
    friction, compliance, complianceT: compliance, rolling, spinning,
    complianceRolling: compliance, complianceSpinning: compliance,
});
const pose = (row, i) => ({
    position: row.slice(10 + 13 * i, 13 + 13 * i), rotation: row.slice(13 + 13 * i, 17 + 13 * i),
    velocity: row.slice(17 + 13 * i, 20 + 13 * i),
});

// The bodies of the stack, the slope and the four spheres.
function bodies(index) {
    const row = rows[51 * index];
    if ([0, 1, 6].includes(index)) {
        const ground = { fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: material(.6) }] };
        const cubes = [0, 1, 2].map(k => ({
            mass: 1 + .2 * k, inertia: [.0067, .0067, .0067], ...pose(row, 1 + k),
            shapes: [{ type: "box", size: [.1, .1, .1], material: material(.5) }],
        }));
        const balls = [0, 1].map(k => ({
            mass: .5, inertia: [.002, .002, .002], ...pose(row, 4 + k),
            shapes: [{ type: "sphere", size: [.1], material: material(.3, 1e-5) }],
        }));
        return [ground, ...cubes, ...balls];
    }
    if ([2, 3, 8].includes(index)) {
        const tilt = pose(row, 1).rotation;
        const ballMat = material(.7, 0, .02, .01);
        const ground = {
            fixed: true,
            shapes: [{ type: "box", size: [2, 1, .1], position: [0, 0, -.1], rotation: tilt, material: material(.4, 0, .03, .02) }],
        };
        return [ground,
            { mass: .8, inertia: [.0032, .0032, .0032], ...pose(row, 1), shapes: [{ type: "sphere", size: [.1], material: ballMat }] },
            {
                mass: 1.5, inertia: [.004, .005, .006], products: [.0004, -.0002, .0003], ...pose(row, 2), angularVelocity: [0, 0, 1.2],
                shapes: [{ type: "box", size: [.08, .06, .08], material: material(.25, 2e-6) }],
            },
            {
                mass: .3, inertia: [.00048, .00048, .00048], ...pose(row, 3), angularVelocity: [0, 2, 0],
                shapes: [{ type: "sphere", size: [.06], material: ballMat }],
            }];
    }
    const ground = { fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: material(.5) }] };
    return [ground, ...[0, 1, 2, 3].map(k => ({
        mass: .5 + .1 * k, inertia: [.002, .002, .002], ...pose(row, 1 + k), angularVelocity: [2 * k, -1, .5 * k],
        shapes: [{ type: "sphere", size: [.1], material: material(.3, 1e-5) }],
    }))];
}

function scene(index, extra = {}) {
    const solver = { 3: "bb", 4: "bb", 6: "spgqp", 7: "spgqp", 8: "gauss-seidel" }[index];
    let options;
    if ([0, 1, 6].includes(index)) {
        options = {
            mode: "sliding", iterations: { normal: 10, sliding: 40 }, cacheStepLength: index !== 1, updateRhs: index === 1,
        };
    } else if ([2, 3, 8].includes(index)) {
        options = {
            mode: "spinning", iterations: { normal: 15, sliding: 25, spinning: 25 }, alpha: 0, recoverySpeed: .3,
            computeN: index !== 3, cacheStepLength: index === 3,
        };
    } else {
        options = { mode: "sliding", iterations: { normal: 10, sliding: 30 }, powerIteration: { iterations: 20, tolerance: 1e-6 } };
    }
    return createMulticoreSystem(module, {
        envelope: .005, bilateralIterations: 0, solver, bodies: bodies(index), ...options, ...extra,
    });
}

const measures = sys => {
    const { stepLengths: { normal, sliding, spinning, bilateral }, lambdaMax } = sys.measures();
    return [normal, sliding, spinning, bilateral, lambdaMax];
};
const state = out => out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);

let worst = 0;
for (let index = 0; index < 9; ++index) {
    const sys = await scene(index);
    assert.deepEqual(measures(sys), rows[51 * index].slice(5, 10));
    for (let k = 1; k <= 50; ++k) {
        const row = rows[51 * index + k];
        const out = sys.step(STEP);
        assert.deepEqual([out.contacts, out.iterations], row.slice(2, 4), `scene ${index} step ${k}`);
        const values = [out.residual, ...measures(sys), ...state(out)];
        assert.equal(values.length, row.length - 4);
        values.forEach((v, j) => {
            const e = Math.abs(v - row[4 + j]) / Math.max(1, Math.abs(row[4 + j]));
            worst = Math.max(worst, e);
            assert.ok(e < TOL, `scene ${index} step ${k} value ${j}: ${v} vs ${row[4 + j]}`);
        });
    }
}

// Each flag changes the result of its scene.
async function last(index, extra) {
    const sys = await scene(index, extra);
    let out;
    for (let k = 0; k < 50; ++k) out = sys.step(STEP);
    return state(out);
}
assert.notDeepEqual(await last(0, { cacheStepLength: false }), rows[50].slice(10));
assert.notDeepEqual(await last(1, { updateRhs: false }), rows[101].slice(10));
assert.notDeepEqual(await last(2, { computeN: false }), rows[152].slice(10));
assert.notDeepEqual(await last(5, { powerIteration: false }), rows[305].slice(10));

// The compiled UpdateR dereferences a null pointer: refused, unchanged.
const quirk = await scene(1, { compiledQuirks: true });
const before = quirk.measures();
assert.throws(() => quirk.step(STEP));
assert.deepEqual(quirk.measures(), before);

// Invalid power settings are refused at configuration.
await assert.rejects(scene(5, { powerIteration: { iterations: 10001 } }));
await assert.rejects(scene(5, { powerIteration: { iterations: -1 } }));
await assert.rejects(scene(5, { powerIteration: { tolerance: NaN } }));
await assert.rejects(scene(5, { powerIteration: { iterations: 1.5 } }));
console.log(`multicore settings: 450 steps, largest error ${worst}`);
