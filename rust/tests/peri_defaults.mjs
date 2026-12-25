// Replay of peri-defaults.csv (src/tests/rust/peri-defaults.sh): constructor values and scalar functions of the
// Chrono::Peridynamics classes, and the limits of the linear elastic material.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamics, createPeridynamicsComposite, createPeridynamicsMaterials } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-defaults.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 68);
const TOLERANCE = 1e-11;  // relative, as in peri_defaults.rs
let worst = 0;
const near = (x, y) => {
    const error = Math.abs(x - y) / Math.max(Math.abs(y), 1);
    worst = Math.max(worst, error);
    assert.ok(error <= TOLERANCE, `${x} for ${y}`);
};
const { defaults: d, moduli, volumeCorrection, influence } = await createPeridynamicsMaterials(wasm);
for (const [kind, ...r] of table) {
    const checks = [
        () => {
            const n = d.node;
            const flags = [n.requiringBonds, n.boundary, n.fluid, n.colliding].reduce((s, x, k) => s + (x << k), 0);
            assert.deepEqual([n.volume, n.horizon, n.collisionRadius, n.volumeSize, n.mass, flags], r.slice(0, 6));
        },
        () => {
            near(d.brittle.bulk, r[0]);
            assert.deepEqual([d.brittle.damping, d.brittle.maxStretch], r.slice(1, 3));
        },
        () => {
            near(d.implicit.bulk, r[0]);
            assert.deepEqual([d.implicit.damping, d.implicit.maxStretch, d.implicit.breakStretch], r.slice(1, 4));
        },
        () => {
            const { bulk, shear, bulkDamping, maxStretch } = d.linearElastic;
            assert.deepEqual([bulk, shear, bulkDamping, maxStretch], r.slice(0, 4));
        },
        () => assert.deepEqual([d.liquid.viscosity, d.liquid.pressureStiffness, d.liquid.density], r.slice(0, 3)),
        () => assert.deepEqual(d.springs, { stiffness: r[0], damping: r[1] }),
        () => assert.deepEqual(d.breakableSprings, { stiffness: r[0], damping: r[1], maxStretch: r[2] }),
        () => {
            const law = moduli({ bulk: r[1] });
            near(law.young, r[0]);
            near(moduli({ young: r[0], poisson: 0.25 }).bulk, r[2]);
            assert.equal(law.poisson, 0.25);
        },
        () => {
            const law = moduli({ young: r[0], poisson: r[1] });
            near(law.bulk, r[2]);
            near(law.shear, r[3]);
            const back = moduli({ bulk: r[2], shear: r[3] });
            near(back.young, r[0]);
            near(back.poisson, r[1]);
        },
        () => {
            const law = moduli({ young: r[0], shear: r[1] });
            near(law.bulk, r[2]);
            near(law.shear, r[3]);
        },
        () => assert.deepEqual([volumeCorrection(r[0], r[1], r[2]), r[3]], [r[3], r[4]]),
        () => assert.equal(influence(r[0], r[1]), r[2]),
        // IsRequiringCollision() follows from the flags of nodeAttributes(): see peri_visuals.mjs.
        () => assert.equal(r[1], Number((r[0] & 7) !== 0)),
    ];
    checks[kind]();
}
for (const bad of [{}, undefined, { young: 1 }, { shear: 1 }, { young: 1, bulk: 1 }, { bulk: 0 }, { bulk: NaN },
    { young: 1, poisson: 0.5 }, { young: 1, poisson: -1 }, { bulk: 1, shear: -1 }, { young: 3, shear: 1 }]) {
    assert.throws(() => moduli(bad));
}
for (const bad of [[-1, 1, 1], [0, 0, 1], [0, 1, 0], [NaN, 1, 1]]) assert.throws(() => volumeCorrection(...bad));
for (const bad of [[0, 1], [1, 0], [-1, 1], [1, NaN]]) assert.throws(() => influence(...bad));

// The same stiffness by either modulus gives the same network.
const node = (x, v = 0) => ({ position: [x, 0, 0], velocity: [v, 0, 0], volume: 1 });
const stretched = async options => {
    const sim = await createPeridynamics(wasm, { nodes: [node(0), node(1, 1)], density: 1, horizon: 2, ...options });
    sim.step(0.01);
    return sim.state();
};
const same = async (a, b) => {
    const [x, y] = [await stretched(a), await stretched(b)];
    assert.ok(x.nodes[0].force[0] > 0);
    near(x.nodes[0].force[0], y.nodes[0].force[0]);
};
await same({ young: 150 }, { bulk: 100 });
await same({ young: 150, implicit: {} }, { bulk: 100, implicit: {} });
await same({ young: 225, linearElastic: { poisson: 0.125 } }, { linearElastic: { bulk: 100, shear: 100 } });
await same({ young: 225, linearElastic: { poisson: 0.125 } }, { young: 225, linearElastic: { shear: 100 } });
const parts = part => ({ nodes: [node(0), node(1, 1)].map(n => ({ ...n, mass: 1 })), horizon: 2,
    parts: [{ nodes: [0, 1], ...part }] });
const one = async part => {
    const sim = await createPeridynamicsComposite(wasm, parts(part));
    sim.step(0.01);
    return sim.state().nodes[0].force[0];
};
near(await one({ bulk: 100 }), await one({ young: 150 }));
// A part damps as ChMatterPeriBB does unless it says otherwise.
near(await one({ young: 150 }), await one({ young: 150, damping: d.brittle.damping }));
assert.notEqual(await one({ young: 150 }), await one({ young: 150, damping: 0 }));
near(await one({ linearElastic: { bulk: 100, shear: 100 } }), await one({ linearElastic: { young: 225, poisson: 0.125 } }));
near(await one({ linearElastic: { young: 225, shear: 100 } }), await one({ linearElastic: { young: 225, poisson: 0.125 } }));
for (const part of [{ bulk: 1, young: 1 }, { bulk: -1 }, { implicit: { bulk: 1, young: 1 } },
    { linearElastic: { bulk: 100 } }, { linearElastic: { bulk: 100, shear: 100, maxStretch: -1 } },
    { linearElastic: { bulk: 100, shear: 100, bulkDamping: NaN } },
    { linearElastic: { bulk: 100, shear: 100, bulkDamping: 1, compiledQuirks: 1 } }]) {
    await assert.rejects(createPeridynamicsComposite(wasm, parts(part)));
}
for (const bad of [{ young: 1, bulk: 1 }, { bulk: 1, linearElastic: { shear: 1 } }, { linearElastic: { bulk: 1 } },
    { bulk: 1, springs: {} }]) await assert.rejects(stretched(bad));

// Damping and breaking of linear elastic bonds: 900 N/m6 times the stretch, plus 9 r / (pi h^4) times the speed.
for (const composite of [false, true]) {
    const run = async (limits, steps) => {
        const linearElastic = { bulk: 100, shear: 100, ...limits };
        const sim = composite ? await createPeridynamicsComposite(wasm, parts({ linearElastic }))
            : await createPeridynamics(wasm, { nodes: [node(0), node(1, 1)], density: 1, horizon: 2, linearElastic });
        for (let i = 0; i < steps; i++) sim.step(0.01);
        return sim;
    };
    const damped = (await run({ bulkDamping: 7 }, 1)).state();
    const [a, b] = damped.nodes;
    near(a.force[0], 900 * (b.position[0] - a.position[0] - 1) +
        9 * 7 / (Math.PI * 16) * (b.velocity[0] - a.velocity[0]));
    const free = (await run({}, 1)).state();
    assert.notDeepEqual(damped, free);
    assert.deepEqual((await run({ bulkDamping: 7, compiledQuirks: true }, 1)).state(), free);
    // The pair stretches by about 0.01 per step: over the limit after two.
    const broken = await run({ maxStretch: 0.015 }, 3);
    assert.equal(broken.state().bonds[0].broken, true);
    assert.deepEqual(broken.state().nodes.map(n => [n.boundary, ...n.force]), [[true, 0, 0, 0], [true, 0, 0, 0]]);
    assert.equal(broken.damage().broken, 1);
    assert.equal((await run({ maxStretch: 0.015, compiledQuirks: true }, 3)).damage().broken, 0);
}

// The raw exports reject what the wrappers never send, and keep the network.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_moduli(4, 1, 1), -1);
assert.equal(raw.peri_linear_limits(0, 0, 1, 0), -1);
const offset = raw.mesh_values(16) >>> 0;
new Float64Array(raw.memory.buffer, offset, 16)
    .set([0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 1, 0]);
assert.equal(raw.peri_new_linear(225, 1, 2, 0.125, 0, 0, 0), 1);
for (const bad of [[1, 0, 1, 0], [0, -1, 1, 0], [0, 0, NaN, 0], [0, 0, 1, 2]]) {
    assert.equal(raw.peri_linear_limits(...bad), -1);
}
assert.equal(raw.peri_linear_limits(0, 0, 1, 0), 0);
console.log(`peri_defaults: ok, largest relative error ${worst.toExponential(2)}`);
