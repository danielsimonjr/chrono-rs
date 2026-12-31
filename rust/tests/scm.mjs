// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSoilNode, createSystem } from "../web/chrono.mjs";
// The ray-cast and recorded-node counters are checked by terrain_scm.mjs.
const contactCounts = ({ hits, patches, active }) => ({ hits, patches, active });

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-10, x + " != " + y);
const zeroLoad = { force: [0, 0, 0], torque: [0, 0, 0] };
const zeroStats = { hits: 0, patches: 0, active: 0 };
const inactive = { pressure: 0, shear: 0, elasticSinkage: 0, plasticFlow: 0, body: null };
const world = await createSystem(module);
const plate = world.addBody({ fixed: true, position: [0.025, 0, 0.1], box: [0.6, 0.6, 0.4] });
const shoe = world.addBody({ position: [0.75, 0, 0.02] });
const other = world.addBody({ radius: 0.1, position: [0.5, 0, 0] });
world.setCollisionFilter(plate, 0, 0);
world.setVelocity(shoe, [0.1, 0, 0]);
const vertices = [[-0.1, -0.1, -0.1], [0.1, -0.1, -0.1], [0.1, 0.1, -0.1], [-0.1, 0.1, -0.1]];
const mesh = { vertices: vertices.map(v => new Float64Array(v)),
    triangles: [new Uint32Array([0, 1, 2]), [0, 2, 3]], margin: 0.02 };
const material = { cohesion: 10, frictionDegrees: 22, janosi: 0.02, areaRatio: 0.25 };
const soil = { kPhi: 1000, kC: 50, n: 1, elastic: 12000 };
const config = { origin: [-0.25, -0.25, 0], columns: 5, rows: 3, spacing: 0.25, soil,
    bodies: [plate, { body: shoe, mesh, material }] };

const unconfigured = () => {
    assert.throws(() => world.scmNode(0, 0), RangeError);
    assert.throws(() => world.scmLoad(plate), RangeError);
    assert.throws(() => world.scmStats(), RangeError);
};
unconfigured();
world.setScm(config);
assert.deepEqual(contactCounts(world.scmStats()), zeroStats);
assert.deepEqual(world.scmLoad(shoe), zeroLoad);
const virgin = { level: 0, plasticSinkage: 0, yieldPressure: 0, shearDisplacement: 0, ...inactive };
assert.deepEqual(world.scmNode(1, 2), virgin);
const dt = 0.01;
world.step(dt);

// The fixed plate spans a 3 by 3 patch. A disconnected mesh covers one
// more node. The sphere between them was never selected for soil contact.
assert.deepEqual(contactCounts(world.scmStats()), { hits: 10, patches: 2, active: 10 });
assert.deepEqual(world.scmLoad(other), zeroLoad);
assert.deepEqual(world.scmNode(3, 1), virgin);
const patch = world.scmNode(1, 2);
assert.equal(patch.body, plate);
near(patch.level, -0.1);
const node = await createSoilNode(module, soil);
const stress = node.step(dt, { sinkage: 0.1, patchArea: 0.25, patchPerimeter: 2 });
for (const [field, value] of Object.entries(stress)) near(patch[field], value);
near(patch.pressure, 120);
const reaction = world.scmLoad(plate);
near(reaction.force[2], 9 * 0.25 ** 2 * 120);
near(reaction.torque[1], 0.025 * reaction.force[2]);
assert.deepEqual(world.contactLoad(plate), zeroLoad);

// The shared triangle edge is counted once. The margin moves the hit
// from z = -0.08 to z = -0.10 and the sliding shoe develops traction.
const cell = world.scmNode(4, 1);
assert.equal(cell.body, shoe);
near(cell.level, -0.1);
near(cell.pressure, 100);
near(cell.shearDisplacement, 0.001);
// SCMGpuKernels.cu uses the same blended shear stress for the node and load.
const shear = (cohesion, degrees, janosi) =>
    (cohesion + 100 * Math.tan(degrees * Math.PI / 180)) * -Math.expm1(-0.001 / janosi);
const tread = shear(material.cohesion, material.frictionDegrees, material.janosi);
const traction = (1 - material.areaRatio) * shear(50, 20, 0.01) + material.areaRatio * tread;
near(cell.shear, traction);
const load = world.scmLoad(shoe);
near(load.force[2], 0.25 ** 2 * cell.pressure);
near(load.force[0], -traction * 0.25 ** 2);
near(world.state(shoe).velocity[0], 0.1 + dt * load.force[0]);
near(world.state(shoe).velocity[2], dt * load.force[2]);

// Invalid handles and malformed replacements must preserve the current grid.
const saved = world.checkpoint();
for (const [i, j] of [[-1, 0], [5, 1], [1, 3], [0, 0.5], [2 ** 32, 0]]) {
    assert.throws(() => world.scmNode(i, j), RangeError);
}
for (const id of [-1, 1.5, 3, 2 ** 32]) assert.throws(() => world.scmLoad(id), RangeError);
for (const bad of [
    { columns: 0 }, { rows: 1.5 }, { columns: 2 ** 32 + 1 }, { columns: 1024, rows: 1024 },
    { spacing: -1 }, { origin: [0, 0] }, { origin: [0, NaN, 0] }, { soil: null },
    { soil: { frictionDegrees: 90 } }, { soil: { janosi: 0 } }, { soil: { n: Infinity } },
    { bodies: [] }, { bodies: [plate, plate] }, { bodies: [plate, 3] }, { bodies: [shoe] },
    { bodies: [plate, { body: shoe, mesh: null }] },
]) assert.throws(() => world.setScm({ ...config, ...bad }), RangeError);
const replaceShoe = data => world.setScm({ ...config, bodies: [plate, { body: shoe, mesh, ...data }] });
for (const invalid of [
    { margin: -1 }, { vertices: [[0, 0], ...vertices] }, { vertices: [[0, NaN, 0], ...vertices] },
    { triangles: [] }, { triangles: [[1, 2, 3, 0]] }, { triangles: [[0, 1, 4]] },
    { triangles: [[0, 0.5, 2]] }, { triangles: [[0, 1, 1]] },
]) assert.throws(() => replaceShoe({ mesh: { ...mesh, ...invalid } }), RangeError);
for (const invalid of [{ frictionDegrees: 90 }, { cohesion: -1 }, { janosi: 0 },
    { areaRatio: 1.1 }, { areaRatio: undefined }]) {
    assert.throws(() => replaceShoe({ material: { ...material, ...invalid } }), RangeError);
}
assert.throws(() => world.restore(saved.subarray(0, saved.length - 1)), RangeError);
assert.deepEqual(world.checkpoint(), saved);
assert.deepEqual(world.scmNode(4, 1), cell);
assert.deepEqual(world.scmLoad(shoe), load);

// Failure after the trial terrain update must not advance sinkage or shear.
world.applyForce(shoe, [0, 0, Number.MAX_VALUE]);
const pending = world.checkpoint();
assert.throws(() => world.step(2), RangeError);
assert.deepEqual(world.checkpoint(), pending);
assert.deepEqual(world.scmNode(4, 1), cell);
assert.deepEqual(world.scmLoad(shoe), load);
world.clearLoads(shoe);

// History is persistent. Loads, stresses and patch statistics are diagnostics
// from the last successful step and are cleared on restore.
const replay = await createSystem(module);
replay.restore(saved);
assert.deepEqual(replay.checkpoint(), saved);
assert.deepEqual(replay.scmNode(4, 1), { ...cell, ...inactive });
assert.deepEqual(contactCounts(replay.scmStats()), zeroStats);
assert.deepEqual(replay.scmLoad(shoe), zeroLoad);
for (let i = 0; i < 5; ++i) {
    world.step(dt);
    replay.step(dt);
    assert.deepEqual(replay.scmStats(), world.scmStats());
    assert.deepEqual(replay.scmNode(4, 1), world.scmNode(4, 1));
    assert.deepEqual(replay.scmLoad(shoe), world.scmLoad(shoe));
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}
world.setVelocity(shoe, [0, 0, 50]);
world.step(dt);
const rut = world.scmNode(4, 1);
world.step(dt);
assert.deepEqual(contactCounts(world.scmStats()), { hits: 9, patches: 1, active: 9 });
assert.deepEqual(world.scmNode(4, 1), { ...rut, ...inactive });
assert.deepEqual(world.scmLoad(shoe), zeroLoad);
world.setScm(null);
unconfigured();
world.setScm({ columns: 1, rows: 1, spacing: 0.1, bodies: [{ body: plate }] });
assert.deepEqual(world.scmNode(0, 0), virgin);
world.step(dt);
assert.equal(world.scmNode(0, 0).body, plate);
world.reset();
unconfigured();

// SCM scans upward. At an exact tie keep the first candidate (ascending
// body ID in this backend), then apply that face's margin. The first body
// hits only on its second face, exercising a different GPU lane.
for (const closer of [false, true]) {
    const sim = await createSystem(module);
    const first = sim.addBody({ fixed: true, position: [0, 0, -0.1] });
    const second = sim.addBody({ fixed: true, position: [0, 0, closer ? -0.125 : -0.1] });
    const face = [[-0.5, -0.5, 0], [0.5, -0.5, 0], [0, 0.5, 0]];
    sim.setScm({ columns: 1, rows: 1, spacing: 0.1, soil, bodies: [
        { body: second, mesh: { vertices: face, triangles: [[0, 1, 2]], margin: 0.02 } },
        { body: first, mesh: { vertices: [...face, ...face.map(([x, y, z]) => [x + 2, y, z])],
            triangles: [[3, 4, 5], [0, 1, 2]], margin: 0.01 } },
    ] });
    sim.step(0.01);
    const node = sim.scmNode(0, 0);
    assert.equal(node.body, closer ? second : first);
    near(node.level, closer ? -0.145 : -0.11);
}

// The C++ kernel compares raw heights first and offsets only the winner.
const twoFaces = await readFile(new URL("scm-face-rays.csv", import.meta.url), "utf8");
const cases = [0, 0];
for (const line of twoFaces.trim().split(/\r?\n/)) {
    const [bits, x0, z0, r0, x1, z1, r1, margin, x, slot, expected] = line.split(",").map(Number);
    assert.ok(bits === 32 || bits === 64);
    cases[Number(bits === 64)]++;
    const sim = await createSystem(module);
    const body = sim.addBody({ fixed: true });
    const vertices = [[x0, z0], [x1, z1]].flatMap(([x, z]) =>
        [[x - 0.5, -0.5, z], [x + 0.5, -0.5, z], [x, 0.5, z]]);
    const collider = { vertices, triangles: [[0, 1, 2], [3, 4, 5]], margin };
    const install = faceRadii => sim.setScm({ columns: 1, rows: 1, spacing: 0.1,
        origin: [x, 0, 0], soil, bodies: [{ body, mesh: { ...collider, faceRadii },
            material: bits === 32 ? material : undefined }] });
    install(bits === 32 ? [r0, r1] : new Float64Array([r0, r1]));
    const saved = sim.checkpoint();
    for (const restore of [false, true]) {
        if (restore) {
            sim.restore(saved);
            assert.deepEqual(sim.checkpoint(), saved);
        }
        sim.step(0.01);
        const cell = sim.scmNode(0, 0);
        assert.equal(cell.body, slot === 0 ? body : null);
        assert.ok(Math.abs(cell.level - expected) < (bits === 32 ? 2e-9 : 1e-14), line + " gave " + cell.level);
    }
    const after = sim.checkpoint();
    for (const invalid of [null, [], [0], [0, 0, 0], [-1, 0], [0, Infinity], [NaN, 0]]) {
        assert.throws(() => install(invalid), RangeError);
        assert.deepEqual(sim.checkpoint(), after);
    }
}
assert.deepEqual(cases, [12, 12]);
