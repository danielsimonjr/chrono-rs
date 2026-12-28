// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, parseObj, parseStl, resumeDem, demRestitutionBeta } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const zero = [0, 0, 0], identity = [1, 0, 0, 0], dt = 0.01;
const box = { radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: zero,
    min: [-10, -10, -10], max: [10, 10, 10], particles: [{ position: [1, 1, 0.75], fixed: true }] };
const empty = await createDem(module, box);
assert.equal(empty.meshCount, 0);
assert.throws(() => empty.mesh(0), RangeError);
assert.deepEqual((await createDem(module, { ...box, meshes: [] })).checkpoint(), empty.checkpoint());

const asset = await parseObj(module, "v 0 0 0\nv 4 0 0\nv 0 4 0\nf 1 2 3\n");
const mesh = { positions: [...asset.positions], indices: [...asset.indices], mass: 6 };
const plate = await createDem(module, { ...box, meshes: [{ ...asset, mass: 6 }] });
asset.positions.fill(0);
asset.indices.fill(0);
assert.equal(plate.meshCount, 1);
const initial = plate.mesh(0);
await plate.step(dt);
assert.deepEqual(initial, { vertexCount: 3, triangleCount: 1, mass: 6,
    position: zero, rotation: identity, velocity: zero, angularVelocity: zero, force: zero, torque: zero });
assert.deepEqual(plate.mesh(0).force, [0, 0, -25]);
assert.deepEqual(plate.mesh(0).torque, [-25, 25, 0]);
assert.deepEqual(plate.wallForces(), new Float64Array(18));

// Turn the plate over, translating its origin so that the grain is 0.75 m
// along the new -Z normal. Changing motion preserves the last reaction.
const flipped = { position: [0, 2, 1.5], rotation: new Float64Array([0, 2, 0, 0]),
    velocity: [0, 0, -0.5], angularVelocity: zero };
plate.setMeshMotion(0, flipped);
assert.deepEqual(plate.mesh(0).force, [0, 0, -25]);
assert.deepEqual(plate.mesh(0).rotation, [0, 1, 0, 0]);
await plate.step(dt, 4);
// The prescribed rate adds 0.5 * 4 * 1.5 * 0.5 N through reduced-mass damping.
assert.deepEqual(plate.mesh(0).position, flipped.position);
assert.deepEqual(plate.mesh(0).force, [0, 0, 26.5]);
assert.deepEqual(plate.mesh(0).torque, [-26.5, -26.5, 0]);
const material = await createDem(module, { ...box, stiffness: undefined, damping: undefined,
    material: { young: 300, poisson: 0, restitution: Math.exp(-Math.PI) },
    meshes: [{ ...mesh, ...flipped }] });
await material.step(dt);
// beta = -1/sqrt(2) for restitution exp(-pi) in double; the float lines of the
// C++ give demRestitutionBeta, which scales the damping.
const betaScale = -Math.SQRT2 * await demRestitutionBeta(module, Math.exp(-Math.PI), { boundary: true });
near(material.mesh(0).force[2], 25 + 0.5 * Math.sqrt(2 * (5 / 6) * 1.5 * 150) * betaScale);

// The grain lies on the diagonal of the triangulated quad. The two faces
// stretch one shared shear spring, which remains loaded when the plate stops.
const quad = await parseObj(module, "v 0 0 0\nv 4 0 0\nv 4 4 0\nv 0 4 0\nf 1 2 3 4\n");
const sliding = await createDem(module, { ...box, meshes: [{ ...quad, mass: 6, velocity: [1, 0, 0] }],
    friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" } });
await sliding.step(dt);
assert.deepEqual(sliding.mesh(0).force, [-3, 0, -50]);
sliding.setMeshMotion(0, { position: zero, rotation: identity, velocity: zero, angularVelocity: zero });
await sliding.step(dt);
assert.deepEqual(sliding.mesh(0).force, [-4, 0, -50]);

// Interior contacts use signed height and winding. The nearest point for
// the edge case is [1, 0, 0], giving a radial normal [0, -0.6, 0.8].
for (const [position, expected] of [
    [[1, 1, -0.25], [0, 0, -250 * Math.sqrt(1.25)]],
    [[1, 1, -1], zero],
    [[1, -0.45, 0.6], [0, 15, -20]],
]) {
    const sim = await createDem(module, { ...box, meshes: [mesh], particles: [{ position }] });
    await sim.step(dt);
    sim.mesh(0).force.forEach((v, i) => near(v, expected[i]));
}

const stl = await parseStl(module, `solid plate
facet normal 0 0 1
  outer loop
    vertex 0 0 0
    vertex 4 0 0
    vertex 0 4 0
  endloop
endfacet
endsolid plate
`);
const motion = { position: [1, -2, 0], rotation: [2, 0, 0, 0], velocity: [0, 0, 0.5], angularVelocity: [0, 0, 2] };
const rotor = await createDem(module, { ...box, integrator: "chung", particles: [{ position: [2, -1, 0.75] }],
    meshes: [{ ...stl, mass: 6, ...motion }, { ...mesh, position: [0, 0, 5] }],
    friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" } });
await rotor.step(dt);
const first = rotor.mesh(0);
assert.deepEqual(first.force, [2, -2, -26.5]);
assert.deepEqual(first.torque, [-26.5, 26.5, -4]);
assert.deepEqual(first.rotation, identity);
assert.deepEqual(rotor.mesh(1).force, zero);
const saved = rotor.checkpoint();
const probe = await resumeDem(module, saved);
await probe.step(1e130);
await assert.rejects(rotor.step(1e130, 2), RangeError);
assert.deepEqual(rotor.checkpoint(), saved);
await assert.rejects(resumeDem(module, saved.slice(0, -1)), RangeError);
const replay = await resumeDem(module, saved);
assert.equal(replay.meshCount, 2);
assert.deepEqual(replay.mesh(0), first);
await replay.step(dt, 4);
for (let i = 0; i < 4; i++) await rotor.step(dt);
assert.deepEqual(replay.checkpoint(), rotor.checkpoint());
assert.deepEqual(replay.mesh(0).position, motion.position);
assert.deepEqual(replay.mesh(0).rotation, identity);

const before = rotor.checkpoint();
for (const id of [-1, 0.5, 2, 2 ** 32, undefined]) {
    assert.throws(() => rotor.mesh(id), RangeError);
    assert.throws(() => rotor.setMeshMotion(id, flipped), RangeError);
}
for (const invalid of [null, [], {}, ...Object.keys(motion).map(k => ({ ...motion, [k]: undefined }))]) {
    assert.throws(() => rotor.setMeshMotion(0, invalid), RangeError);
}
for (const invalid of [{ position: [0, NaN, 0] }, { rotation: [0, 0, 0, 0] },
    { rotation: [Number.MIN_VALUE, 0, 0, 0] }, { rotation: [Number.MAX_VALUE, 0, Number.MAX_VALUE, 0] },
    { velocity: null }, { angularVelocity: [0, 0, Infinity] }, { angularVelocity: [0, 0] }]) {
    assert.throws(() => rotor.setMeshMotion(0, { ...flipped, ...invalid }), RangeError);
    await assert.rejects(createDem(module, { ...box, meshes: [{ ...mesh, ...invalid }] }), RangeError);
}
assert.deepEqual(rotor.checkpoint(), before);
rotor.dispose();
assert.throws(() => rotor.setMeshMotion(0, flipped), RangeError);

// Geometry budgets are cumulative, and the 64-boundary cap includes every shape.
const large = { mass: 1, positions: new Float64Array(3 * 12285), indices: new Uint32Array(12285) };
for (let i = 0; i < 4095; ++i) large.positions.set(mesh.positions, i * 9);
large.indices.forEach((_, i) => large.indices[i] = i);
const full = await createDem(module, { ...box, meshes: [large, mesh] });
assert.equal(full.mesh(0).triangleCount, 4095);
assert.equal(full.mesh(0).vertexCount, 12285);
await assert.rejects(createDem(module, { ...box, meshes: [large, { ...mesh, indices: [0, 1, 2, 2, 1, 0] }] }), RangeError);
await assert.rejects(createDem(module, { ...box, meshes: [large, { ...mesh, positions: [...mesh.positions, ...zero] }] }), RangeError);
const mixed = { ...box, planes: Array(60).fill({ position: zero, normal: [0, 0, 1] }),
    cylinders: [{ center: zero, radius: 4 }], cones: [{ tip: zero, slope: 1, hmin: 0, hmax: 1 }],
    spheres: [{ center: zero, radius: 1, mass: 1 }] };
assert.equal((await createDem(module, { ...mixed, meshes: [mesh] })).meshCount, 1);
await assert.rejects(createDem(module, { ...mixed, meshes: [mesh, mesh] }), RangeError);
for (const meshes of [null, {}, [null], [[]], [{}], Array(1)]) {
    await assert.rejects(createDem(module, { ...box, meshes }), RangeError);
}
for (const invalid of [{ mass: 0 }, { mass: "1" }, { mass: Infinity }, { mass: undefined },
    { positions: null }, { positions: [zero, zero, zero] }, { positions: Array(9).fill(0) },
    { positions: [...mesh.positions, 1] }, { positions: [...mesh.positions, 1, 1, NaN] },
    ...[[], [1, 2], [0, -1, 2], [0, 1.5, 2], [0, "1", 2], [0, 1, 1], [0, 1, 3], [0, 1, 2 ** 32 + 2]]
        .map(indices => ({ indices }))]) {
    await assert.rejects(createDem(module, { ...box, meshes: [{ ...mesh, ...invalid }] }), RangeError);
}

// Exact edge and vertex contacts choose the winding normal. Check the
// grain momentum change and the mesh wrench as well as the witness itself.
for (const sign of [-1, 1]) {
    const indices = sign > 0 ? [0, 1, 2] : [0, 2, 1];
    for (const position of [zero, [4, 0, 0], [0, 4, 0], [1, 0, 0], [2, 2, 0], [0, 1, 0]]) {
        const sim = await createDem(module, {
            ...box, meshes: [{ ...mesh, indices }], particles: [{ position }],
        });
        const hits = sim.meshContacts(0, 0);
        assert.equal(hits.length, 1);
        near(hits[0].overlap, 1);
        const normal = [0, 0, sign];
        hits[0].normal.forEach((v, i) => near(v, normal[i]));
        hits[0].point.forEach((v, i) => near(v, position[i]));
        await sim.step(dt);
        const { force, torque } = sim.mesh(0);
        const armTorque = [-200 * sign * position[1], 200 * sign * position[0], 0];
        torque.forEach((v, i) => near(v, armTorque[i]));
        force.forEach((v, i) => near(v, -200 * normal[i]));
        sim.particle(0).velocity.forEach((v, i) => near(v, normal[i]));
    }
}

// The material and coefficient branches produce float mesh wrenches in C++.
const rows = (await readFile(new URL("dem-mesh-loads.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(rows.length, 44);
let worstLoad = 0;
for (const line of rows) {
    const [law, sign, x, y, z, vz, faces, ...expected] = line.split(",").map(Number);
    const indices = (sign > 0 ? [0, 1, 2, 3, 2, 1] : [0, 2, 1, 3, 1, 2]).slice(0, 3 * faces);
    const model = law === 0 ? { stiffness: undefined, damping: undefined,
        material: { young: 300, poisson: 0, restitution: 0.5 } } : {};
    const sim = await createDem(module, { ...box, ...model,
        meshes: [{ positions: [0, 0, 0, 4, 0, 0, 0, 4, 0, 4, 4, 0], indices, mass: 6 }],
        particles: [{ position: [x, y, z], velocity: [0, 0, vz] }] });
    await sim.step(dt);
    const { force, torque } = sim.mesh(0);
    const grain = sim.particle(0).velocity.map((v, i) => (v - (i === 2 ? vz : 0)) * 2 / dt);
    grain.forEach((v, i) => near(v, -force[i]));
    assert.equal(expected.length, 9);
    [...grain, ...force, ...torque].forEach((v, i) => {
        const e = Math.abs(v - expected[i]) / Math.max(1, Math.abs(expected[i]));
        assert.ok(e < 5e-7, `${line} component ${i}, relative difference ${e}`);
        worstLoad = Math.max(e, worstLoad);
    });
}
console.log("44 triangle loads, maximum relative difference", worstLoad);

// A rounded edge fraction must not introduce a tangential unit normal.
for (const sign of [-1, 1]) {
    const indices = sign > 0 ? [0, 1, 2] : [0, 2, 1];
    for (const dz of [0, 1e-25, -1e-25]) {
        const positions = [0, 0, 0, 22, 0, 0, 0, 4, 0];
        const sim = await createDem(module, { ...box, max: [20, 20, 20], min: [-20, -20, -20],
            meshes: [{ positions, indices, mass: 6 }], particles: [{ position: [15, 0, dz] }] });
        const [hit] = sim.meshContacts(0, 0);
        const normal = [0, 0, dz === 0 ? sign : Math.sign(dz)];
        hit.normal.forEach((v, i) => near(v, normal[i]));
        await sim.step(dt);
        sim.mesh(0).force.forEach((v, i) => near(v, -200 * normal[i]));
    }
}
