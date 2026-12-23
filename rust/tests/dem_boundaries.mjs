// Boundary IDs and switches of ChSystemDem through Wasm: DisableBCbyID,
// EnableBCbyID, track_forces, GetBCReactionForces, SetBCOffsetFunction,
// SetBCPlaneRotation, SetBCSpherePosition, SetBCSphereVelocity, SetBDFixed,
// SetBDCenter and setBDWallsMotionFunction. The same closed-form values as
// rust/tests/dem_boundaries.rs, tolerance 1e-11.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const nearAll = (a, b) => { assert.equal(a.length, b.length); a.forEach((x, i) => near(x, b[i])); };
const base = { radius: 1, mass: 2, stiffness: 200, damping: 0, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10] };
const floor = { position: [0, 0, 0], normal: [0, 0, 1] };
const ball = { center: [5, 5, 5], radius: 1, mass: 4 };

// IDs: six reserved walls, then the boundaries in the order of creation.
{
    const sim = await createDem(module, { ...base, particles: [{ position: [0, 0, 0.75] }],
        planes: [floor], cylinders: [{ center: [0, 0, 0], radius: 8 }], spheres: [ball] });
    assert.equal(sim.boundaryIdCount, 9);
    assert.deepEqual(sim.boundaryKind(0), { kind: "wall", index: 0 });
    assert.deepEqual(sim.boundaryKind(6), { kind: "plane", index: 0 });
    assert.deepEqual(sim.boundaryKind(7), { kind: "cylinder", index: 0 });
    assert.deepEqual(sim.boundaryKind(8), { kind: "sphere", index: 0 });
    assert.equal(sim.boundaryId("sphere", 0), 8);
    assert.equal(sim.boundaryId("wall", 5), 5);
    assert.throws(() => sim.boundaryId("plane", 1));
    assert.throws(() => sim.boundaryKind(9), RangeError);
    const before = sim.checkpoint();
    for (const id of [0, 5, 9]) {
        assert.equal(sim.disableBoundary(id), false);
        assert.equal(sim.enableBoundary(id), false);
        assert.equal(sim.setBoundaryForceTracking(id, false), false);
        assert.equal(sim.setBoundaryOffset(id, []), false);
    }
    assert.equal(sim.setPlaneRotation(7, [0, 0, 0], [0, 0, 1]), false);
    assert.equal(sim.setSpherePosition(6, [1, 2, 3]), false);
    assert.throws(() => sim.setSphereVelocity(8, [NaN, 0, 0]), RangeError);
    assert.equal(sim.setSphereVelocity(7, [0, 0, 0]), false);
    assert.equal(sim.setBoundaryOffset(6, [[1, [0, 0, 0]], [1, [0, 0, 1]]]), false);
    assert.throws(() => sim.setBoundaryOffset(6, new Array(4097).fill([0, [0, 0, 0]])));
    assert.deepEqual(sim.checkpoint(), before);
    assert.equal(sim.boundaryForceTracking(0), null);
    nearAll(sim.boundaryPosition(0), [-10, 0, 0]);
    nearAll(sim.boundaryPosition(8), [5, 5, 5]);

    // A disabled plane does not push and reports nothing.
    await sim.step(0.01);
    nearAll(sim.boundaryReaction(6), [0, 0, -25]);
    assert.equal(sim.disableBoundary(6), true);
    assert.equal(sim.isBoundaryActive(6), false);
    assert.equal(sim.boundaryReaction(6), null);
    const v = sim.particle(0).velocity;
    await sim.step(0.01);
    nearAll(sim.particle(0).velocity, v);
    assert.equal(sim.enableBoundary(6), true);
    assert.equal(sim.isBoundaryActive(6), true);
    const resumed = await resumeDem(module, sim.checkpoint());
    assert.equal(resumed.isBoundaryActive(6), true);
    assert.equal(sim.setBoundaryForceTracking(6, false), true);
    assert.equal(sim.boundaryForceTracking(6), false);
    assert.equal(sim.boundaryReaction(6), null);

    // Sphere state.
    assert.equal(sim.setSpherePosition(8, [1, 2, 3]), true);
    assert.equal(sim.setSphereVelocity(8, [4, 5, 6]), true);
    nearAll(sim.boundaryPosition(8), [1, 2, 3]);
    nearAll(sim.sphereVelocity(8), [4, 5, 6]);
    assert.equal(sim.sphereVelocity(6), null);
}

// A position table places a plane with the midpoint velocity.
{
    const sim = await createDem(module, { ...base, particles: [{ position: [0, 0, 0.85] }], planes: [floor] });
    assert.equal(sim.setBoundaryOffset(6, [[0, [0, 0, 0.1]], [1, [0, 0, 1.1]]]), true);
    await sim.step(0.01);
    nearAll(sim.plane(0).position, [0, 0, 0.1]);
    nearAll(sim.plane(0).velocity, [0, 0, 10]);
    nearAll(sim.boundaryOffset(6), [0, 0, 0.11]);
    nearAll(sim.plane(0).force, [0, 0, -25]);
    await sim.step(0.01);
    nearAll(sim.plane(0).position, [0, 0, 0.11]);
    nearAll(sim.plane(0).velocity, [0, 0, 1]);
    const copy = await resumeDem(module, sim.checkpoint());
    await copy.step(0.01);
    nearAll(copy.plane(0).position, [0, 0, 0.12]);
    assert.equal(sim.setBoundaryOffset(6, []), true);
}

// A rotating plane drags a grain: surface velocity omega x (point - centre).
for (const quirks of [false, true]) {
    const sim = await createDem(module, { ...base, particles: [{ position: [2, 0, 0.75] }], planes: [floor],
        friction: { coefficient: 1, stiffness: 200, damping: 0 } });
    sim.setCompiledQuirks(quirks);
    assert.equal(sim.compiledQuirks, quirks);
    assert.equal(sim.setPlaneRotation(6, [1.5, 3.25, 9], [0, 0, 1]), true);
    await sim.step(0.01);
    // The C++ cuts the centre to whole units and copies its X into Y and Z.
    const c = quirks ? [1, 1, 1] : [1.5, 3.25, 9];
    const r = [2 - c[0], 0 - c[1], -0.25 - c[2]];
    const surface = [-r[1], r[0], 0];
    nearAll(sim.plane(0).force, [-surface[0], -surface[1], -25]);
}

// A moving box carries its walls; a fixed box does not.
for (const fixed of [false, true]) {
    const sim = await createDem(module, { ...base, damping: 4, particles: [{ position: [0, 0, -9.25] }] });
    assert.equal(sim.boxFixed, true);
    sim.setBoxFixed(fixed);
    assert.equal(sim.boxFixed, fixed);
    sim.setBoxMotion([[0, [0, 0, 0]], [1, [0, 0, 1]]]);
    await sim.step(0.01);
    const p = sim.particle(0);
    await sim.step(0.01);
    const [f, s] = fixed ? [-10, 0] : [-9.99, 1];
    const overlap = 1 - (p.position[2] - f);
    const load = Math.sqrt(overlap) * (200 * overlap - 4 * 2 * (p.velocity[2] - s));
    near(sim.wallForces()[14], -load);
    nearAll(sim.boxCenter(), [0, 0, fixed ? 0 : 0.01]);
}
{
    const sim = await createDem(module, { ...base, particles: [{ position: [0, 0, 0] }] });
    assert.throws(() => sim.setBoxCenter([Infinity, 0, 0]), RangeError);
    assert.equal(sim.setBoxCenter([1, 2, 3]), true);
    nearAll(sim.boxCenter(), [1, 2, 3]);
    nearAll(sim.boundaryPosition(0), [-9, 2, 3]);
}
// CreateCustomizedPlate stops the C++ at Initialize; createDem refuses plates.
await assert.rejects(createDem(module, { ...base, particles: [{ position: [0, 0, 0] }],
    plates: [{ center: [0, 0, 0], normal: [0, 0, 1], halfWidth: 1 }] }), RangeError);
console.log("dem_boundaries.mjs passed");
