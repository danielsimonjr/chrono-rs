// Mesh contact grouping can be selected independently of the contact law.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope and no margin unless a case sets them.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    if (spec.box !== undefined) world.setMeshBoxMargin(id, 0);
    if (spec.cylinder !== undefined) world.setMeshCylinderMargin(id, 0);
    return id;
}

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);
const modes = ["auto", "patch", "per-triangle", "scalar"];
const sheet = {
    vertices: [[-2, -2, 0], [2, -2, 0], [2, 2, 0], [-2, 2, 0]],
    triangles: [[0, 1, 2], [0, 2, 3]],
};
const overlap = 1 / 64;

{
    // A new world takes the Bullet path; the automatic mode keeps the legacy checkpoint.
    const world = await createSystem(module);
    assert.equal(world.meshContactMode(), "scalar");
    const initial = world.checkpoint();
    world.setMeshContactMode("auto");
    const legacy = world.checkpoint();
    assert.equal(legacy.length + 5, initial.length);
    world.setMeshContactMode("patch");
    const saved = world.checkpoint();
    for (const bad of [undefined, null, 0, 1, 3, true, {}, ["patch"], "Patch", "triangle", "perTriangle", "Scalar"]) {
        assert.throws(() => world.setMeshContactMode(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    world.setMeshContactMode("auto");
    assert.deepEqual(world.checkpoint(), legacy);
    world.restore(saved);
    assert.equal(world.meshContactMode(), "patch");
    world.setMeshContactMode("scalar");
    assert.deepEqual(world.checkpoint(), initial);
    world.reset();
    assert.equal(world.meshContactMode(), "scalar");

    const { exports: wasm } = await WebAssembly.instantiate(module);
    assert.equal(wasm.mesh_contact_mode(), 3);
    for (const i of [1, 0, 2, 3]) {
        assert.equal(wasm.set_mesh_contact_mode(i), 1);
        assert.equal(wasm.mesh_contact_mode(), i);
    }
    for (const bad of [4, -1, 256]) assert.equal(wasm.set_mesh_contact_mode(bad), 0);
    assert.equal(wasm.mesh_contact_mode(), 3);
}

// On a diagonal seam, independent children return two contacts. A patch
// gives one for the sphere or capsule and four for the flat face or cap.
for (const [shape, patchCount, patchRadius] of [
    [{ radius: 0.5 }, 1, 0.5],
    [{ capsule: [0.25, 0.5] }, 1, 0.25],
    [{ box: [0.5, 0.5, 1] }, 4, 0.1],
    [{ cylinder: [0.25, 1] }, 4, 0.1],
]) {
    const world = await createSystem(module);
    addSharp(world, { fixed: true, mesh: sheet });
    addSharp(world, { ...shape, position: [0, 0, 0.5 - overlap] });
    for (const mode of modes) {
        if (mode === "scalar" && (shape.box || shape.cylinder)) continue; // Tested below after refresh.
        world.setMeshContactMode(mode);
        for (const solver of ["psor", "bb", "bb-contact"]) {
            world.setJointSolver(solver);
            for (const law of ["penalty", "smc", "nsc"]) {
                world.setNsc(null);
                world.setSmc(null);
                if (law === "smc") world.setSmc();
                if (law === "nsc") world.setNsc();
                assert.equal(world.meshContactMode(), mode);
                const each = mode === "per-triangle" || mode === "scalar" ||
                    (mode === "auto" && solver === "bb-contact" && law === "nsc");
                const hits = world.contacts();
                assert.equal(hits.length, each ? 2 : patchCount, `${mode}, ${solver}, ${law}`);
                for (const hit of hits) {
                    // Bullet refresh leaves the capsule's mesh witness
                    // 2^-26 m above this unswept diagonal seam.
                    if (mode === "scalar" && shape.capsule) {
                        assert.equal(hit.depth, -overlap - 2 ** -26);
                        assert.equal(hit.pointA[2], 2 ** -26);
                    } else {
                        near(hit.depth, -overlap);
                    }
                    near(hit.effectiveRadius, each ? 0.1 : patchRadius);
                }
            }
        }
    }
}

// Zero breaking threshold, oblique cores. C++ trials 1921 and 2081
// retain the cylinder only when the mesh is first, and the box only last.
for (const [shape, z, keepMeshFirst, depth] of [
    [{ box: [0.5, 0.25, 0.375] }, 0.2607393060535722, false, -0.0390625],
    [{ cylinder: [0.1875, 0.5] }, 0.2709196986639234, true, -0.03906181454658508],
]) {
    for (const meshFirst of [true, false]) {
        const world = await createSystem(module);
        const face = { vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]], triangles: [[0, 1, 2]] };
        const bodies = [{ fixed: true, mesh: face }, { ...shape, position: [0.5, 0.5, z] }];
        for (const body of meshFirst ? bodies : bodies.reverse()) addSharp(world, body);
        const probe = meshFirst ? 1 : 0;
        world.setOrientation(probe, [0.961845118048074, 0.12189438920792808, 0.22440840626909309, 0.09816615487263644]);
        world.setMeshContactMode("per-triangle");
        assert.equal(world.contacts().length, 1);
        world.setMeshContactMode("scalar");
        const hits = world.contacts();
        assert.equal(hits.length, Number(meshFirst === keepMeshFirst));
        for (const hit of hits) {
            assert.equal(hit.b, probe);
            assert.equal(hit.depth, depth);
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(hit.normal[2] > 0.999);
        }
    }
}

// Direct Hertz coefficients scale each spring by R_eff * sqrt(overlap).
// This distinguishes a changed effective radius from a changed hit count.
for (const create of [createSystem, createShaftCoupledSystem]) {
    for (const mode of modes) {
        const sim = await create(module);
        sim.train?.addShaft({ inertia: 1 });
        const world = sim.world ?? sim;
        const a = addSharp(world, { fixed: true, mesh: sheet });
        const b = addSharp(world, { mass: 2, radius: 0.5, position: [0, 0, 0.5 - overlap] });
        world.setMeshContactMode(mode);
        world.setJointSolver("bb-contact");
        world.setSmc({ model: "hertz", useMaterialProperties: false });
        for (const id of [a, b]) world.setSmcMaterial(id, { kn: 4096 });
        const copy = await create(module);
        copy.restore(sim.checkpoint());
        const expected = mode === "per-triangle" || mode === "scalar" ? 2 * 8 * 0.1 : 8 * 0.5;
        for (const instance of [sim, copy]) {
            const rigid = instance.world ?? instance;
            assert.equal(rigid.meshContactMode(), mode);
            instance.step(0.001);
            near(rigid.contactLoad(b).force[2], expected);
            near(rigid.contactLoad(a).force[2], -expected);
            near(rigid.state(b).velocity[2], 0.001 * expected / 2);
        }
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
}

// The NSC manifold can retain a tangent or a small gap at the edge of a
// swept sheet. Smooth force laws require strict penetration in every mode.
for (const position of [[0, 0, 0.625], [0, -2 - 0.6 * 0.64, 0.8 * 0.64]]) {
    const world = await createSystem(module);
    addSharp(world, { fixed: true, mesh: {
        vertices: [[-2, -2, 0], [2, -2, 0], [0, 2, 0]], triangles: [[0, 1, 2]], sweepRadius: 0.125,
    } });
    const b = addSharp(world, { radius: 0.5, position });
    world.setMeshContactMode("per-triangle");
    world.setNsc();
    assert.equal(world.contacts().length, 1);
    world.setNsc(null);
    for (const smc of [null, {}]) {
        world.setSmc(smc);
        for (const mode of modes) {
            world.setMeshContactMode(mode);
            assert.deepEqual(world.contacts(), []);
            world.step(0.001);
            near(world.contactLoad(b).force[2], 0);
        }
    }
}

async function flight(reverse, friction, probe, seam = false) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const mesh = {
        vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]], triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    };
    if (seam) {
        mesh.vertices.push([2, 2, 0]);
        mesh.triangles.push([1, 3, 2]);
    }
    if (!reverse) addSharp(world, { fixed: true, mesh });
    const id = addSharp(world, { mass: 2, ...probe });
    if (reverse) addSharp(world, { fixed: true, mesh });
    world.setCollisionEnvelope(id, 1 / 64);
    world.setInertia(id, [1, 1, 1]);
    world.setVelocity(id, [0.25, seam ? -0.25 : 0, 0]);
    return { world, id };
}

// In mesh-flight.sh --seam, the compound's two children both enter at
// step 25. The first nonzero impulse follows three steps later.
for (const [shape, z, depths, impulseZ, spin] of [
    [{ box: [0.5, 0.25, 0.375] }, 0.28125, [0.013851165771484375, 0.013851173222064972], 1.338645746995592, -0.0022402248095055042],
    [{ cylinder: [0.1875, 0.5] }, 0.34375, [0.013851165771484375, 0.013851165771484375], 1.337442206386765, -0.006781508092634459],
]) {
    for (const reverse of [false, true]) {
        const { world, id } = await flight(reverse, 0, { ...shape, position: [1, 1, z] }, true);
        for (let step = 0; step <= 28; step++) {
            const hits = world.contacts();
            assert.equal(hits.length, step < 25 ? 0 : 2, `compound seam step ${step}`);
            if (step === 25) {
                assert.deepEqual(hits.map(h => h.depth).sort((a, b) => a - b), depths);
                // A one-bit change in this component used to distinguish
                // Wasm from native before either solver applied an impulse.
                if (shape.cylinder) assert.equal(hits[0].normal[0], 1.3215766330119144e-6);
                // The witnesses lie on opposite sides of x + y = 2.
                const side = hits.map(h => h.pointA[0] + h.pointA[1] - 2);
                assert.ok(side[0] * side[1] < 0);
            }
            world.step(1 / 256);
            near(world.contactLoad(id).force[2] / 256, step < 28 ? 0 : impulseZ);
        }
        for (let step = 29; step < 256; step++) world.step(1 / 256);
        near(world.state(id).angularVelocity[1], spin);
    }
}

// Box at step 28 of mesh-flight.sh --seam-slide and --seam-friction.
for (const [mu, vx, vy, jz] of [
    [1 / 32, 0.235036932527165, -0.234925991333919, 1.359295598976764],
    [0.5, 0.023096536113821, -0.006799932642544, 1.345745117526292],
]) {
    for (const reverse of [false, true]) {
        const probe = { box: [0.5, 0.25, 0.375], position: [1, 1, 0.28125] };
        const { world, id } = await flight(reverse, mu, probe, true);
        for (let step = 0; step < 28; step++) world.step(1 / 256);
        assert.equal(world.contacts().length, 2);
        world.step(1 / 256);
        const { velocity } = world.state(id);
        near(velocity[0], vx);
        near(velocity[1], vy);
        near(world.contactLoad(id).force[2] / 256, jz);
    }
}

// Free-running cylinder from mesh-flight.sh. Check both contact onset and
// accumulated rotation after one second without resetting the body pose.
for (const [reverse, friction, x, z, spin] of [
    [false, 0., 0.7499983584725225, 0.2813814045603544, -0.03747360349172946],
    [true, 0., 0.7500031161202688, 0.2812838933436779, 0.0029932689957128953],
    [false, 0.03125, 0.6041403120255994, 0.28138480933720483, -0.0176936163606433],
    [true, 0.03125, 0.6038463136643353, 0.28127837862305627, -0.011050813557615016],
    [false, 0.5, 0.5273842061574899, 0.28142245680774286, 0.031178962970757083],
    [true, 0.5, 0.5274924121357008, 0.28140222440949675, 0.0247209045674498],
]) {
    const { world, id } = await flight(reverse, friction, { cylinder: [0.1875, 0.5], position: [0.5, 0.5, 0.34375] });
    for (let step = 0; step < 256; step++) {
        const hits = world.contacts();
        assert.equal(hits.length, Number(step >= 24));
        if (step === 24) assert.equal(hits[0].depth, 0.0175933837890625);
        world.step(1 / 256);
        if (step < 28) assert.equal(world.contactLoad(id).force[2], 0);
    }
    near(world.state(id).position[0], x);
    near(world.state(id).position[2], z);
    near(world.state(id).angularVelocity[1], spin);
}

// Without an envelope the box impact reaches the 300-iteration limit.
// Compare against the best iterate from mesh-flight.sh --seam-friction.
for (const reverse of [false, true]) {
    const probe = { box: [0.5, 0.25, 0.375], position: [1, 1, 0.28125] };
    const { world, id } = await flight(reverse, 0.5, probe, true);
    world.setCollisionEnvelope(id, 0);
    for (let step = 0; step < 30; step++) world.step(1 / 256);
    const stats = world.contactSolveStats();
    assert.equal(stats.iterations, 300);
    assert.equal(stats.converged, false);
    assert.ok(Math.abs(stats.relativeResidual - 1.1094406364413317e-7) < 1e-15);
    const { velocity, angularVelocity } = world.state(id);
    assert.ok(Math.abs(velocity[2] - 0.6508565463428652) < 1e-13);
    assert.ok(Math.abs(angularVelocity[0] + 0.17213893613049683) < 1e-13);
    assert.ok(Math.abs(angularVelocity[1] + 0.0953978853804672) < 1e-13);
}

// Independent dense contact solves must not replace the live BB result.
{
    const { world, id } = await flight(false, 0.5, { box: [0.5, 0.25, 0.375], position: [1, 1, 0.28125] }, true);
    for (let i = 0; i < 29; i++) world.step(1 / 256);
    const saved = world.checkpoint(), stats = world.contactSolveStats(), load = world.contactLoad(id);
    assert.ok(stats && load.force[2] > 0);
    const identity = n => Array.from({ length: n }, (_, i) =>
        ({ jacobian: Float64Array.from({ length: n }, (_, j) => Number(i === j)) }));
    const rows = identity(3), mass = [1, 1, 1], free = [-1, 3, 0], friction = [[1, 0, 0]];
    const solve = world.solveContactRows;
    // Projection of (1,-3,0) onto the unit friction cone.
    const result = solve(mass, free, rows, friction);
    assert.ok(result.converged && result.iterations > 0 && result.iterations <= 300);
    assert.ok(result.relativeResidual <= 1e-11);
    [2, -2, 0].forEach((x, i) => near(result.impulses[i], x));
    [1, 1, 0].forEach((x, i) => near(result.velocity[i], x));
    const stopped = solve(mass, free, rows, friction, { maxIterations: 1, tolerance: 0 });
    assert.equal(stopped.iterations, 1);
    assert.equal(stopped.converged, false);

    // An exact compliant warm start has zero projected residual.
    const warm = identity(3);
    Object.assign(warm[0], { bias: -1, compliance: 0.5, lambda: 1, cohesion: 0.25 });
    const initial = solve([0.5, 1, 1], [0, 0, 0], warm, friction, { warmStart: true });
    assert.equal(initial.iterations, 0);
    assert.equal(initial.converged, true);
    assert.deepEqual([...initial.velocity], [0.5, 0, 0]);

    // Angular rows follow N,U,V. For saturated spin S=-mu*N.
    const spin = solve([0.5, 0.5, 0.5, 5, 5, 5], [-1, 0, 0, 2, 0, 0], identity(6), [[0, 0, 0.125]]);
    near(spin.impulses[0], 1.25 / 0.578125);
    near(spin.impulses[3], -0.125 * spin.impulses[0]);
    near(spin.velocity[3], 2 + 5 * spin.impulses[3]);

    for (const args of [
        [[], [], [], []], [[1, 1, -1], free, rows, friction], [mass, [0], rows, friction],
        [mass, [NaN, 0, 0], rows, friction], [mass, free, rows, [[1, 0, 1]]],
        [mass, free, rows, [[1, 0]]], [mass, free, rows, [[-1, 0, 0]]],
        [mass, free, [rows[0], { ...rows[1], cohesion: 1 }, rows[2]], friction],
        ...[{ jacobian: [0] }, { jacobian: [0, 0, 0] }, { compliance: -1 }, { lambda: Infinity }]
            .map(patch => [mass, free, [{ ...rows[0], ...patch }, ...rows.slice(1)], friction]),
        ...[{ tolerance: -1 }, { maxIterations: 2 ** 32 + 1 }, { warmStart: 1 }, null]
            .map(options => [mass, free, rows, friction, options]),
    ]) assert.throws(() => solve(...args), RangeError);
    assert.deepEqual(solve(mass, free, rows, friction), result);
    assert.deepEqual(world.contactSolveStats(), stats);
    assert.deepEqual(world.contactLoad(id), load);
    assert.deepEqual(world.checkpoint(), saved);
}

// mesh-restart.sh, friction scene 0, step 251. Preserve the input pose
// through constraint assembly even when normalization rounds down.
for (const reverse of [false, true]) {
    const probe = { box: [0.5, 0.25, 0.375], position: [1.0284029260673968, 0.972768271760944, 0.21939690830744316] };
    const { world, id } = await flight(reverse, 0.5, probe, true);
    world.setCollisionEnvelope(id, 0);
    world.setOrientation(id, [0.9999953624205019, -0.003044919959650772, 1.821078280692042e-05, 5.716901682029434e-05]);
    world.setVelocity(id, [0.0017935553534394917, -0.0503489593896151, -0.06146465272097047]);
    world.setAngularVelocity(id, [0.26707741159853804, 0.009511787910287136, 7.241146576694569e-06]);
    world.step(1 / 256);
    assert.equal(world.contactSolveStats().iterations, 264);
    const { velocity, angularVelocity } = world.state(id);
    assert.ok(Math.abs(velocity[2] + 0.0073487111162700005) < 1e-14);
    assert.ok(Math.abs(angularVelocity[0] - 0.28848597949615035) < 1e-14);
}

// Restart immediately after the seam impact. QD01 retains the angular
// state until the caller changes either orientation or world spin.
{
    const probe = { box: [0.5, 0.25, 0.375], position: [1, 1, 0.28125] };
    const { world, id } = await flight(false, 0.5, probe, true);
    world.setCollisionEnvelope(id, 0);
    const retained = bytes => Buffer.from(bytes).includes("QD01");
    assert.equal(retained(world.checkpoint()), false);
    for (let i = 0; i < 30; i++) world.step(1 / 256);
    const saved = world.checkpoint();
    assert.ok(retained(saved));
    const resumed = await createSystem(module);
    resumed.restore(saved);
    assert.deepEqual(resumed.checkpoint(), saved);
    for (let step = 31; step <= 256; step++) {
        world.step(1 / 256);
        resumed.step(1 / 256);
        assert.deepEqual(resumed.checkpoint(), world.checkpoint(), `seam restart step ${step}`);
        assert.deepEqual(resumed.contactSolveStats(), world.contactSolveStats());
    }

    // Uninterrupted Chrono run, scene 0, after the final step.
    const result = resumed.state(id);
    assert.equal(result.position[2], 0.21877735402409815);
    assert.equal(result.velocity[2], -0.011942663620680303);
    assert.equal(result.angularVelocity[0], 0.32314424863369606);

    for (const [edit, keepPose] of [
        [() => world.setOrientation(id, [1, 0, 0, 0]), false],
        [() => world.setAngularVelocity(id, [-0.5, 0.75, 0.125]), true],
    ]) {
        world.restore(saved);
        edit();
        const fresh = world.checkpoint();
        assert.equal(retained(fresh), false);
        assert.equal(Buffer.from(fresh).includes("QP01"), keepPose);
        resumed.restore(fresh);
        world.step(1 / 256);
        resumed.step(1 / 256);
        assert.deepEqual(world.checkpoint(), resumed.checkpoint());
    }
}

async function meshDrop(reverse, mode = "single") {
    const fanPlate = mode === "double-fan" || mode === "tilted-fan";
    const edge = mode === "edge-crossing" || mode === "bare-envelope";
    const crossing = fanPlate || edge || mode === "crossing" || mode === "plate-crossing";
    const seam = mode !== "single";
    const square = fanPlate || edge || mode === "square" || mode === "plate-crossing";
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: crossing && !edge ? 0 : 0.5, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const triangle = vertices => ({ vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 });
    const floor = { fixed: true, mesh: seam ? {
        vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0], [2, 2, 0]],
        triangles: [[0, 1, 2], [1, 3, 2]], sweepRadius: 1 / 32,
    } : triangle([[0, 0, 0], [4, 0, 0], [0, 4, 0]]) };
    if (edge) {
        floor.mesh.vertices = [[0, 0.9375, 0], [2, 0.9375, 0], [0, 1.0625, 0], [2, 1.0625, 0]];
    } else if (crossing || mode === "fan") {
        floor.mesh.vertices.push([1, 1, 0]);
        floor.mesh.triangles = [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
    }
    const mesh = square ? {
        vertices: [[-0.25, -0.125, 0], [-0.25, 0.125, 0], [0.25, 0.125, 0], [0.25, -0.125, 0]],
        triangles: [[0, 1, 2], [0, 2, 3]], sweepRadius: 1 / 32,
    } : triangle([[-0.25, -0.125, 0], [0, 0.25, 0], [0.25, -0.125, 0]]);
    if (fanPlate) {
        mesh.vertices.push([0, 0, 0]);
        mesh.triangles = [[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
    }
    if (mode === "bare-envelope") {
        floor.mesh.sweepRadius = 0;
        mesh.sweepRadius = 0;
    }
    const addFloor = () => {
        if (mode === "split-floor") {
            const [a, b, c, d] = floor.mesh.vertices;
            addSharp(world, { fixed: true, mesh: triangle([a, b, c]) });
            addSharp(world, { fixed: true, mesh: triangle([b, d, c]) });
        } else {
            addSharp(world, floor);
        }
    };
    if (!reverse) addFloor();
    const id = addSharp(world, {
        mass: 2, mesh, position: seam ? [crossing ? 0.5 : 0.875, 1, 0.125] : [0.75, 0.75, 0.125],
    });
    if (reverse) addFloor();
    world.setInertia(id, [1, 1, 1]);
    if (mode === "tilted-fan") {
        const [cx, sx, cy, sy] = [Math.cos(0.06), Math.sin(0.06), Math.cos(0.04), Math.sin(0.04)];
        world.setOrientation(id, [cy * cx, cy * sx, sy * cx, -sy * sx]);
    }
    world.setVelocity(id, [crossing ? 1 : 0.25, 0, 0]);
    return { world, id };
}

// Independent fixed triangles both own the two seam crossings.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "split-floor");
    for (let step = 0; step < 29; step++) world.step(1 / 256);
    world.restore(world.checkpoint());
    const floors = world.contacts().map(hit => hit.a === id ? hit.b : hit.a);
    assert.deepEqual(floors, reverse ? [1, 1, 1, 2, 2, 2, 2] : [1, 1, 1, 1, 0, 0, 0]);
    world.step(1 / 256);
    assert.equal(world.contactSolveStats().iterations, 38);
}

// mesh-drop.sh, mu=0.5. The two insertion orders give different exact
// scalar gaps at step 69 and different contact counts one step later.
for (const [reverse, gaps, position, velocity] of [
    [false, [-8.147209882736206e-6, -7.1283429861068726e-6, 0],
        [0.7783197163040979, 0.7500003991923565, 0.06250318055544873],
        [8.465049367093315e-5, 4.260518253044162e-5, 0.0029490805714132047]],
    [true, [-8.147209882736206e-6, -7.126480340957642e-6, -1.862645149230957e-9],
        [0.7783218425145908, 0.7500010211802205, 0.06250814017221518],
        [-0.0003559785747299318, -0.0005473059424293159, 0.026710654824094026]],
]) {
    const { world, id } = await meshDrop(reverse);
    for (let step = 0; step < 256; step++) {
        if (step === 29 || step === 69) {
            const depths = world.contacts().map(hit => hit.depth).sort((a, b) => a - b);
            assert.equal(depths.length, 3);
            depths.forEach((d, i) => assert.ok(d === (step === 29 ? -0.0026145949959754944 : gaps[i])));
        }
        if (step === 70) assert.equal(world.contacts().length, reverse ? 1 : 2);
        world.step(1 / 256);
    }
    const end = world.state(id);
    position.forEach((x, i) => near(end.position[i], x));
    velocity.forEach((v, i) => near(end.velocity[i], v));
}

// mesh-drop.sh --seam. Keep the three witnesses in compound traversal order.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "seam");
    for (let step = 0; step < 29; step++) world.step(1 / 256);
    const hits = world.contacts();
    assert.deepEqual(hits.map(hit => hit.b === id ? hit.pointA : hit.pointB), [
        [0.9033203125, 1.25, 1 / 32], [1.1533203125, 0.875, 1 / 32], [0.6533203125, 0.875, 1 / 32],
    ]);
    for (const hit of hits) assert.equal(hit.depth, -0.0026145949959754944);
    for (let step = 29; step < 256; step++) world.step(1 / 256);
    const end = world.state(id);
    [0.9033205999452101, 0.9999998028879219, 0.06249848051814648].forEach((x, i) => near(end.position[i], x));
    [0.0002900636078528589, 9.617467673565848e-5, 0.0007688570630840566].forEach((v, i) => near(end.velocity[i], v));
    [-0.003075218980651935, 0.009280089826936702, 1.8507699957009516e-7].forEach((w, i) => near(end.angularVelocity[i], w));
}

// mesh-drop.sh --square. Check the compound pair order before step 154,
// then compare the uninterrupted and restored trajectories with Chrono.
for (const [reverse, points, position, velocity, spin] of [
    [false, [
        [0.6533216238021851, 0.875, 0.03124999813735485],
        [0.6533216238021851, 1.125, 0.03125],
        [1.153321623802185, 1.125, 0.03125],
        [1.153321623802185, 0.875, 0.03124999813735485],
    ],
        [0.9033203149218672, 1.0000006450131962, 0.06250255519584634],
        [1.883632544539522e-15, 0.000163602453740855, 0.0006544098067373144],
        [-0.005235278703416333, 6.31755605997247e-16, 1.3097432567730241e-14]],
    [true, [
        [0.6533183455467224, 0.875, 0.03125],
        [0.6533183455467224, 1.125, 0.03125],
    ],
        [0.9033191079834184, 1.0000000040680863, 0.062490416782596016],
        [-0.0006033515740507078, -2.8769842753333597e-10, -0.004824427761297207],
        [9.203768218817245e-09, -0.019301527274091537, -1.8430978448826278e-14]],
]) {
    const { world, id } = await meshDrop(reverse, "square");
    for (let step = 0; step < 154; step++) world.step(1 / 256);
    const resumed = await createSystem(module);
    resumed.restore(world.checkpoint());
    for (const sim of [world, resumed]) {
        assert.deepEqual(sim.contacts().map(hit => hit.b === id ? hit.pointA : hit.pointB), points);
        for (let step = 154; step < 256; step++) sim.step(1 / 256);
        const end = sim.state(id);
        position.forEach((x, i) => near(end.position[i], x));
        velocity.forEach((v, i) => near(end.velocity[i], v));
        spin.forEach((w, i) => near(end.angularVelocity[i], w));
    }
    assert.deepEqual(resumed.checkpoint(), world.checkpoint());
}

// mesh-drop.sh --tilt, moving body first. The retained floor anchors
// and plate witnesses have different x coordinates at step 198.
{
    const { world, id } = await meshDrop(true, "square");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    world.setOrientation(id, [Math.cos(0.04), 0, Math.sin(0.04), 0]);
    for (let step = 0; step < 198; step++) world.step(1 / 256);
    const resumed = await createSystem(module);
    resumed.restore(world.checkpoint());
    for (const sim of [world, resumed]) {
        const hits = sim.contacts();
        assert.equal(hits.length, 4);
        for (const [i, hit] of hits.entries()) {
            const [floor, moving] = hit.b === id ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
            const y = i % 2 === 0 ? 0.875 : 1.125;
            const [x, gap] = i < 2 ? [1.3173828125, 0] : [0.8173828125, -3.725290298461914e-9];
            assert.deepEqual(floor, [x, y, 1 / 32]);
            assert.deepEqual(moving, [x + 0.0009751319885253906, y, 1 / 32 + gap]);
            assert.ok(hit.depth === gap);
        }
        for (let step = 198; step < 256; step++) sim.step(1 / 256);
        const end = sim.state(id);
        [1.125, 1, 0.06235993715031174].forEach((x, i) => near(end.position[i], x));
        [0.25, 0, -0.03708835178223821].forEach((v, i) => near(end.velocity[i], v));
        [0, -0.004927842871062849, 0].forEach((w, i) => near(end.angularVelocity[i], w));
        near(end.orientation[2], -1.9249495025650057e-5);
    }
    assert.deepEqual(resumed.checkpoint(), world.checkpoint());
}

// mesh-drop.sh --fan. Three plate vertices and the shared floor center
// each generate one contact at impact, in that order.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "fan");
    for (let step = 0; step < 29; step++) {
        assert.equal(world.contacts().length, 0);
        world.step(1 / 256);
    }
    const hits = world.contacts();
    assert.deepEqual(hits.map(hit => hit.b === id ? hit.pointA : hit.pointB), [
        [0.6533203125, 0.875, 1 / 32], [0.9033203125, 1.25, 1 / 32],
        [1.1533203125, 0.875, 1 / 32], [1, 1, 1 / 32],
    ]);
    for (const hit of hits) assert.equal(hit.depth, -0.0026145949959754944);
    world.step(1 / 256);
    assert.equal(world.contactSolveStats().iterations, 11);
    near(world.state(id).velocity[2], 0.6693363189694682);
    for (let step = 30; step < 256; step++) world.step(1 / 256);
    const end = world.state(id);
    [0.9033207377285445, 1.0000005118326944, 0.0625013379357341].forEach((x, i) => near(end.position[i], x));
    [0.00011064183914422847, 0.00013570913069847174, 0.00034229828503432827].forEach((v, i) => near(end.velocity[i], v));
    [-0.004342692070904191, 0.003540538759770246, 7.618114729836491e-13].forEach((w, i) => near(end.angularVelocity[i], w));
}

// mesh-drop.sh --crossing. A departing floor child changes the active
// pair order on step 209. Restart immediately before that transition.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "crossing");
    for (let step = 0; step < 209; step++) world.step(1 / 256);
    const resumed = await createSystem(module);
    resumed.restore(world.checkpoint());
    for (const sim of [world, resumed]) {
        const hits = sim.contacts();
        assert.equal(hits.length, 2);
        for (const [i, hit] of hits.entries()) {
            const point = [1.066403865814209 + i * 0.5, 0.8750013113021851, 1 / 32];
            assert.deepEqual(hit.pointA, point);
            assert.deepEqual(hit.pointB, point);
            assert.ok(hit.depth === 0);
        }
        for (let step = 209; step < 256; step++) sim.step(1 / 256);
        const end = sim.state(id);
        [1.4999960383552693, 1.0000020618777403, 0.062499998606270944].forEach((x, i) => near(end.position[i], x));
        [1, -1.7667573418433037e-9, 1.2939026422514062e-9, -1.5052964950234582e-8]
            .forEach((q, i) => near(end.orientation[i], q));
        [0.9999915519450885, 4.4082015082977215e-6, 0.03496821713758898].forEach((v, i) => near(end.velocity[i], v));
        [-0.004218419381120417, 9.536743181657229e-7, -2.844462158099138e-7]
            .forEach((w, i) => near(end.angularVelocity[i], w));
    }
    assert.deepEqual(resumed.checkpoint(), world.checkpoint());
}

function checkPlateContacts(world, id, points) {
    const hits = world.contacts();
    assert.equal(hits.length, points.length);
    for (const [i, hit] of hits.entries()) {
        const [x, y, gap] = points[i];
        const [floor, moving] = hit.b === id ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
        assert.deepEqual(floor, [x, y, 1 / 32]);
        assert.deepEqual(moving, [x, y, 1 / 32 + gap]);
        assert.ok(hit.depth === gap);
    }
}

function checkPlateMotion(end, position, velocity, spin) {
    position.forEach((x, i) => near(end.position[i], x));
    velocity.forEach((v, i) => near(end.velocity[i], v));
    spin.forEach((w, i) => near(end.angularVelocity[i], w));
}

// mesh-drop.sh --plate-crossing. The witness order at step 211 depends on
// which compound body entered the system first. Restart before step 209.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "plate-crossing");
    for (let step = 0; step < 209; step++) world.step(1 / 256);
    const resumed = await createSystem(module);
    resumed.restore(world.checkpoint());
    const left = reverse ? 1.0742133855819702 : 1.0742149353027344;
    const right = left + 0.5;
    const points = reverse
        ? [[left, 0.875], [right, 0.875], [left, 1.125], [right, 1.125]]
        : [[left, 0.875], [right, 0.875], [right, 1.125], [left, 1.125]];
    const position = reverse ? [1.4999915105521662, 1, 0.06250000131471173] : [1.4999937660848546, 1, 0.06235700401217193];
    const velocity = reverse ? [0.999982145030602, 0, 0.03832054138183609] : [0.9999864891519814, 0, -0.03746330462823862];
    for (const sim of [world, resumed]) {
        for (let step = 209; step < 211; step++) sim.step(1 / 256);
        const [leftGap, rightGap] = reverse ? [-1.2129545211791992e-5, -1.862645149230957e-9] : [-3.048032522201538e-5, 0];
        checkPlateContacts(sim, id, points.map(([x, y]) => [x, y, x === left ? leftGap : rightGap]));
        for (let step = 211; step < 256; step++) sim.step(1 / 256);
        const end = sim.state(id);
        checkPlateMotion(end, position, velocity, [0, reverse ? 0 : 0.003424216122908646, 0]);
        near(end.orientation[2], reverse ? 1.5319200302618144e-9 : 1.337721258621174e-5);
    }
    assert.deepEqual(resumed.checkpoint(), world.checkpoint());
}

// --double-fan. Three pairs of children are removed together on step 209.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "double-fan");
    for (let step = 0; step < 209; step++) world.step(1 / 256);
    const resumed = await createSystem(module);
    resumed.restore(world.checkpoint());
    const x = reverse ? 1.3164012432098389 : 1.3163939714431763;
    const y = reverse ? 1.000001072883606 : 1;
    const gap = reverse ? -7.662922143936157e-6 : -4.860386252403259e-5;
    const nearZero = -3.725290298461914e-9;
    const points = reverse ? [
        [x - 0.25, y - 0.125, gap], [x + 0.25, y - 0.125, nearZero],
        [x + 0.25, y + 0.125, nearZero], [x, y, -3.8333237171173096e-6], [x - 0.25, y + 0.125, gap],
    ] : [
        [x + 0.25, 0.875, gap], [x - 0.25, 0.875, nearZero], [x, y, -2.4303793907165527e-5],
        [x + 0.25, 1.125, gap], [x - 0.25, 1.125, nearZero],
    ];
    for (const sim of [world, resumed]) {
        checkPlateContacts(sim, id, points);
        sim.step(1 / 256);
        assert.equal(sim.contactSolveStats().iterations, reverse ? 13 : 10);
        for (let step = 210; step < 256; step++) sim.step(1 / 256);
    }
    assert.deepEqual(resumed.checkpoint(), world.checkpoint());
    checkPlateMotion(world.state(id),
        reverse ? [1.4999918528881973, 1.0000019238930609, 0.06251048928666747] : [1.4999793893365962, 1, 0.06250573355122148],
        reverse ? [0.9999830328741637, 4.742576498529187e-6, 0.007293552910959185] : [0.9999548612394218, 0, 0.004289939189122828],
        reverse ? [0.006175093399543807, 0.004603475514782312, -8.309152861767558e-7] : [0, 0.005419437432910395, 0]);
}

// --tilted-fan. The same corner lands first in both insertion orders.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "tilted-fan");
    for (let step = 0; step < 19; step++) {
        assert.equal(world.contacts().length, 0);
        world.step(1 / 256);
    }
    checkPlateContacts(world, id, [[0.8222233653068542, 0.8758988976478577, -0.0008356943726539612]]);
    world.step(1 / 256);
    assert.equal(world.contactSolveStats().iterations, 2);
    near(world.state(id).velocity[2], 0.08324835279172815);
    for (let step = 20; step < 256; step++) world.step(1 / 256);
    const end = world.state(id);
    checkPlateMotion(end, [1.5, 1, reverse ? 0.06841525625705011 : 0.06932287793006604],
        [1, 0, reverse ? 0.15834233650268859 : 0.10497561950897194],
        reverse ? [0.5342373250206365, 0.19424794507516702, 0] : [0.5378503495723677, 0.22762375967781365, 0]);
    const orientation = reverse
        ? [0.9998802856116996, 0.014670522291303624, 0.0045206721789224965, 0.0019374580818650473]
        : [0.9998765156055124, 0.014000001674646103, 0.006815617707518096, 0.002121520434931834];
    orientation.forEach((q, i) => near(end.orientation[i], q));
}

// --bare-envelope, mu=0.5. Restore just before the last four contacts.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "bare-envelope");
    world.setCollisionEnvelope(id, 1 / 128);
    world.setCollisionEnvelope(1 - id, 1 / 128);
    for (let step = 0; step < 256; step++) {
        if (step === 52) world.restore(world.checkpoint());
        assert.equal(world.contacts().length, step >= 38 && step <= 52 ? 4 : 0);
        world.step(1 / 256);
    }
    near(world.state(id).position[2], -3.102809683144083);
}

// --edge-crossing, mu=0.5. Four edge intersections support the plate.
for (const reverse of [false, true]) {
    const { world, id } = await meshDrop(reverse, "edge-crossing");
    for (let step = 0; step < 29; step++) {
        assert.equal(world.contacts().length, 0);
        world.step(1 / 256);
    }
    const gap = -0.0026145949959754944;
    const points = [
        [0.86328125, 1.0625, gap], [0.86328125, 0.9375, gap],
        [0.36328125, 1.0625, gap], [0.36328125, 0.9375, gap],
    ];
    if (reverse) [points[1], points[2]] = [points[2], points[1]];
    checkPlateContacts(world, id, points);
    world.step(1 / 256);
    assert.equal(world.contactSolveStats().iterations, 8);
    const impact = world.state(id);
    [0.07242172241217529, 0, 0.7055471801756492].forEach((v, i) => near(impact.velocity[i], v));
    for (let step = 30; step < 256; step++) world.step(1 / 256);
    checkPlateMotion(world.state(id),
        reverse ? [0.6237484491302333, 0.9999990975453777, 0.06249828396758744] : [0.6237491554277648, 1.0000000029677008, 0.06250559473328489],
        reverse ? [0, -0.00021995198374207843, -0.00043990423903355214] : [6.282186072586793e-5, -3.408803770918318e-5, 0.002293040009222836],
        reverse ? [0.007038462952001636, 0, 0] : [0.0010910034170756298, 0.0020100659398003175, -8.566136437230897e-9]);
}

async function proxyScene(heights, firstFixed = heights.length) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const mesh = {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    };
    heights.forEach((z, i) => {
        addSharp(world, { mesh, position: [0, 0, z], fixed: i >= firstFixed });
    });
    world.step(1 / 256);
    return world;
}

function checkProxyOrder(world, tag, pairs) {
    const saved = world.checkpoint();
    const data = Buffer.from(saved);
    const at = data.indexOf(tag);
    assert.ok(at >= 0);
    const expected = [pairs.length, ...pairs.flat()];
    const order = expected.map((_, i) => data.readUInt32LE(at + 4 + 4 * i));
    assert.deepEqual(order, expected);
    world.restore(saved);
    assert.deepEqual(world.checkpoint(), saved);
}

// Bullet queries each proxy on insertion. For three initially overlapping
// leaves, the third one finds its nearer neighbor before the first leaf.
for (const fixedLast of [false, true]) {
    const world = await proxyScene([0, 1 / 64, 2 / 64], fixedLast ? 2 : 3);
    checkProxyOrder(world, "MP02", fixedLast ? [[1, 0], [1, 2], [0, 2]] : [[1, 0], [2, 1], [2, 0]]);
}

// Reposition a fixed surface after the tree exists. Its new overlaps must
// be cached on this step even when it follows both movers.
{
    const world = await proxyScene([0, 3 / 32, 2], 2);
    world.setReferenceToWorld(2, { position: [0, 0, 3 / 64] });
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", [[0, 2], [1, 2]]);
}

// The fixed pair (1,2) occupies the middle slot. Removing (0,1)
// promotes (0,2), even though neither moving pair currently touches.
{
    const world = await proxyScene([0, 0, 0], 1);
    assert.ok(Buffer.from(world.checkpoint()).includes("MT02"));
    checkProxyOrder(world, "MP01", [[0, 1], [0, 2]]);
    world.setReferenceToWorld(0, { position: [0, 0, 2] });
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", [[0, 2]]);
    world.setReferenceToWorld(0, { position: [0, 0, 0] });
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", [[0, 2], [0, 1]]);
}

// Checkpoint the partially populated tree before the fourth proxy enters.
// Its first neighbors depend on the optimization pass from the previous step.
{
    const world = await proxyScene([0, 0, 0], 1);
    addSharp(world, { mesh: {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    } });
    const pending = world.checkpoint();
    assert.ok(Buffer.from(pending).includes("MT03"));
    world.restore(pending);
    assert.deepEqual(world.checkpoint(), pending);
    world.step(1 / 256);
    checkProxyOrder(world, "MP02", [[0, 1], [0, 2], [3, 0], [3, 2], [3, 1]]);
    world.setReferenceToWorld(0, { position: [0, 0, 2] });
    world.step(1 / 256);
    checkProxyOrder(world, "MP02", [[3, 1], [0, 2], [3, 0], [3, 2]]);
    world.setReferenceToWorld(0, { position: [0, 0, 0] });
    world.step(1 / 256);
    checkProxyOrder(world, "MP02", [[3, 1], [0, 2], [3, 0], [3, 2], [0, 1]]);
}

// A two-leaf tree has already completed one optimization pass when
// the third mover joins. Its order differs from creating all three at once.
{
    const world = await proxyScene([0, 0]);
    assert.ok(Buffer.from(world.checkpoint()).includes("MT01"));
    checkProxyOrder(world, "MP02", [[1, 0]]);
    addSharp(world, { mesh: {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    } });
    const pending = world.checkpoint();
    assert.ok(Buffer.from(pending).includes("MT03"));
    world.restore(pending);
    world.step(1 / 256);
    checkProxyOrder(world, "MP02", [[1, 0], [2, 0], [2, 1]]);
}

// A mesh and one primitive already have a persistent tree. Appending a
// second mover preserves the first proxy and its two triangle slots.
for (const shape of [{ box: [0.5, 0.25, 0.5] }, { cylinder: [0.1875, 0.5] }]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    addSharp(world, { fixed: true, mesh: { ...sheet, sweepRadius: 1 / 32 } });
    function addMover(system, x) {
        const position = [x, x, 0.25 + 1 / 32 - 1 / 512];
        const id = addSharp(system, { ...shape, mass: 2, position });
        if (shape.box) system.setMeshBoxMargin(id, 1 / 128);
        else system.setMeshCylinderMargin(id, 1 / 128);
    }
    addMover(world, 0);
    world.step(1 / 256);
    const first = world.checkpoint();
    for (const tag of ["MT01", "PC01", "MD02"]) assert.ok(Buffer.from(first).includes(tag), tag);

    const replay = await createSystem(module);
    replay.restore(first);
    checkProxyOrder(replay, "MP03", [[1, 0]]);
    checkProxyOrder(replay, "MD01", [[1, 0]]);
    assert.deepEqual(replay.checkpoint(), first);
    for (const system of [world, replay]) addMover(system, 1);
    const pending = replay.checkpoint();
    assert.ok(Buffer.from(pending).includes("MT03"));
    replay.restore(pending);
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const hits = world.contacts();
    assert.deepEqual(hits.map(hit => hit.b), [1, 1, 2, 2]);
    assert.deepEqual(replay.contacts(), hits);
    world.step(1 / 256);
    replay.step(1 / 256);
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
    checkProxyOrder(replay, "MP03", [[1, 0], [2, 0]]);
    checkProxyOrder(replay, "MD01", [[1, 0], [2, 0]]);
}

// Chrono runs the broadphase even before the first moving mesh is added.
// Its optimized tree determines which fixed leaf the mover encounters first.
for (const [count, neighbors] of [[2, [0, 1]], [3, [0, 2, 1]]]) {
    const world = await proxyScene(Array(count).fill(0), 0);
    const fixed = world.checkpoint();
    assert.ok(Buffer.from(fixed).includes("MT02"));
    world.restore(fixed);
    addSharp(world, { mesh: {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    } });
    const pending = world.checkpoint();
    assert.ok(Buffer.from(pending).includes("MT03"));
    world.restore(pending);
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", neighbors.map(id => [count, id]));
}

// Releasing a fixed mesh keeps its original proxy slots. Querying the
// optimized tree for new pairs would visit the two neighbors in reverse.
{
    const world = await proxyScene([0, 0, 0], 0);
    const fixed = world.checkpoint();
    assert.ok(Buffer.from(fixed).includes("MT02"));
    for (const flag of [undefined, null, 0, 1, "false"]) {
        assert.throws(() => world.setFixed(2, flag), RangeError);
    }
    assert.throws(() => world.setFixed(3, false), RangeError);
    assert.deepEqual(world.checkpoint(), fixed);
    world.restore(fixed);
    world.setFixed(2, false);
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", [[2, 1], [2, 0]]);

    const { exports: wasm } = await WebAssembly.instantiate(module);
    assert.equal(wasm.add_body(1, 0, 0, 0, false, 0), 0);
    assert.equal(wasm.body_set_fixed(0, 1), 1);
    for (const flag of [-1, 2, 256]) assert.equal(wasm.body_set_fixed(0, flag), 0);
    assert.equal(wasm.body_set_fixed(1, 0), 0);
    assert.equal(wasm.body_set_fixed(0, 0), 1);
}

// Fixed compounds keep dispatcher slots even while neither body can move.
// Child IDs encode the two face indices in ascending body ID order.
for (const count of [2, 3]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const mesh = {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]],
        triangles: [[0, 1, 2], [1, 3, 2]], sweepRadius: 1 / 32,
    };
    for (let i = 0; i < count; i++) {
        const id = addSharp(world, { mesh, position: [0, 0, i / 64], fixed: true });
        world.setCollisionEnvelope(id, 0);
    }
    function checkCompoundOrder(pairs, children = [3, 1, 2, 0]) {
        checkProxyOrder(world, "MD01", pairs);
        const bytes = Buffer.from(world.checkpoint());
        const at = bytes.indexOf("MD02");
        assert.ok(at >= 0);
        const expected = pairs.flatMap(([a, b]) => children.map(child => [a, b, child]));
        assert.equal(bytes.readUInt32LE(at + 4), expected.length);
        const slots = expected.map((_, i) => {
            const start = at + 8 + 9 * i;
            return [bytes.readUInt32LE(start), bytes.readUInt32LE(start + 4), bytes[start + 8]];
        });
        assert.deepEqual(slots, expected);
    }
    world.step(1 / 256);
    assert.equal(world.contacts().length, 0);
    if (count === 2) {
        checkCompoundOrder([[0, 1]]);
        world.setCollisionFilter(0, 0, 1);
        world.step(1 / 256);
        assert.equal(world.contacts().length, 0);
        assert.ok(Buffer.from(world.checkpoint()).includes("MB01"));
        // Bullet now dispatches body 1 first. Stored face IDs stay
        // relative to the original body IDs across checkpoint restores.
        checkCompoundOrder([[0, 1]], [3, 2, 1, 0]);
        world.setFixed(1, false);
        const xy = world.contacts().map(hit => hit.pointA.slice(0, 2));
        assert.deepEqual(xy, [[1, 1], [1, 0], [0, 1], [0, 0], [1, 0], [0, 1]]);
        world.step(1 / 256);
        checkCompoundOrder([[1, 0]], [3, 2, 1, 0]);
        continue;
    }
    checkCompoundOrder([[0, 1], [1, 2], [0, 2]]);
    world.setFixed(2, false);
    const released = [[0, 1], [2, 1], [2, 0]];
    checkCompoundOrder(released);
    const oneMoving = world.checkpoint();
    const checkHits = pairs => assert.deepEqual(world.contacts().map(h => [h.a, h.b]),
        pairs.flatMap(pair => Array(6).fill(pair)));
    checkHits([[2, 1], [2, 0]]);
    // Keep poses unchanged across the remaining C++ collision passes.
    world.setFixed(0, false);
    checkCompoundOrder([[0, 1], [2, 1], [2, 0]]);
    checkHits([[1, 0], [2, 1], [2, 0]]);
    world.setFixed(1, false);
    checkCompoundOrder([[1, 0], [2, 1], [2, 0]]);
    checkHits([[1, 0], [2, 1], [2, 0]]);
    world.restore(oneMoving);
    world.step(1 / 256);
    checkCompoundOrder(released);
}

// mesh-proxies.sh maskProbe. A zero-mask leaf still shapes the tree before
// the first collision, changing which support the moving triangle sees first.
for (const masked of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const mesh = {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    };
    function triangle(x, z = 0) {
        const id = addSharp(world, { mesh, position: [x, 0, z], fixed: z === 0 });
        world.setCollisionEnvelope(id, 0);
        return id;
    }
    if (masked) world.setCollisionFilter(triangle(1 / 8), 0, 0);
    const a = triangle(0);
    const b = triangle(1 / 8);
    const c = triangle(1 / 16, 1 / 64);
    const pairs = masked ? [[c, a], [c, b]] : [[c, b], [c, a]];
    const initial = world.checkpoint();
    const contacts = world.contacts();
    assert.deepEqual(contacts.map(hit => [hit.a, hit.b]), pairs);
    assert.ok(contacts.every(hit => hit.depth < 0));
    world.restore(initial);
    assert.deepEqual(world.contacts(), contacts);
    world.step(1 / 256);
    checkProxyOrder(world, "MP01", pairs);
}

// Rebinding support 1 changes the overlap cache even at exact tangency.
// Save each pending mask edit before the next broadphase pass consumes it.
{
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const mesh = {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    };
    for (let i = 0; i < 3; i++) {
        const id = addSharp(world, { mesh, position: [0, 0, i === 2 ? 1 / 16 : 0], fixed: i < 2 });
        world.setCollisionEnvelope(id, 0);
    }
    function checkPending(tag) {
        const pending = world.checkpoint();
        assert.ok(Buffer.from(pending).includes(tag));
        world.restore(pending);
        assert.deepEqual(world.checkpoint(), pending);
    }
    function checkConsumed(pairs) {
        checkProxyOrder(world, "MP01", pairs);
        const saved = Buffer.from(world.checkpoint());
        for (const tag of ["MF01", "MF02"]) assert.ok(!saved.includes(tag));
    }
    function checkTangent(pairs) {
        world.step(1 / 256);
        assert.equal(world.contacts().length, 0);
        checkConsumed(pairs);
    }
    function checkPenetrating(pairs) {
        // Each support contributes three witnesses in proxy order.
        world.setReferenceToWorld(2, { position: [0, 0, 3 / 64] });
        const contacts = world.contacts();
        assert.deepEqual(contacts.map(hit => [hit.a, hit.b]), pairs.flatMap(pair => Array(3).fill(pair)));
        assert.ok(contacts.every(hit => hit.depth === -1 / 64));
    }
    const original = [[2, 1], [2, 0]];
    const rebound = [[2, 0], [2, 1]];
    checkTangent(original);
    const initial = world.checkpoint();
    const fullMask = world.surfaceSettings(1).mask;
    for (const mask of [0, fullMask]) {
        world.setCollisionFilter(1, 0, mask);
        checkPending("MF01");
        assert.equal(world.surfaceSettings(1).mask, mask);
        checkTangent(mask === 0 ? [[2, 0]] : rebound);
    }
    checkPenetrating(rebound);

    // mesh-proxies.sh mask-edit-01, mask-edit-10 and mask-toggle. Final
    // filters alone cannot reconstruct the order of proxy reinsertions.
    for (const [edits, pairs] of [
        [[[0, 1], [1, 1]], rebound],
        [[[1, 1], [0, 1]], original],
        [[[1, 0], [1, fullMask]], rebound],
    ]) {
        world.restore(initial);
        for (const [id, mask] of edits) {
            world.setCollisionFilter(id, 0, mask);
            checkPending("MF02");
        }
        for (const [id, mask] of new Map(edits)) assert.equal(world.surfaceSettings(id).mask, mask);
        checkPenetrating(pairs);
        world.step(1 / 256);
        checkConsumed(pairs);
    }
}

// Unequal compounds use wide MD03 slots. Rebinding body 0 reverses the
// traversal, while the two packed face indices still follow body ID order.
for (const fan of [0, 1]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    for (let i = 0; i < 2; i++) {
        const vertices = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]];
        if (i === fan) vertices.push([0.5, 0.5, 0]);
        const triangles = i === fan ? [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]] : [[0, 1, 2], [1, 3, 2]];
        const mesh = { vertices, triangles, sweepRadius: 1 / 32 };
        const id = addSharp(world, { mesh, position: [0, 0, i / 64], fixed: true });
        world.setCollisionEnvelope(id, 0);
    }
    // C++ dispatcher slots as [fan face, square face], including empty slots.
    const fanFirst = [[3, 1], [2, 1], [1, 1], [0, 1], [3, 0], [2, 0], [1, 0], [0, 0]];
    const squareFirst = [[3, 1], [2, 1], [1, 1], [3, 0], [2, 0], [1, 0], [0, 1], [0, 0]];
    function checkSlots(pair, faces) {
        checkProxyOrder(world, "MD01", [pair]);
        const bytes = Buffer.from(world.checkpoint());
        const at = bytes.indexOf("MD03");
        assert.ok(at >= 0);
        assert.equal(bytes.readUInt32LE(at + 4), faces.length);
        for (const [i, ids] of faces.entries()) {
            const start = at + 8 + 16 * i;
            const slot = [0, 4, 12, 8].map(offset => bytes.readUInt32LE(start + offset));
            assert.deepEqual(slot, [...pair, ids[fan], ids[1 - fan]]);
        }
    }
    world.step(1 / 256);
    checkSlots([0, 1], fan === 0 ? fanFirst : squareFirst);
    world.setCollisionFilter(0, 0, 1);
    world.step(1 / 256);
    assert.equal(world.contacts().length, 0);
    const rebound = fan === 0 ? squareFirst : fanFirst;
    checkSlots([0, 1], rebound);
    world.setFixed(1, false);
    const hits = world.contacts();
    assert.ok(hits.every(h => h.a === 1 && h.b === 0 && h.depth === -3 / 64));
    assert.deepEqual(hits.map(h => h.pointA.slice(0, 2)), fan === 0
        ? [[1, 1], [1, 1], [0, 0], [0, 1], [0, 1], [1, 0], [0, 0], [1, 0]]
        : [[0, 1], [1, 1], [1, 0], [0.5, 0.5], [0, 1], [0, 0], [1, 0], [0.5, 0.5]]);
    world.step(1 / 256);
    checkSlots([1, 0], rebound);
}

// Same ordered C++ witnesses as scalar_fan_witnesses_follow_bullet_tree_order.
{
    const csv = await readFile(new URL("./mesh-primitive-order.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n").slice(1).map(row => row.split(","));
    assert.equal(rows.length, 32);
    for (let start = 0; start < rows.length; start += 4) {
        const [kind, offset, reverse] = rows[start];
        const mesh = {
            vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5 + Number(offset) / 32, 0.5, 0]],
            triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
        };
        const shape = kind === "box" ? { box: [0.5, 0.25, 0.375] } : { cylinder: [0.1875, 0.5] };
        const half = kind === "box" ? 0.1875 : 0.25;
        const bodies = [{ fixed: true, mesh }, { ...shape, mass: 2, position: [0.5, 0.5, half + 1 / 32 - 1 / 512] }];
        const world = await createSystem(module, [0, 0, 0]);
        world.setMeshContactMode("scalar");
        world.setJointSolver("bb-contact");
        world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
        for (const body of reverse === "1" ? bodies.reverse() : bodies) addSharp(world, body);
        const hits = world.contacts();
        assert.equal(hits.length, 4);
        for (const [i, h] of hits.entries()) {
            const expected = rows[start + i].slice(8).map(Number);
            const observed = [h.depth, ...h.pointA, ...h.pointB, ...h.normal];
            observed.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                `row ${start+i}, component ${j}: ${v} vs ${expected[j]}`));
        }
    }
}
