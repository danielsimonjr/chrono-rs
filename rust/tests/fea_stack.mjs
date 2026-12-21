// One or two deformable XYZ patches loaded against a stack of rigid triangles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const projection = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4, bounceThreshold: 1 / 256 };
const compliance = { normal: 1 / 32768, tangent: 1 / 65536, damping: 1 / 64 };
const settings = { ...projection, envelopes: [1 / 64, 1 / 128] };
const two = [
    { vertices: [[-2, -2, 0], [4, -2, 0], [-2, 4, 0]], faces,
        mass: 8, inertia: [2, 2, 2], position: [0, 0, -3 / 16] },
    { vertices: [[-1, -1, 0], [2, -1, 0], [-1, 2, 0]], faces, mass: 12, inertia: [4, 4, 4] },
];

const three = [
    { vertices: [[-3, -3, 0], [6, -3, 0], [-3, 6, 0]], faces,
        mass: 16, inertia: [8, 8, 8], position: [0, 0, -3 / 8] },
    ...two,
];

const compound = [
    { ...two[0], vertices: [[-3, -3, 0], [3, -3, 0], [-3, 3, 0], [3, 3, 0]], faces: [[0, 1, 2], [1, 3, 2]] },
    two[1],
];

const rotatingFloor = [{ ...compound[0], angularVelocity: [0, 0, 1 / 8] }, compound[1]];
const movingFloor = [{ ...compound[0], velocity: [1 / 8, 0, 0] }, compound[1]];

const compounds = [
    { ...compound[0], vertices: [[-3, -3, 0], [2.5, -3, 0], [-3, 2.5, 0], [2.5, 2.5, 0]] },
    { ...two[1], vertices: [[-1, -1.125, 0], [1.125, -1.125, 0], [-1, 1, 0], [1.125, 1, 0]],
        faces: [[0, 1, 3], [0, 3, 2]] },
];

const offsetSupports = [
    { ...compounds[0], position: [0, 0, -11 / 64] },
    { ...compounds[1], position: [0, 0, 1 / 64] },
];
// Each rigid body in insertion order, followed by the deformable surface.
const distinctMargins = [[1 / 8, 1 / 128], new Float64Array([1 / 16, 1 / 64]), [3 / 64, 1 / 256]];

const uniformMargins = count => [
    ...Array.from({ length: count }, () => [radii[0], settings.envelopes[0]]),
    [radii[1], settings.envelopes[1]],
];
// Only the bottom support masks out the middle support's family.
const stackFilters = [[1, 0x7ffb], new Uint16Array([2, 0x7fff]), [0, 0x7fff], [0, 0x7fff]];

// Patch 1 excludes only the upper support's family. It can still hit patch 0.
const patchFilters = [[0, 0x7fff], [1, 0x7fff], [0, 0x7fff], new Uint16Array([2, 0x7ffd])];

const patchMargins = [[3 / 32, 1 / 64], [3 / 32, 1 / 64], [3 / 128, 1 / 256], new Float64Array([5 / 128, 1 / 128])];
const patchMaterials = [
    { friction: 0.35, restitution: 0.25 },
    { friction: 0.35, restitution: 0.25 },
    { friction: 0.05, restitution: 0.6 },
    { friction: 0.5, restitution: 0.1 },
];

function livePatchFilters(step) {
    return step >= 17 && step < 27 ? [...patchFilters.slice(0, 3), [2, 0x7fff]] : patchFilters;
}

function liveFilters(step) {
    const blocked = (step >= 9 && step < 13) || (step >= 25 && step < 29);
    return blocked ? stackFilters : [[1, 0x7fff], ...stackFilters.slice(1)];
}

async function truss(self = false, height = 1 / 8, seam = false, cornerHeight = height) {
    const mesh = await createMesh(module);
    const points = [[0, 0, height], [1 / 4, 0, height], [0, 1 / 4, height]];
    if (seam) points.push([1 / 4, 1 / 4, cornerHeight]);
    if (self) points.push(...points.map(([x, y, z]) => [x + 1 / 32, y + 1 / 32, z + 1 / 16]));
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => {
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    return mesh;
}

function prescribedStep(mesh, scene) {
    if (scene.resistance && scene.linked) {
        return (step, bodies, faces, ...rest) =>
            mesh.stepRigidStackResistanceLinked(step, bodies, faces, [[0, 6]], ...rest);
    }
    if (scene.resistance) return mesh.stepRigidStackResistance;
    if (scene.cohesion) return mesh.stepRigidStackCohesive;
    if (scene.compliant) return mesh.stepRigidStackCompliant;
    return scene.kinematic ? mesh.stepRigidStackKinematic : mesh.stepRigidStackFixed;
}

function checkRollback(mesh, bodies, materials, faces, margins, filters, advance, scene) {
    const { fixed, kinematic } = scene;
    const upper = bodies.at(-1), lower = bodies.slice(0, -1);
    const quad = compounds[1];
    const ids = [...new Set(faces.flat())];
    const snapshot = () => [mesh.time, ...ids.map(i => mesh.node(i)), ...ids.map(i => mesh.bar(i)),
        ...(scene.linked ? [mesh.node(6)] : []),
        ...(scene.linked && !scene.pointMass ? [mesh.bar(3)] : []), bodies];
    const before = structuredClone(snapshot());
    if (scene.resistance && scene.linked) {
        for (const links of [null, [0, 6], [[0]], [[0, 0]], [[3, 7]], [[0, 6], [1, 8]], [[0, 1.5]]]) {
            assert.throws(() => mesh.stepRigidStackResistanceLinked(
                dt, bodies, faces, links, margins, materials, filters, fixed, projection), RangeError);
            assert.deepEqual(snapshot(), before);
        }
    }
    if (fixed || kinematic) {
        const operation = prescribedStep(mesh, scene);
        const reject = (flags, input = bodies) => {
            assert.throws(() => operation(
                dt, input, faces, margins, materials, filters, flags, projection), RangeError);
            assert.deepEqual(snapshot(), before);
        };
        for (const flags of [undefined, null, true, [], [true], [true, false, false],
            [1, false], [true, 0], [false, "true"], [null, false]]) reject(flags);
        for (const key of ["velocity", "angularVelocity"]) {
            if (kinematic || scene.compliant || scene.cohesion || scene.resistance) {
                reject(kinematic ?? fixed, [{ ...bodies[0], [key]: [0, Infinity, 0] }, upper]);
                continue;
            }
            reject(fixed, [{ ...bodies[0], [key]: [0, 0.01, 0] }, upper]);
            reject([false, true], [bodies[0], { ...upper, velocity: [0, 0, 0], angularVelocity: [0, 0, 0],
                [key]: [0.01, 0, 0] }]);
        }
    }
    if (filters) {
        const reject = (values, options = projection, step = dt) => {
            assert.throws(() => advance(step, bodies, faces, margins, materials, values, options), RangeError);
            assert.deepEqual(snapshot(), before);
        };
        if (scene.compliant || scene.cohesion || scene.resistance) {
            const keys = scene.cohesion ? ["cohesion"] : Object.keys(scene.resistance ?? compliance);
            for (const key of keys) {
                for (const i of materials.keys()) {
                    const invalid = materials.slice();
                    invalid[i] = { ...materials[i], [key]: -1 };
                    assert.throws(() => advance(dt, bodies, faces, margins, invalid, filters, projection), RangeError);
                    assert.deepEqual(snapshot(), before);
                }
            }
        }
        if (advance === mesh.stepRigidStackFaceMargins) {
            const rejectMargins = values => {
                assert.throws(() => advance(dt, bodies, faces, values, materials, filters, projection), RangeError);
                assert.deepEqual(snapshot(), before);
            };
            rejectMargins(margins.slice(0, -1));
            rejectMargins([...margins, margins[0]]);
            for (const invalid of [
                null, [0], [0, 0, 0], [-1, 0], [0, -1], [NaN, 0], [0, Infinity],
                [Number.MAX_VALUE, 0], [0, Number.MAX_VALUE], [0, "0"],
            ]) {
                for (const i of margins.keys()) {
                    const changed = margins.slice();
                    changed[i] = invalid;
                    rejectMargins(changed);
                }
            }
        }
        if (advance === mesh.stepRigidStackFaceMaterials || advance === mesh.stepRigidStackFaceMargins) {
            const rejectMaterials = values => {
                assert.throws(() => advance(dt, bodies, faces, margins, values, filters, projection), RangeError);
                assert.deepEqual(snapshot(), before);
            };
            rejectMaterials(materials.slice(0, -1));
            rejectMaterials([...materials, materials[0]]);
            for (const invalid of [
                null, { friction: 0.2 }, { restitution: 0.2 },
                { friction: -1, restitution: 0 }, { friction: NaN, restitution: 0 },
                { friction: 0, restitution: -1 }, { friction: 0, restitution: 1.1 },
                { friction: 0, restitution: Infinity }, { friction: 0, restitution: 0, extra: true },
            ]) {
                for (const i of materials.keys()) {
                    const changed = materials.slice();
                    changed[i] = invalid;
                    rejectMaterials(changed);
                }
            }
        }
        for (const invalid of [undefined, filters.slice(1), [...filters, [0, 0]], [1, 2, 3, 4]]) reject(invalid);
        for (const pair of [
            null, [0], [0, 1, 2], [-1, 0], [15, 0], [0.5, 1], [NaN, 1],
            [0, -1], [0, 32768], [0, 0.5], [0, Infinity], [0, "1"],
        ]) {
            for (let index = 0; index < filters.length; index++) {
                const changed = filters.slice();
                changed[index] = pair;
                reject(changed);
            }
        }
        for (const conflict of [{ envelopes: [0, 0] }, { envelopes: undefined }, { restitution: 0 }]) {
            reject(filters, conflict);
        }
        reject(filters, projection, Number.MAX_VALUE);
        return;
    }
    if (margins) {
        const [bottom, top, skin] = margins;
        const reject = (values, options = projection, step = dt) => {
            assert.throws(() => mesh.stepRigidStackWithMargins(step, bodies, faces, values, materials, options), RangeError);
            assert.deepEqual(snapshot(), before);
        };
        for (const invalid of [
            radii, [bottom, top], [...margins, skin], [bottom, null, skin],
            [bottom, [0.1], skin], [bottom, top, [0.1, 0, 0]],
            [[-1, 0], top, skin], [bottom, [0.1, -1], skin],
            [[NaN, 0], top, skin], [bottom, top, [0.1, Infinity]],
            [bottom, [Number.MAX_VALUE, 0], skin], [bottom, top, [0.1, Number.MAX_VALUE]],
            [bottom, [0, 0.1], [0, 0.1]], [[0, 0.1], top, [0, 0.1]],
        ]) reject(invalid);
        for (const conflict of [{ envelopes: [0, 0] }, { envelopes: undefined }, { restitution: 0 }]) {
            reject(margins, conflict);
        }
        reject(margins, projection, Number.MAX_VALUE);
        return;
    }
    for (const args of [
        [dt, [], faces, radii, materials.slice(-1)],
        [dt, [compound[0], ...lower.slice(1), { ...quad, faces: [[0, 1, 3], [0, 3, 4]] }], faces, radii, materials],
        [dt, [...lower, { ...quad, faces: [[0, 1, 2], [2, 1, 0]] }], faces, radii, materials],
        [dt, [...lower, { ...upper, mass: 0 }], faces, radii, materials],
        [dt, bodies, faces, radii, materials.slice(1)],
        [dt, bodies, faces, radii, materials, { restitution: 0 }],
        [Number.MAX_VALUE, bodies, faces, radii, materials, settings],
    ]) {
        assert.throws(() => advance(...args), RangeError);
        assert.deepEqual(snapshot(), before);
    }
}

// Accumulate a support's reported loads about its post-step center, including
// the opposite reactions on the two sides of the rigid pair.
function wrench(index, center, contacts, pairs) {
    const result = [0, 0, 0, 0, 0, 0];
    function add(point, force, sign) {
        const [x, y, z] = point.map((p, i) => p - center[i]);
        const [a, b, c] = force;
        const values = [a, b, c, y * c - z * b, z * a - x * c, x * b - y * a];
        values.forEach((v, i) => { result[i] += sign * v; });
    }
    for (const hit of contacts) if (hit.bodyIndex === index) add(hit.pointA, hit.force, -1);
    for (const hit of pairs) {
        if (hit.bodies[0] === index) add(hit.pointA, hit.force, -1);
        else if (hit.bodies[1] === index) add(hit.pointB, hit.force, 1);
    }
    return result;
}

async function replay(rows, initial, trial, scene) {
    const { self = false, seam = false, margins, filters, perFace = false, laws, faceMargins, fixed, kinematic } = scene;
    const friction = laws ? laws[0].friction : trial / 2, n = initial.length;
    const split = initial[0].faces.length > 1, splitTop = initial.at(-1).faces.length > 1;
    // The shared corners belong to the first triangle. The fourth corner
    // starts higher when its owner has a larger sweep radius.
    const mesh = await truss(self, faceMargins ? 15 / 128 : 1 / 8, seam, faceMargins ? 17 / 128 : 1 / 8);
    let advance = mesh.stepRigidStack;
    const prescribed = kinematic ?? fixed;
    const spin = initial[0].angularVelocity;
    if (scene.linked) {
        const added = mesh.addNode(mesh.node(0).position, false, scene.pointMass ?? 0);
        if (!scene.pointMass) {
            const anchor = mesh.addNode(mesh.node(3).position, true);
            mesh.addBar(added, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
        }
        assert.equal(added, 6);
        assert.equal(mesh.node(added).mass, 2);
    }
    if (prescribed) {
        const operation = prescribedStep(mesh, scene);
        advance = (step, input, skin, distances, surfaces, masks, options) =>
            operation(step, input, skin, distances, surfaces, masks, prescribed, options);
    } else if (scene.linked) {
        advance = (step, input, skin, ...rest) => mesh.stepRigidStackLinked(step, input, skin, [[0, 6]], ...rest);
    } else if (faceMargins) advance = mesh.stepRigidStackFaceMargins;
    else if (laws) advance = mesh.stepRigidStackFaceMaterials;
    else if (perFace) advance = mesh.stepRigidStackFaceFiltered;
    else if (filters) advance = mesh.stepRigidStackFiltered;
    else if (margins) advance = mesh.stepRigidStackWithMargins;
    const live = typeof filters === "function";
    const patches = seam ? [...faces, [1, 3, 2]] : self ? [...faces, [3, 4, 5]] : faces;
    const ids = [...new Set(patches.flat())];
    const start = 4 + 6 * ids.length;
    // The original one-body trace omits the interface ID.
    const header = n === 1 ? 0 : patches.length === 2 ? 2 : 1;
    const stride = header + 13 + (scene.resistance ? 3 : 0);
    const extra = scene.linked ? 9 : 0;
    const materials = laws ?? Array.from({ length: n + 1 }, () => ({
        friction, restitution: 0, ...(scene.compliant ? compliance : {}),
        ...(scene.cohesion ? { cohesion: scene.cohesion } : {}), ...scene.resistance,
    }));
    let bodies = structuredClone(initial);
    let pointMass = scene.pointMass;
    let pinnedNode = null;
    const counts = Array(n + patches.length).fill(0), loaded = counts.slice();
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1], end = start + stride * row[start - 1];
        const label = `${n} supports, ${patches.length} patches, mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 19 * n + extra, friction, step, dt * step]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }
        if (step === scene.relaxAt) {
            const nodes = Array.from({ length: 7 }, (_, i) => mesh.node(i));
            const bars = ids.map(i => mesh.bar(i));
            assert.notDeepEqual(mesh.referencePosition(0), nodes[0].position);
            assert.notEqual(nodes[6].velocity[2], 0);
            mesh.relax();
            assert.equal(mesh.time, (step - 1) * dt);
            nodes.forEach((node, i) => {
                assert.deepEqual(mesh.referencePosition(i), node.position);
                assert.deepEqual(mesh.node(i), { ...node, velocity: [0, 0, 0] });
            });
            // ChElementBar uses the new nodal references for force but the
            // original setup length for mass, strain and stress reporting.
            assert.notEqual(bars[0].length, 1);
            bars.forEach(({ length }, i) => {
                const bar = mesh.bar(i);
                assert.equal(bar.length, length);
                assert.equal(bar.restLength, 1);
                assert.equal(bar.mass, 4);
                assert.equal(bar.strain, length - 1);
                assert.equal(bar.stress, 400 * bar.strain);
                assert.ok(bar.force === 0);
            });
        }
        const edit = scene.positions?.[step] ?? scene.velocities?.[step];
        if (edit) {
            const [id, value] = edit;
            const field = scene.positions ? "position" : "velocity";
            const update = scene.positions ? mesh.setPosition : mesh.setVelocity;
            const previous = mesh.node(id);
            assert.throws(() => update(id, [NaN, 0, 0]), RangeError);
            assert.deepEqual(mesh.node(id), previous);
            update(id, value);
            assert.deepEqual(mesh.node(id), { ...previous, [field]: value });
            assert.equal(mesh.time, (step - 1) * dt);
            if (scene.positions) {
                // The fixed anchor stays at z = 9/8. Moving the free
                // endpoint changes the current length but not its reference.
                const bar = mesh.bar(id);
                assert.equal(bar.restLength, 1);
                assert.equal(bar.length, 9 / 8 - value[2]);
                assert.equal(bar.strain, bar.length - 1);
            }
        }
        if (scene.pin && (step === 9 || step === 25)) {
            const pin = step === 9;
            const retain = scene.pin === "retain";
            const setFixed = retain ? mesh.setFixedPreservingVelocity : mesh.setFixed;
            const previous = mesh.node(6);
            assert.throws(() => setFixed(6, Number(pin)), RangeError);
            assert.equal(mesh.isFixed(6), !pin);
            assert.deepEqual(mesh.node(6), previous);
            if (pin) assert.ok(Math.hypot(...previous.velocity) > 0, label);
            setFixed(6, pin);
            const expected = retain ? previous : { ...previous, velocity: [0, 0, 0] };
            pinnedNode = pin ? expected : null;
            assert.equal(mesh.isFixed(6), pin);
            assert.deepEqual(mesh.node(6), expected);
            assert.equal(mesh.time, (step - 1) * dt);
        }
        if (scene.liveMass?.[step] !== undefined) {
            // Changing inertia between solves preserves the incoming state.
            const previous = mesh.node(6);
            assert.throws(() => mesh.setPointMass(6, -1), RangeError);
            assert.deepEqual(mesh.node(6), previous);
            assert.equal(mesh.pointMass(6), pointMass);
            pointMass = scene.liveMass[step];
            mesh.setPointMass(6, pointMass);
            assert.deepEqual(mesh.node(6), { ...previous, mass: pointMass });
            assert.equal(mesh.time, (step - 1) * dt);
        }
        const lift = scene.cohesion && step > 48 ? 32 : 8;
        for (const id of ids) mesh.setLoad(id, step <= 32 ? [1, 0, self && id >= 3 ? -16 : -8] : [0, 0, lift]);
        const masks = live ? filters(step) : filters;
        const options = masks ? [masks, projection] : [margins ? projection : settings];
        if (step === 20) checkRollback(mesh, bodies, materials, patches, margins, masks, advance, scene);
        const before = structuredClone(bodies);
        const pointVelocity = scene.pointMass ? mesh.node(6).velocity : null;
        const { bodies: next, contacts, selfContacts, pairs, linkForces } =
            advance(dt, bodies, patches, margins ?? radii, materials, ...options);
        if (scene.linked) {
            // Node 6 shares node 0's initial position but carries no external
            // load. Chrono reports the coincidence force on the first node.
            const duplicate = mesh.node(6);
            const offset = end + 19 * n;
            assert.equal(linkForces.length, 1);
            compare(offset, [...duplicate.position, ...duplicate.velocity]);
            compare(offset + 6, linkForces[0], (scene.resistance || scene.pointMass) ? 5e-12 : 3e-12);
            if (scene.pointMass) {
                assert.equal(mesh.pointMass(6), pointMass);
                assert.equal(duplicate.mass, pointMass);
                if (scene.pin) assert.equal(mesh.isFixed(6), pinnedNode !== null);
                if (pinnedNode) {
                    // The pin carries the reaction. Even a retained nonzero
                    // velocity must not advance the position while pinned.
                    assert.ok(Math.hypot(...linkForces[0]) > 0, label);
                    assert.deepEqual(duplicate, pinnedNode);
                } else {
                    // Without a bar or pin the only impulse on this mass
                    // is the opposite link reaction, including on release.
                    duplicate.velocity.forEach((v, i) => {
                        const impulse = pointMass * (v - pointVelocity[i]);
                        assert.ok(Math.abs(impulse + dt * linkForces[0][i]) < 1e-13, label);
                    });
                }
            }
        }
        assert.deepEqual(bodies, before);
        assert.equal(mesh.time, row[2]);
        assert.equal(next.length, n);
        if (scene.positions && step >= 8 && step <= 13) {
            const atMovedCorner = contacts.some(hit => hit.pointB[0] > 0.2);
            assert.equal(atMovedCorner, step === 8 || step === 13, label);
        }
        if (scene.cohesion) {
            // The skin stays in tension for the weak lift. Stronger loading
            // breaks the bond seven steps before the witnesses disappear.
            assert.equal(contacts.length, step <= 55 ? 3 : 0, label);
            for (const hit of [...contacts, ...pairs]) {
                const normal = hit.force.reduce((sum, f, i) => sum + f * hit.normal[i], 0);
                const tangent = Math.hypot(...hit.force.map((f, i) => f - normal * hit.normal[i]));
                const capacity = normal + scene.cohesion / dt;
                assert.ok(capacity >= -1e-12 && tangent <= friction * capacity + 1e-12, label);
                const impulse = dt * normal;
                if (step <= 32) assert.ok(impulse > 0, label);
                else if (step <= 48) assert.ok(impulse < 0 && impulse >= -scene.cohesion, label);
                else if (contacts.includes(hit)) assert.equal(Math.hypot(...hit.force), 0, label);
            }
        }
        if (perFace) {
            const upperHits = contacts.filter(hit => hit.face[0] === patches[1][0]);
            assert.equal(upperHits.length, live && step >= 17 && step < 27 ? 2 : 0, label);
        } else if (live) {
            const blocked = (masks[0][1] & (1 << masks[1][0])) === 0;
            const bottom = pairs.filter(hit => hit.bodies[0] === 0);
            if (blocked) {
                assert.equal(bottom.length, 0, label);
                assert.deepEqual(next[0].velocity, before[0].velocity);
            } else if (step === 13 || step === 29) {
                assert.ok(bottom.length > 0, label);
            }
        } else if (filters && !laws) {
            // The heavy C++ reference can drift. The prescribed Wasm
            // translation uses exactly representable velocities and times.
            const v = initial[0].velocity ?? [0, 0, 0];
            assert.deepEqual(next[0].position, initial[0].position.map((p, j) => p + step * dt * v[j]));
            if (spin) {
                const halfAngle = step * dt * spin[2] / 2;
                const expected = [Math.cos(halfAngle), 0, 0, Math.sin(halfAngle)];
                next[0].rotation.forEach((q, j) => assert.ok(Math.abs(q - expected[j]) < 1e-14, label));
            } else {
                assert.deepEqual(next[0].rotation, [1, 0, 0, 0]);
            }
            assert.deepEqual(next[0].velocity, v);
            assert.deepEqual(next[0].angularVelocity, spin ?? [0, 0, 0]);
        }
        if (n === 1) assert.deepEqual(pairs, []);
        if (!self) assert.deepEqual(selfContacts, []);
        if (seam) {
            // Face 0 owns both shared corners even when face 1 has a larger sweep.
            const lastFull = faceMargins ? 42 : 43;
            let owners = [];
            if (step <= lastFull) owners = [0, 0, 0, 1];
            else if (step === lastFull + 1 && friction > 0) owners = faceMargins ? [0, 1] : [0];
            assert.deepEqual(contacts.map(hit => hit.face[0]), owners, label);
        }
        if (split) {
            const order = splitTop ? [[1, 1], [1, 0], [1, 0], [0, 0]] : [[1, 0], [1, 0], [0, 0]];
            assert.deepEqual(pairs.map(p => p.faces), order, label);
        }
        assert.equal(contacts.length + pairs.length + selfContacts.length, row[start - 1], label);
        for (const i of ids) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        }
        // Consume each list in the order reported by Chrono's shared solve.
        let rigid = 0, skin = 0, internal = 0;
        for (let base = start; base < end; base += stride) {
            const code = header ? row[base] : 1, patch = patches.length === 2 ? row[base + 1] : 0;
            const offset = base + header;
            const hit = code > n ? selfContacts[internal++] : code >= 2 ? pairs[rigid++] : contacts[skin++];
            assert.ok(hit, label);
            if (code > n) {
                assert.equal(patch, 1, label);
                assert.deepEqual([hit.first, hit.second], patches, label);
                if (!laws) assert.equal(hit.friction, friction);
            } else if (code >= 2) {
                assert.equal(patch, 0, label);
                // The reference numbers interfaces from the top down.
                assert.deepEqual(hit.bodies, [n - code, n - code + 1], label);
                // Recover the lower face from the reference witness. The
                // corners stay clear of its diagonal in both fixtures.
                const side = row[offset + 7] + row[offset + 8] + (splitTop ? 0.5 : 0);
                if (split) assert.ok(Math.abs(side) > 0.4, label);
                // Upper face 013 owns both endpoints of its shared diagonal.
                // Only corner 2 (negative X, positive Y) belongs to face 032.
                const corner2 = row[offset + 10] < 0 && row[offset + 11] > 0;
                assert.deepEqual(hit.faces, [Number(split && side > 0), Number(splitTop && corner2)], label);
            } else {
                assert.equal(code, 1, label);
                assert.equal(hit.bodyIndex, n - 1, label);
                const side = row[offset + 7] - row[offset + 8] - 1 / 8;
                if (splitTop) assert.ok(Math.abs(side) > 0.05, label);
                assert.equal(hit.rigidFace, Number(splitTop && side < 0), label);
                assert.deepEqual(hit.face, patches[patch], label);
            }
            if (laws) {
                // Chrono composes each interface from the lower float coefficient.
                const [a, b] = code > n ? [n, n + 1] : code === 1 ? [n - 1, n + patch] : hit.bodies;
                const mu = Math.fround(Math.min(laws[a].friction, laws[b].friction));
                if (code > n) assert.equal(hit.friction, mu);
                const normal = hit.force.reduce((v, f, i) => v + f * hit.normal[i], 0);
                const tangent = Math.hypot(...hit.force.map((f, i) => f - normal * hit.normal[i]));
                assert.ok(normal >= 0 && tangent <= mu * normal + 1e-12, label);
            }
            compare(offset, hit.force, 2e-12);
            compare(offset + 3, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            if (scene.resistance) {
                // Chrono reports XYZ contacts before the rigid resistance rows.
                assert.equal(code, rigid === 0 ? 1 : 2, label);
                compare(offset + 13, code === 1 ? [0, 0, 0] : hit.torque, 2e-12);
            }
            counts[code]++;
            if (Math.hypot(...hit.force) > 0) loaded[code]++;
        }
        for (const [i, body] of next.entries()) {
            const offset = end + 19 * i;
            const load = wrench(i, body.position, contacts, pairs);
            compare(offset, load, 2e-12);
            compare(offset + 6, [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity]);
            assert.deepEqual([body.vertices, body.faces, body.mass, body.inertia],
                [initial[i].vertices, initial[i].faces, initial[i].mass, initial[i].inertia]);
            // A prescribed support reports its load without gaining momentum.
            if (prescribed?.[i]) {
                // With friction the moving support briefly unloads at step 3.
                if (spin && friction > 0 && step === 1) assert.ok(load[5] < 0, label);
                if (kinematic && !spin && friction > 0 && step === 3) assert.equal(Math.hypot(...load), 0, label);
                else if (step <= 32) assert.ok(load[2] < 0, label);
                continue;
            }
            body.velocity.forEach((v, j) => {
                const impulse = body.mass * (v - (bodies[i].velocity?.[j] ?? 0));
                // The angular projection revises the reported normal multiplier
                // after the linear impulse update. Compare that discrepancy to
                // Chrono directly and keep the tangential balance checks.
                if (scene.resistance && j === 2) {
                    const vz = step === 1 ? 0 : rows[trial * 64 + step - 2].at(-4 - extra); // upper plate
                    const residual = body.mass * (row[offset + 15] - vz) - dt * row[offset + 2];
                    assert.ok(Math.abs(impulse - dt * load[j] - residual) < 1e-13, label);
                    if (step === 1) assert.ok(residual < -1e-4, label);
                } else assert.ok(Math.abs(impulse - dt * load[j]) < 1e-13, label);
            });
        }
        bodies = next;
    }
    if (seam && faceMargins) {
        assert.deepEqual(counts, [0, 170, 192, 0]);
        assert.deepEqual(loaded, [0, 115, 100, 0]);
    } else if (seam) {
        assert.deepEqual(counts, [0, 172 + trial, 192, 0]);
        assert.deepEqual(loaded, [0, 128, trial === 0 ? 172 : 101, 0]);
    } else if (faceMargins) {
        assert.deepEqual(counts, [0, 183, 192, 64]);
        assert.deepEqual(loaded, [0, 109, 104, 32]);
    } else if (laws) {
        assert.deepEqual(counts, [0, 178, 192, 64]);
        assert.deepEqual(loaded, [0, 105, 105, 32]);
    } else if (perFace && live) {
        assert.deepEqual(counts, [0, 146, 192, trial === 0 ? 64 : 85]);
        assert.deepEqual(loaded, trial === 0 ? [0, 90, 140, 32] : [0, 91, 105, 32]);
    } else if (perFace) {
        assert.deepEqual(counts, trial === 0 ? [0, 129, 192, 64] : [0, 123, 192, 97]);
        assert.deepEqual(loaded, trial === 0 ? [0, 96, 147, 32] : [0, 84, 106, 49]);
    } else if (self) {
        assert.deepEqual(counts, [0, 178, 192, 64]);
        assert.deepEqual(loaded, trial === 0 ? [0, 102, 142, 32] : [0, 103, 105, 33]);
    } else if (live) {
        assert.deepEqual(counts, [0, 135, 192, 168]);
        assert.deepEqual(loaded, trial === 0 ? [0, 96, 174, 167] : [0, 96, 151, 139]);
    } else if (kinematic) {
        assert.deepEqual(counts, [0, 138, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 123 : spin ? 137 : 109]);
    } else if (scene.resistance && scene.linked) {
        assert.deepEqual(counts, [0, 145, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 112 : 160]);
    } else if (scene.resistance) {
        assert.deepEqual(counts, [0, 138, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 111 : 161]);
    } else if (scene.cohesion) {
        assert.deepEqual(counts, [0, 165, 192]);
        assert.deepEqual(loaded, [0, 144, 192]);
    } else if (scene.compliant) {
        assert.deepEqual(counts, [0, 141, 192]);
        assert.deepEqual(loaded, [0, 96, 192]);
    } else if (fixed) {
        assert.deepEqual(counts, [0, 138, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 123 : 132]);
    } else if (filters) {
        assert.deepEqual(counts, [0, 132, 192, 0]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 160 : 102, 0]);
    } else if (margins) {
        assert.deepEqual(counts, [0, trial === 0 ? 150 : 153, 256]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 179 : 133]);
    } else if (splitTop) {
        assert.deepEqual(counts, [0, trial === 0 ? 153 : 154, 256]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 179 : 133]);
    } else if (split) {
        assert.deepEqual(counts, [0, 132, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 169 : 105]);
    } else if (scene.pin) {
        assert.deepEqual(counts, [0, scene.pin === "retain" ? 131 : 129, 192]);
        assert.deepEqual(loaded, [0, 72, trial === 0 ? 163 : 102]);
    } else if (scene.positions) {
        assert.deepEqual(counts, [0, 133, 192]);
        assert.deepEqual(loaded, trial === 0 ? [0, 89, 153] : [0, 90, 102]);
    } else if (scene.velocities) {
        assert.deepEqual(counts, [0, 136, 192]);
        assert.deepEqual(loaded, [0, 86, trial === 0 ? 160 : 102]);
    } else if (scene.liveMass) {
        assert.deepEqual(counts, [0, 135, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 135 : 103]);
    } else if (scene.relaxAt) {
        assert.deepEqual(counts, [0, trial === 0 ? 139 : 140, 192]);
        assert.deepEqual(loaded, [0, 72, trial === 0 ? 121 : 94]);
    } else if (scene.pointMass) {
        assert.deepEqual(counts, [0, 137, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 140 : 102]);
    } else if (scene.linked) {
        assert.deepEqual(counts, [0, 135, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 165 : 103]);
    } else if (n === 1) {
        assert.deepEqual(counts, [0, 129]);
        assert.deepEqual(loaded, [0, 96]);
    } else if (n === 2) {
        assert.deepEqual(counts, [0, 132, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 160 : 102]);
    } else {
        assert.deepEqual(counts, [0, 135, 192, 192]);
        assert.deepEqual(loaded, trial === 0 ? [0, 96, 170, 191] : [0, 96, 158, 168]);
    }
}

const surfaceSettings = {
    margins: patchMargins, filters: Array(4).fill([0, 0x7fff]), laws: patchMaterials, faceMargins: true,
};
for (const [file, initial, scene = {}] of [
    ["fea-bullet-mobile-envelope.csv", [{ ...two[1], mass: 8, inertia: [2, 2, 2] }]],
    ["fea-bullet-stack.csv", two],
    ["fea-bullet-stack-linked.csv", two, { linked: true }],
    ["fea-bullet-stack-point-mass.csv", two, { linked: true, pointMass: 2 }],
    ["fea-bullet-stack-relax.csv", two, { linked: true, pointMass: 2, relaxAt: 17 }],
    ["fea-bullet-stack-live-mass.csv", two, { linked: true, pointMass: 2, liveMass: { 9: 4, 25: 1 } }],
    ["fea-bullet-stack-velocity.csv", two, { linked: true, pointMass: 2, velocities: {
        1: [6, [1 / 64, 0, -1 / 64]],
        9: [6, [0, 1 / 64, -1 / 64]],
        25: [0, [1 / 64, 0, -1 / 64]],
    } }],
    ["fea-bullet-stack-position.csv", two, { linked: true, pointMass: 2, positions: {
        9: [1, [1 / 4, 0, 1 / 4]],
        13: [1, [1 / 4, 0, 1 / 8]],
    } }],
    ["fea-bullet-stack-pin.csv", two, { linked: true, pointMass: 2, pin: "stop" }],
    ["fea-bullet-stack-retain.csv", two, { linked: true, pointMass: 2, pin: "retain" }],
    ["fea-bullet-stack-three.csv", three],
    ["fea-bullet-stack-self.csv", two, { self: true }],
    ["fea-bullet-stack-seam.csv", two, { seam: true }],
    ["fea-bullet-stack-seam-margins.csv", two,
        { ...surfaceSettings, seam: true }],
    ["fea-bullet-stack-compound.csv", compound],
    ["fea-bullet-stack-fixed.csv", compound,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), fixed: [true, false] }],
    ["fea-bullet-stack-resistance.csv", compound,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), fixed: [true, false],
            resistance: { rolling: 1 / 32, spinning: 1 / 64 } }],
    ["fea-bullet-stack-resistance-linked.csv", compound,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), fixed: [true, false],
            resistance: { rolling: 1 / 32, spinning: 1 / 64 }, linked: true }],
    ["fea-bullet-stack-cohesion.csv", compound,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), fixed: [true, false], cohesion: 1 / 8 }],
    ["fea-bullet-stack-compliance.csv", compound,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), fixed: [true, false], compliant: true }],
    ["fea-bullet-stack-kinematic.csv", movingFloor,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), kinematic: [true, false] }],
    ["fea-bullet-stack-rotating.csv", rotatingFloor,
        { margins: uniformMargins(2), filters: Array(3).fill([0, 0x7fff]), kinematic: [true, false] }],
    ["fea-bullet-stack-compounds.csv", compounds],
    ["fea-bullet-stack-margins.csv", offsetSupports, { margins: distinctMargins }],
    ["fea-bullet-stack-filtered.csv", three, { margins: uniformMargins(3), filters: stackFilters }],
    ["fea-bullet-stack-live.csv", three, { margins: uniformMargins(3), filters: liveFilters }],
    ["fea-bullet-stack-faces.csv", two,
        { self: true, margins: uniformMargins(2), filters: patchFilters, perFace: true }],
    ["fea-bullet-stack-face-live.csv", two,
        { self: true, margins: uniformMargins(2), filters: livePatchFilters, perFace: true }],
    ["fea-bullet-stack-face-materials.csv", two,
        { self: true, margins: uniformMargins(2), filters: Array(4).fill([0, 0x7fff]), laws: patchMaterials }],
    ["fea-bullet-stack-face-margins.csv", two,
        { ...surfaceSettings, self: true }],
]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, scene.laws ? 64 : 128);
    for (let trial = 0; trial < rows.length / 64; trial++) await replay(rows, initial, trial, scene);
}

// A single driven plate can support the lower patch while the upper
// patch interacts only with the lower one. Veto each interface in turn.
{
    const mesh = await truss(true);
    const patches = [...faces, [3, 4, 5]];
    for (const id of patches.flat()) mesh.setLoad(id, [0, 0, id < 3 ? -8 : -16]);
    const filters = patchFilters.slice(1);
    const margins = [...uniformMargins(1), [1 / 32, 1 / 128]];
    const surfaces = Array(3).fill({ friction: 0, restitution: 0 });
    const velocity = [0, 0, 1 / 8];
    let bodies = [{ ...two[1], velocity }];
    for (const [step, blocked] of ["none", "plate", "self", "none"].entries()) {
        const masks = filters.map(pair => Array.from(pair));
        if (blocked === "plate") masks[0][1] &= ~(1 << masks[1][0]);
        if (blocked === "self") masks[2][1] &= ~(1 << masks[1][0]);
        const result = mesh.stepRigidStackKinematic(
            dt, bodies, patches, margins, surfaces, masks, [true], projection);
        assert.deepEqual(result.pairs, []);
        assert.equal(result.contacts.length, blocked === "plate" ? 0 : 3);
        for (const hit of result.contacts) {
            assert.equal(hit.bodyIndex, 0);
            assert.deepEqual(hit.face, patches[0]);
        }
        assert.equal(result.selfContacts.length, blocked === "self" ? 0 : 1);
        for (const hit of result.selfContacts) assert.deepEqual([hit.first, hit.second], patches);
        bodies = result.bodies;
        assert.equal(bodies.length, 1);
        assert.deepEqual(bodies[0].velocity, velocity);
        assert.deepEqual(bodies[0].position, [0, 0, (step + 1) * dt / 8]);
    }
}

// Either side of a patch pair can suppress self-contact independently
// of the lower patch's contacts with the upper support.
for (const excluded of [0, 1]) {
    const mesh = await truss(true);
    const patches = [...faces, [3, 4, 5]];
    const materials = Array(3).fill({ friction: 0, restitution: 0 });
    const masks = patchFilters.map(pair => Array.from(pair));
    masks[2 + excluded][1] &= ~(1 << masks[3 - excluded][0]);
    const step = (bodies, filters) =>
        mesh.stepRigidStackFaceFiltered(dt, bodies, patches, uniformMargins(2), materials, filters, projection);
    const blocked = step(two, masks);
    assert.deepEqual(blocked.selfContacts, []);
    assert.equal(blocked.contacts.length, 3);
    const restored = step(blocked.bodies, patchFilters);
    assert.equal(restored.selfContacts.length, 1);
    assert.equal(restored.contacts.length, 3);
}

// At step 45 the upper support and patch still have three cached
// contacts but would generate none in a fresh query. Changing either
// endpoint must invalidate them, even if eligibility stays the same.
// Changes to the bottom support must leave those contacts untouched.
for (const index of [0, 1, 2]) {
    for (const changeFamily of [false, true]) {
        const mesh = await truss();
        let bodies = structuredClone(compounds);
        const materials = Array(3).fill({ friction: 0.5, restitution: 0 });
        const masks = [[0, 0x7fff], [1, 0x7fff], [14, 0x7fff]];
        const margins = uniformMargins(2);
        for (let step = 1; step <= 45; step++) {
            for (const id of faces[0]) mesh.setLoad(id, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
            if (step === 45) {
                masks[index] = changeFamily ? [3, 0x7fff] : [masks[index][0], 0x7ff7];
            }
            const result = mesh.stepRigidStackFiltered(dt, bodies, faces, margins, materials, masks, projection);
            if (step === 45) {
                assert.equal(result.contacts.length, index === 0 ? 3 : 0);
                assert.equal(result.pairs.length, 4);
            }
            bodies = result.bodies;
        }
    }
}

// Changing only the skin mask suppresses rigid and self contacts, then
// restores both on the same mesh without disturbing the rigid pair.
{
    const mesh = await truss(true);
    const patches = [...faces, [3, 4, 5]];
    const materials = Array(3).fill({ friction: 0, restitution: 0 });
    const step = (bodies, mask) => mesh.stepRigidStackFiltered(dt, bodies, patches,
        uniformMargins(2), materials, [[0, 0x7fff], [0, 0x7fff], [14, mask]], projection);
    const disabled = step(two, 0);
    assert.deepEqual(disabled.contacts, []);
    assert.deepEqual(disabled.selfContacts, []);
    assert.equal(disabled.pairs.length, 3);
    const rigidOnly = step(disabled.bodies, 1);
    assert.equal(rigidOnly.contacts.length, 3);
    assert.deepEqual(rigidOnly.selfContacts, []);
    const enabled = step(rigidOnly.bodies, 0x7fff);
    assert.equal(enabled.contacts.length, 3);
    assert.equal(enabled.selfContacts.length, 1);
    assert.equal(enabled.pairs.length, 3);
}

// A radius may vanish on either side while the opposing surface is swept.
for (const margins of [[[0, 0], [0, 0], [1 / 32, 0]], [[1 / 32, 0], [1 / 32, 0], [0, 0]]]) {
    const free = await truss();
    const materials = Array(3).fill({ friction: 0, restitution: 0 });
    const result = free.stepRigidStackWithMargins(dt, two, faces, margins, materials);
    assert.deepEqual([...result.contacts, ...result.pairs, ...result.selfContacts], []);
    assert.equal(free.time, dt);
}

// A full 256-body scene has 32,640 possible rigid pairs, but only the
// two nearby plates touch. The middle bodies do not consume solver rows.
const mesh = await truss();
const material = { friction: 0, restitution: 0 };
const separated = Array.from({ length: 254 }, (_, i) => ({ ...two[0], position: [0, 0, -2 - i] }));
const run = bodies => mesh.stepRigidStack(dt, bodies, faces, radii, Array(bodies.length + 1).fill(material), settings);
const state = () => [mesh.time, ...faces[0].map(i => mesh.node(i))];
const before = state();
assert.throws(() => run([two[0], ...separated, separated[0], two[1]]), RangeError);
assert.deepEqual(state(), before);
const largest = run([two[0], ...separated, two[1]]);
assert.equal(largest.bodies.length, 256);
assert.deepEqual(largest.pairs.map(p => p.bodies), [[0, 255], [0, 255], [0, 255]]);
assert.deepEqual(largest.contacts.map(c => c.bodyIndex), [255, 255, 255]);
assert.equal(mesh.time, dt);

// Repeat the first impact with the compound below a lower-index body.
// A distant body makes the compound's index independent of the contact.
for (const slot of [1, 2]) {
    const stack = await truss();
    for (const id of faces[0]) stack.setLoad(id, [1, 0, -8]);
    const bodies = [compound[1], separated[0], separated[1]];
    bodies[slot] = compound[0];
    const result = stack.stepRigidStack(dt, bodies, faces, radii, Array(4).fill(material), settings);
    assert.deepEqual(result.contacts.map(hit => hit.bodyIndex), [0, 0, 0]);
    assert.equal(result.pairs.length, 3);
    for (const hit of result.pairs) {
        assert.deepEqual(hit.bodies, [0, slot]);
        assert.deepEqual(hit.faces, [0, Number(hit.pointB[0] + hit.pointB[1] > 0)]);
        assert.ok(hit.normal[2] < 0 && hit.force[2] < 0);
    }
    const impulse = dt * result.pairs.reduce((sum, hit) => sum + hit.force[2], 0);
    const bottom = result.bodies[slot];
    assert.ok(Math.abs(bottom.mass * bottom.velocity[2] - impulse) < 1e-13);
    assert.deepEqual(result.bodies[3 - slot].velocity, [0, 0, 0]);
}

// Each layer is a disconnected triangle. The smaller panel is wholly
// inside the larger one's projection, giving exactly three points per
// layer pair when the panels are close. Neither panel touches the skin.
function layeredPanel(template, count, z) {
    const vertices = [], triangles = [];
    for (let i = 0; i < count; i++) {
        const base = vertices.length;
        triangles.push([base, base + 1, base + 2]);
        for (const [x, y] of template.vertices) vertices.push([x, y, i / 32768]);
    }
    return { ...template, vertices, faces: triangles, position: [0, 0, z] };
}
const layeredPair = count => [layeredPanel(two[0], count, -4), layeredPanel(two[1], count, -4 + 1 / 8)];
const dense = layeredPair(106);
const apart = run([dense[0], { ...dense[1], position: [0, 0, -2] }]);
assert.deepEqual([apart.pairs, apart.contacts], [[], []]);
const filtered = mesh.stepRigidStackFiltered(dt, dense, faces, uniformMargins(2), Array(3).fill(material),
    [[1, 0x7fff], [2, 0x7ffd], [0, 0x7fff]], projection);
assert.deepEqual([filtered.pairs, filtered.contacts], [[], []]);

// 106² × 3 points × 3 rows = 101,124 rows. Without the family veto,
// the very same geometry must fail atomically.
const saved = state();
assert.throws(() => run(dense), RangeError);
assert.deepEqual(state(), saved);

// 75² × 3 points need 50,625 sliding rows or 101,250 resistance rows.
// Calling the resistance API with zero coefficients keeps sliding triples.
const panels = layeredPair(75);
const withRolling = rolling => mesh.stepRigidStackResistance(
    dt, panels, faces, uniformMargins(2), Array(3).fill({ ...material, rolling }),
    Array(3).fill([0, 0x7fff]), [false, false], { maxIterations: 1 });
assert.throws(() => withRolling(1 / 32), RangeError);
assert.deepEqual(state(), saved);
const withinBudget = withRolling(0);
assert.equal(withinBudget.pairs.length, 75 * 75 * 3);
assert.deepEqual(withinBudget.contacts, []);
assert.equal(mesh.time, saved[0] + dt);

// The incoming arm has zero X component. Translation moves the center
// by dt before restitution samples the speed at that same world point.
function twistImpact(mesh, spin, reverse, options, compliant = false) {
    const floor = { vertices: two[1].vertices, faces, mass: 8, inertia: [2, 3, 4],
        velocity: [1, 0, 1 / 4], angularVelocity: [0, spin, 0] };
    const tip = { vertices: [[0, 0, 0], [1, 0, 1], [0, 1, 1]], faces,
        mass: 8, inertia: [2, 3, 4], position: [0, 0, 1 / 8 - (compliant ? 1 / 1024 : 0)] };
    const law = compliant
        ? { friction: 0.5, restitution: 0, ...compliance }
        : { friction: 0, restitution: 0.5 };
    const step = compliant ? mesh.stepRigidStackCompliant : mesh.stepRigidStackKinematic;
    return step(
        dt, reverse ? [tip, floor] : [floor, tip], [], Array(2).fill([1 / 16, 1 / 128]),
        Array(2).fill(law), Array(2).fill([0, 0x7fff]),
        [!reverse, reverse], { ...options, bounceThreshold: 0 });
}

for (const spin of [-1, 1]) {
    const impact = twistImpact(await createMesh(module), spin, false);
    assert.equal(impact.pairs.length, 1);
    const expected = 0.25 + 0.5 * (0.25 + spin * dt);
    assert.ok(Math.abs(impact.bodies[1].velocity[2] - expected) < 1e-12);
}

function checkImpact(filename, row, impact) {
    const [input, reverse, count] = row;
    const { bodies, pairs, contacts, selfContacts } = impact;
    assert.deepEqual([pairs.length, contacts.length, selfContacts.length], [count, 0, 0]);
    const [pair] = pairs;
    assert.deepEqual(pair.bodies, [0, 1]);
    const oriented = v => reverse ? v.map(x => -x) : v;
    const points = [pair.pointA, pair.pointB];
    const actual = [...oriented(pair.force), pair.distance, ...oriented(pair.normal),
        ...points[reverse], ...points[1 - reverse]];
    for (const id of [reverse, 1 - reverse]) {
        const body = bodies[id];
        actual.push(...wrench(id, body.position, contacts, pairs), ...body.position,
            ...body.rotation, ...body.velocity, ...body.angularVelocity);
    }
    // ChContactContainer::SumAllContactForces reports only the force moment
    // in each body wrench. Compare the direct couple separately.
    if (row.length === 57) actual.push(...oriented(pair.torque));
    assert.equal(row.length, 3 + actual.length);
    actual.forEach((value, j) => assert.ok(Math.abs(value - row[j + 3]) < 2e-12,
        `${filename} input ${input}, reverse ${reverse}, field ${j + 3}: ${value} vs ${row[j + 3]}`));
}

// Compare the four-sweep C++ result in both insertion orders.
for (const [filename, compliant] of [["fea-bullet-twist.csv", false], ["fea-bullet-compliant.csv", true]]) {
    const csv = await readFile(new URL(filename, import.meta.url), "utf8");
    const trials = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(trials.length, 4);
    for (const [i, row] of trials.entries()) {
        const [spin, reverse, count] = row;
        assert.deepEqual([spin, reverse, count], [i < 2 ? -1 : 1, i % 2, 1]);
        const impact = twistImpact(await createMesh(module), spin, Boolean(reverse), projection, compliant);
        checkImpact(filename, row, impact);
    }
}

// Chrono can reuse the three compliance terms from the preceding contact.
// Compare with an explicit clear at the same pose and velocity. The Wasm
// API exposes forces and witnesses, while CFM columns are oracle diagnostics.
const reuseCsv = await readFile(new URL("fea-bullet-reuse.csv", import.meta.url), "utf8");
const reuseRows = reuseCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(reuseRows.length, 16);
for (const [i, row] of reuseRows.entries()) {
    const [spin, reverse, clear, bounce] = row;
    assert.equal(row.length, 17);
    assert.deepEqual(row.slice(0, 4), [i < 8 ? -1 : 1, (i >> 2) & 1, i & 1, (i >> 1) & 1]);
    const cfm = row.slice(4, 7);
    assert.ok(cfm.every(value => value > 0));
    assert.deepEqual(row.slice(7, 10), clear ? [0, 0, 0] : cfm);

    const mesh = await createMesh(module);
    const first = twistImpact(mesh, spin, Boolean(reverse), projection, true);
    if (clear) mesh.clearRigidHistory();
    const bodies = first.bodies.slice();
    const tip = 1 - reverse;
    if (bounce) bodies[tip] = { ...bodies[tip], velocity: [0, 0, -1] };
    const law = bounce
        ? { friction: 0.5, restitution: 0.5, ...compliance }
        : { friction: 0.5, restitution: 0, normal: 0, tangent: 0, damping: compliance.damping };
    const second = mesh.stepRigidStackCompliant(
        dt, bodies, [], Array(2).fill([1 / 16, 1 / 128]), Array(2).fill(law),
        Array(2).fill([0, 0x7fff]), [!reverse, Boolean(reverse)], { ...projection, bounceThreshold: 0 });
    const tipForce = ({ pairs }) => {
        assert.equal(pairs.length, 1);
        assert.deepEqual(pairs[0].bodies, [0, 1]);
        return pairs[0].force.map(value => reverse ? -value : value);
    };
    const forces = [...tipForce(first), ...tipForce(second)];
    assert.ok(Math.abs(second.pairs[0].distance - row[10]) < 1e-13);
    forces.forEach((value, j) => assert.ok(Math.abs(value - row[j + 11]) < 2e-12,
        `reuse trial ${i}, field ${j + 11}: ${value} vs ${row[j + 11]}`));
}

// A positive gap inside the collision envelope can still carry tension.
// At the higher separation speed the bond breaks and transmits no force.
const cohesiveFile = "fea-bullet-cohesive.csv";
const cohesiveCsv = await readFile(new URL(cohesiveFile, import.meta.url), "utf8");
const cohesiveRows = cohesiveCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(cohesiveRows.length, 8);
for (const [i, row] of cohesiveRows.entries()) {
    const tolerance = i < 4 ? 0 : 1e-12;
    const [speed, reverse, count] = row;
    assert.deepEqual([speed, reverse, count], [i % 4 < 2 ? 1 / 64 : 1 / 16, i % 2, 1]);
    const mesh = await createMesh(module);
    const floor = { vertices: two[1].vertices, faces, mass: 1e24, inertia: [1e24, 1e24, 1e24] };
    const tip = { vertices: [[0, 0, 0], [1, 0, 1], [0, 1, 1]], faces,
        mass: 8, inertia: [2, 3, 4], position: [0, 0, 1 / 8 + 1 / 1024], velocity: [0, 0, speed] };
    const bodies = reverse ? [tip, floor] : [floor, tip];
    const law = { friction: 0.5, restitution: 0, cohesion: 0.25 };
    const step = materials => mesh.stepRigidStackCohesive(
        dt, bodies, [], Array(2).fill([1 / 16, 1 / 128]), materials, Array(2).fill([0, 0x7fff]),
        [!reverse, Boolean(reverse)], { ...projection, bounceThreshold: 0, tolerance });
    const before = structuredClone(bodies);
    for (const cohesion of [-0.01, NaN, Infinity, null, "0.25"]) {
        const invalid = { ...law, cohesion };
        assert.throws(() => step([invalid, law]), RangeError);
        assert.throws(() => step([law, invalid]), RangeError);
    }
    assert.equal(mesh.time, 0);
    assert.deepEqual(bodies, before);
    const impact = step([law, law]);
    checkImpact(cohesiveFile, row, impact);
    const [pair] = impact.pairs;
    assert.equal(pair.distance, 1 / 1024);
    const tension = (reverse ? 1 : -1) * pair.force[2] * dt;
    if (speed === 1 / 64) {
        assert.ok(tension > 0 && tension < law.cohesion);
    } else {
        assert.equal(Math.abs(tension), 0);
        assert.equal(impact.bodies[1 - reverse].velocity[2], speed);
    }
}

// Resistance adds a direct world-space couple on B, separate from the
// moment of the force about the body's post-step center.
const resistanceFile = "fea-bullet-resistance.csv";
const resistanceCsv = await readFile(new URL(resistanceFile, import.meta.url), "utf8");
const resistanceRows = resistanceCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(resistanceRows.length, 10);
for (const [i, row] of resistanceRows.entries()) {
    const [trial, reverse, count] = row;
    assert.equal(row.length, 57);
    assert.deepEqual([trial, reverse, count], [Math.floor(i / 2), i % 2, 1]);
    const mesh = await createMesh(module);
    const floor = { vertices: two[1].vertices, faces, mass: 8, inertia: [2, 3, 4] };
    const tip = { vertices: [[0, 0, 0], [1, 0, 1], [0, 1, 1]], faces,
        mass: 8, inertia: [2, 3, 4], position: [0, 0, 1 / 8 - 1 / 1024],
        velocity: [1 / 8, 0, -1 / 4], angularVelocity: trial === 2 ? [0.001, -0.002, 0.003] : [1, -2, 3] };
    const bodies = reverse ? [tip, floor] : [floor, tip];
    const law = { friction: 0.5, restitution: 0, rolling: trial === 4 ? 0 : 1 / 32, spinning: trial === 3 ? 0 : 1 / 64,
        ...(trial === 1 ? { ...compliance, rollingCompliance: 1 / 131072, spinningCompliance: 1 / 262144 } : {}) };
    const step = materials => mesh.stepRigidStackResistance(
        dt, bodies, [], Array(2).fill([1 / 16, 1 / 128]), materials, Array(2).fill([0, 0x7fff]),
        [!reverse, Boolean(reverse)], { ...projection, bounceThreshold: 0, tolerance: 0 });
    for (const key of ["rolling", "spinning", "rollingCompliance", "spinningCompliance"]) {
        for (const value of [-1, NaN, Infinity, null, "0"]) {
            const invalid = { ...law, [key]: value };
            assert.throws(() => step([invalid, law]), RangeError);
            assert.throws(() => step([law, invalid]), RangeError);
        }
    }
    assert.equal(mesh.time, 0);
    const impact = step([law, law]);
    checkImpact(resistanceFile, row, impact);
}

// Nodes 6 and 7 coincide with skin nodes 0 and 1. Apply the loads only
// to the extra nodes, so they must pass through the links to reach the plate.
async function linkedPatch() {
    const mesh = await truss();
    for (const i of [0, 1]) {
        const id = mesh.addNode(mesh.node(i).position);
        mesh.addBar(id, 3 + i, { area: 0.25, density: 16, young: 400 });
    }
    mesh.setLoad(6, [4, 0, -12]);
    mesh.setLoad(7, [0, 6, 0]);
    return mesh;
}

{
    const plate = [{ ...two[1], mass: 8 }];
    const materials = [material, material];
    const options = { ...settings, stabilization: 0, maxIterations: 100 };
    const snapshot = m => [m.time, ...Array.from({ length: 8 }, (_, i) => m.node(i))];
    const check = (actual, expected) => {
        assert.equal(actual.length, 3);
        actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, `${actual} vs ${expected}`));
    };
    const step = (m, bodies, links) => m.stepRigidStackLinked(dt, bodies, faces, links, radii, materials, options);

    // An empty link list preserves the ordinary stack result and node state.
    const plain = await linkedPatch(), empty = await linkedPatch();
    const ordinary = plain.stepRigidStack(dt, plate, faces, radii, materials, options);
    assert.deepEqual(step(empty, plate, []), { ...ordinary, linkForces: [] });
    assert.deepEqual(snapshot(empty), snapshot(plain));

    const links = [[0, 6], new Uint32Array([1, 7])];
    const linked = await linkedPatch(), reversed = await linkedPatch();
    const result = step(linked, plate, links);
    const opposite = step(reversed, plate, [[6, 0], [7, 1]]);
    assert.equal(result.linkForces.length, 2);
    // Each tied pair shares horizontal load equally. The 12 N normal
    // load accelerates the central pair (2 kg each) and 8 kg plate at
    // -1 m/s². The other two skin corners separate without an impulse.
    check(result.linkForces[0], [2, 0, -10]);
    check(result.linkForces[1], [0, 3, 0]);
    check(result.bodies[0].velocity, [0, 0, -dt]);
    for (const i of [0, 6]) check(linked.node(i).velocity, [dt, 0, -dt]);
    for (const i of [1, 7]) check(linked.node(i).velocity, [0, 1.5 * dt, 0]);
    assert.equal(result.contacts.length, 3);
    for (const { pointB: [x, y], force } of result.contacts) {
        check(force, [0, 0, x === 0 && y === 0 ? 8 : 0]);
    }
    result.linkForces.forEach((f, i) => check(opposite.linkForces[i], f.map(x => -x)));
    assert.deepEqual(snapshot(linked), snapshot(reversed));

    const saved = snapshot(linked);
    for (const invalid of [null, [0, 6], [[0]], [[0, 6, 7]], [[0, 0]], [[3, 4]], [[0, -1]],
        [[0, 0.5]], [[0, 6], [1, 8]], [[0, 2 ** 32]]]) {
        assert.throws(() => step(linked, result.bodies, invalid), RangeError);
        assert.deepEqual(snapshot(linked), saved);
    }
    // A failed call with live contact history cannot change the next solve.
    assert.deepEqual(step(linked, result.bodies, links), step(reversed, opposite.bodies, links));
    assert.deepEqual(snapshot(linked), snapshot(reversed));
}
