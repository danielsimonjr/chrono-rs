// node mesh-drop-wasm.mjs /path/to/wasm-runtime [one mesh-drop.sh mode]
// Write wasm.csv with one post-step state and all pre-step contacts per row.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const trio = /^--trio(-late|-floor|-append)?(-spin)?$/.exec(process.argv[3]);
const trioFloor = trio?.[1] === "-floor" || trio?.[1] === "-append";
const plateStack = /^--plate-stack(-crossing)?(-spin)?$/.exec(process.argv[3]);
const fanStack = plateStack ?? /^--fan-stack(-crossing)?(-spin)?$/.exec(process.argv[3]);
const interleaved = /^--interleaved(-spin)?$/.exec(process.argv[3]);
const mixedMode = interleaved ? "--mixed-late-gravity" + (interleaved[1] ?? "") : process.argv[3];
const mixed = /^--mixed(?:-late)?(-gravity)?(-spin)?$/.exec(mixedMode);
const lateMixed = mixed && mixed[0].startsWith("--mixed-late");
const stack = fanStack ?? trio ?? mixed ?? /^--stack(-gravity|-append)?(-spin)?$/.exec(process.argv[3]);
const plates = /^--plates(-offset)?(-spin)?$/.exec(process.argv[3]);
const impact = plates ?? /^--impact(-edge)?(-spin)?$/.exec(process.argv[3]);
const dual = /^--dual(-split|-append)?(-late)?$/.exec(process.argv[3]);
const fixedAppend = process.argv[3] === "--fixed-append";
const append = fixedAppend || dual?.[1] === "-append" || stack?.[1] === "-append";
const mode = fixedAppend || dual?.[1] ? "--split-floor" : dual ? undefined : process.argv[3];
// Narrow strip variants (floor sweep, plate sweep, shared envelope).
const edge = new Map([
    ["--edge-crossing", [1 / 32, 1 / 32, 0]],
    ["--edge-envelope", [1 / 32, 1 / 32, 1 / 128]],
    ["--bare-floor", [0, 1 / 32, 0]],
    ["--bare-plate", [1 / 32, 0, 0]],
    ["--bare-envelope", [0, 0, 1 / 128]],
    ["--bare-crossing", [0, 0, 0]],
]).get(mode);
// These strip edges align with the unrotated plate, including at zero yaw.
const yaw = new Map([
    ["--shallow-crossing", 1 / 1024],
    ["--micro-crossing", 1 / 1048576],
    ["--parallel-crossing", 0],
]).get(mode);
const tilt = mode === "--tilt";
const tiltedFan = mode === "--tilted-fan";
const doubleFan = tiltedFan || mode === "--double-fan";
const edgeCrossing = edge !== undefined || yaw !== undefined;
const plateCrossing = edgeCrossing || doubleFan || mode === "--plate-crossing";
const square = plateCrossing || tilt || mode === "--square";
const offsetFan = mode === "--offset-fan";
const fanBodies = /^--fan-bodies(-crossing)?(-reversed)?$/.exec(mode);
const crossing = plateCrossing || mode === "--crossing" || !!fanBodies?.[1];
const fan = (crossing && !edgeCrossing) || offsetFan || fanBodies !== null || mode === "--fan";
const splitFloor = /^--(split|wide|offset|raised)-(floor|reversed)$/.exec(mode);
const seam = fan || square || splitFloor !== null || mode === "--seam";
assert.equal(process.argv.length, seam || dual || impact || stack ? 4 : 3, "expected a runtime directory and one optional mesh-drop.sh mode");
const runtime = pathToFileURL(resolve(process.argv[2]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const module = await WebAssembly.compile(await readFile(new URL("chrono_rs.wasm", runtime)));
const dt = 1 / 256;
const freeStack = stack && !fanStack && stack[1] !== "-gravity" && !trioFloor && !append;
const gravity = [0, 0, impact || freeStack ? 0 : -9.81];
const world = await createSystem(module, gravity);
const mesh = (vertices, triangles = [[0, 1, 2]]) => ({ vertices, triangles });
const floor = {
    fixed: true,
    mesh: seam
        ? mesh([[0, 0, 0], [2, 0, 0], [0, 2, 0], [2, 2, 0]], [[0, 1, 2], [1, 3, 2]])
        : mesh([[0, 0, 0], [4, 0, 0], [0, 4, 0]]),
};
if (edgeCrossing) {
    const half = yaw !== undefined ? 0.125 : 0.0625;
    floor.mesh.vertices = [[0, 1 - half, 0], [2, 1 - half, 0], [0, 1 + half, 0], [2, 1 + half, 0]];
} else if (fan) {
    floor.mesh.vertices.push([offsetFan ? 1.015625 : 1, 1, 0]);
    const faces = [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
    if (offsetFan) [faces[2], faces[3]] = [faces[3], faces[2]];
    floor.mesh.triangles = faces;
}
const moving = {
    mass: 2, position: seam ? [crossing ? 0.5 : 0.875, 1, 0.125] : [0.75, 0.75, 0.125],
    mesh: square || plates
        ? mesh([[-0.25, -0.125, 0], [-0.25, 0.125, 0], [0.25, 0.125, 0], [0.25, -0.125, 0]],
            [[0, 1, 2], [0, 2, 3]])
        : mesh([[-0.25, -0.125, 0], [0, 0.25, 0], [0.25, -0.125, 0]]),
};

// In direct impacts both meshes are dynamic, including the lower one.
if (impact) {
    floor.fixed = false;
    floor.mass = moving.mass;
    if (plates) {
        floor.mesh = mesh([[-0.5, -0.25, 0], [0.5, -0.25, 0], [-0.5, 0.25, 0], [0.5, 0.25, 0]],
            [[0, 1, 2], [1, 3, 2]]);
    } else {
        floor.mesh = impact[1]
            ? mesh([[-0.25, 0.125, 0], [0, -0.25, 0], [0.25, 0.125, 0]])
            : mesh([[-0.5, -0.25, 0], [0.5, -0.25, 0], [0, 0.5, 0]]);
    }
    floor.position = [0, 0, -1 / 16];
    moving.position = [plates?.[1] ? 0.125 : 0, 0, 1 / 16];
}
if (stack) {
    const points = interleaved
        ? [[-2, 0, 0], [1.5, -2, 0], [1.5, 2, 0], [2, 0, 0]]
        : [[-1.25, -0.625, 0], [1.25, -0.625, 0], [-1.25, 0.625, 0], [1.25, 0.625, 0]];
    if (fanStack) {
        points.push([0, 0, 0]);
        floor.mesh = mesh(points, [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]]);
    } else if (mixed) {
        floor.mesh = mesh(points, [[0, 1, 2], [1, 3, 2]]);
    } else {
        floor.mesh = mesh([[-1, -0.5, 0], [1, -0.5, 0], [0, 1, 0]]);
    }
    const height = trio?.[1] === "-late" ? 0.1875 + 1 / 32 : 0.1875;
    moving.position = [0, 0, lateMixed ? 0.5 : height];
}
if (doubleFan) {
    moving.mesh.vertices.push([0, 0, 0]);
    moving.mesh.triangles = [[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
}

if (fixedAppend) moving.position[2] = 1 / 16;
const [floorSweep, plateSweep, envelope] = edge ?? [1 / 32, 1 / 32, 0];
floor.mesh.sweepRadius = floorSweep;
moving.mesh.sweepRadius = plateSweep;
// Keep the selected floor order when the moving body changes sides.
const floors = fanBodies ? floor.mesh.triangles.map(face => ({
    fixed: true,
    mesh: { ...mesh(face.map(i => floor.mesh.vertices[i])), sweepRadius: floorSweep },
})) : [floor];
if (fanBodies?.[2]) floors.reverse();
if (splitFloor) {
    floor.mesh.triangles = [[0, 1, 2]];
    const [, shape, order] = splitFloor;
    const z = shape === "raised" ? 1 / 64 : 0;
    const corner = { wide: [3, 2.5, z], offset: [2.25, 2, z] }[shape] ?? [2, 2, z];
    const upper = mesh([[2, 0, z], corner, [0, 2, z]]);
    upper.sweepRadius = floorSweep;
    floors.push({ fixed: true, mesh: upper });
    if (order === "reversed") floors.reverse();
}
function roundtrip(tag) {
    const saved = world.checkpoint();
    assert.ok(Buffer.from(saved).includes(tag));
    world.restore(saved);
    assert.deepEqual(world.checkpoint(), saved);
}
function addFloor(reverse = false) {
    const order = reverse ? [...floors].reverse() : floors;
    const ids = order.map(body => {
        const id = world.addBody(body);
        world.setCollisionEnvelope(id, envelope);
        return id;
    });
    return reverse ? ids.reverse() : ids;
}

const movers = dual ? [
    { ...moving, position: [0.5, 1.375, 0.125] },
    { ...moving, position: [1.25, 0.625, dual[2] ? 0.15625 : 0.125] },
] : [moving];
if (stack) {
    const middle = plateStack
        ? mesh([[-0.5, -0.25, 0], [-0.5, 0.25, 0], [0.5, 0.25, 0], [0.5, -0.25, 0]],
            [[0, 2, 1], [0, 3, 2]])
        : mesh([[-0.5, -0.25, 0], [0.5, -0.25, 0], [0, 0.5, 0]]);
    middle.sweepRadius = plateSweep;
    movers.unshift({ mass: 2, position: [0, 0, 0.09375], mesh: middle });
    if (fanStack?.[1]) {
        for (const body of movers) body.position[0] = -0.6875;
    }
}
if (trio) {
    // Release the stack base and optionally add a wider support below it.
    const lower = floors.pop();
    movers.unshift({ mass: 2, position: [0, 0, 0], mesh: lower.mesh });
    if (trioFloor) {
        const support = mesh([[-2, -1, 0], [2, -1, 0], [0, 2, 0]]);
        support.sweepRadius = floorSweep;
        floors.push({ fixed: true, position: [0, 0, -0.09375], mesh: support });
    }
}
const faceCounts = [...floors, ...movers].map(body => body.mesh.triangles.length);
const stackManifolds = faceCounts.slice(1).reduce((sum, n, i) => sum + n * faceCounts[i], 0);
const stackRestarts = interleaved ? [45, 50, 54, 100] : trio ? [10, 45, 125]
    : fanStack ? [10, 14, 100] : [10, lateMixed ? 45 : 22, 100];
const rows = [];
for (const friction of [0, 0.5]) {
    for (const reverse of [0, 1]) {
        world.reset(gravity);
        world.setJointSolver("bb-contact");
        world.setNsc({ friction, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
        world.setMeshContactMode("scalar");
        let ground;
        if (!reverse) ground = addFloor();
        // Reverse only the initial stack. The pending mover always joins last.
        const order = [...movers];
        const pending = append ? order.pop() : undefined;
        if (stack && reverse) order.reverse();
        const moverIds = order.map(body => world.addBody(body));
        if (stack && reverse) moverIds.reverse();
        if (reverse) ground = addFloor(fixedAppend);
        function initializeMover(id) {
            world.setCollisionEnvelope(id, envelope);
            world.setInertia(id, [1, 1, 1]);
            if (stack) {
                const level = moverIds.indexOf(id) + (trio ? 0 : 1);
                world.setVelocity(id, [interleaved ? 5 : fanStack?.[1] ? 1.375 : 0, 0, -level * 0.375]);
                if (level && stack[2]) world.setAngularVelocity(id, [0, 0, level === 1 ? 0.5 : -0.5]);
            } else if (impact) {
                const sign = id === ground[0] ? 1 : -1;
                world.setVelocity(id, [0, 0, sign * 0.375]);
                if (impact[2]) world.setAngularVelocity(id, [0, 0, sign * 0.5]);
            } else {
                world.setVelocity(id, [crossing ? 1 : 0.25, 0, 0]);
            }
        }
        for (const id of moverIds) initializeMover(id);
        if (impact) initializeMover(ground[0]);
        if (pending) {
            if (fixedAppend) {
                world.step(dt);
                roundtrip("MT02");
            } else {
                for (let step = 0; step < 32; step++) world.step(dt);
            }
            const added = world.addBody(pending);
            moverIds.push(added);
            initializeMover(added);
            // Preserve the partial tree before its first query with the new body.
            roundtrip("MT03");
        }
        const levels = [...ground, ...moverIds];
        const ids = impact ? levels : moverIds;
        const [id] = ids;
        if (yaw !== undefined) world.setOrientation(id, [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)]);
        if (tilt) world.setOrientation(id, [Math.cos(0.04), 0, Math.sin(0.04), 0]);
        if (tiltedFan) {
            // Compose the Y and X rotations in the same order as the C++ fixture.
            const cy = Math.cos(0.04), sy = Math.sin(0.04);
            const cx = Math.cos(0.06), sx = Math.sin(0.06);
            world.setOrientation(id, [cy * cx, cy * sx, sy * cx, -sy * sx]);
        }
        let touched = false;
        for (let step = 0; step < 256; step++) {
            if (fixedAppend && step === 100) world.restore(world.checkpoint());
            if (stack && stackRestarts.includes(step)) world.restore(world.checkpoint());
            if (impact && (step === 22 || step === 23 || step === 100)) world.restore(world.checkpoint());
            if ((dual || fanBodies) && (step === (crossing ? 12 : 24) || step === 100)) world.restore(world.checkpoint());
            if (step === 248 && splitFloor?.[1] === "offset") world.restore(world.checkpoint());
            const contacts = world.contacts();
            const before = ids.map(id => world.state(id).velocity);
            world.step(dt);
            const row = [friction, reverse, step];
            for (const [mover, id] of ids.entries()) {
                const { position, orientation, velocity, angularVelocity } = world.state(id);
                row.push(...position, ...orientation, ...velocity, ...angularVelocity);
                const { force } = world.contactLoad(id);
                for (let i = 0; i < 3; i++) {
                    const impulse = moving.mass * (velocity[i] - before[mover][i] - gravity[i] * dt);
                    assert.ok(Math.abs(impulse - dt * force[i]) < 1e-10);
                }
            }
            if (impact) {
                const [low, high] = ids.map(id => world.state(id).velocity);
                assert.ok(Math.hypot(...low.map((v, i) => v + high[i])) < 1e-10);
            }
            if (stack) {
                assert.ok(contacts.length <= 4 * stackManifolds);
                if (trio && !ground.length) {
                    const [a, b, c] = ids.map(id => world.state(id).velocity);
                    const residual = a.map((v, i) => v + b[i] + c[i] + (i === 2 ? 1.125 : 0));
                    assert.ok(Math.hypot(...residual) < 1e-10);
                }
                const forces = levels.map(id => world.contactLoad(id).force);
                const net = [0, 1, 2].map(i => forces.reduce((sum, force) => sum + force[i], 0));
                assert.ok(dt * Math.hypot(...net) < 1e-9);
            }
            row.push(contacts.length, world.contactSolveStats()?.iterations ?? 0);
            // Always report the floor witness first and the normal toward the moving body.
            for (const hit of contacts) {
                touched = true;
                // Chrono reports plane.GetAxisX(). SetFromAxisX normalizes the
                // collision normal again by multiplying by the reciprocal length.
                const [x, y, z] = hit.normal;
                const scale = 1 / Math.sqrt(x * x + y * y + z * z);
                const axis = hit.normal.map(component => component * scale);
                let onB = moverIds.includes(hit.b);
                if (stack || impact) {
                    const a = levels.indexOf(hit.a), b = levels.indexOf(hit.b);
                    assert.ok(a >= 0 && b >= 0 && Math.abs(a - b) === 1);
                    onB = a < b;
                    row.push(Math.min(a, b), Math.max(a, b));
                } else if (dual) {
                    const mover = ids.indexOf(onB ? hit.b : hit.a);
                    const floor = ground.indexOf(onB ? hit.a : hit.b);
                    assert.ok(mover >= 0 && floor >= 0);
                    row.push(mover, floor);
                }
                if (onB) row.push(hit.depth, ...hit.pointA, ...hit.pointB, ...axis);
                else row.push(hit.depth, ...hit.pointB, ...hit.pointA, ...axis.map(component => -component));
            }
            assert.equal(row.length, 5 + 13 * ids.length + (ids.length > 1 ? 12 : 10) * contacts.length);
            assert.ok(row.every(Number.isFinite));
            rows.push(row.join(","));
        }
        // Without sweep or envelope the two zero-thickness surfaces pass through.
        assert.equal(touched, mode !== "--bare-crossing", "unexpected mesh contact history");
    }
}
await writeFile("wasm.csv", rows.join("\n") + "\n");
