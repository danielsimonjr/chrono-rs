// Compare gear and clearance values at ASCII precision. Other targets fit six significant digits up to roundoff.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const wasm = await readFile(process.argv[2]);
const s = await createSystem(wasm, [0, 0, 0]);
s.addBody({});
s.addBody({});
const initial = [-0.5, 0.25, 0, 0.5, 0.5, 0.5, 0.5, 1, -0.25, 0.5, 0.5, -0.5, -0.5, -0.5];
const x = initial.slice();
const v = Array(12).fill(0);
s.stateScatter(x, v, 0);
const pivot = [0.25, -0.5, 0.125], axis = [1, 0, 0];
const slide = s.addRevoluteTranslational(0, 1, {
    pivot, axis, point: [0.25, 0.5, 0.625], directionX: [0, 1, 0], directionY: [0, 0, 1],
});
const ball = s.addRevoluteSpherical(0, 1, pivot, axis, [0.25, 0.5, 0.125]);
s.setItemName({ kind: "joint", index: slide }, "slide");
s.setItemName({ kind: "joint", index: ball }, "ball");

const csv = await readFile(new URL("system-output-connectors.csv", import.meta.url), "utf8");
const trace = csv.trimEnd().split("\n");
assert.equal(trace.length, 8);
for (const [sample, line] of trace.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 37);
    assert.equal(row[0], sample);
    if (sample === 1) {
        x[8] += 0.125;
        s.stateScatter(x, v, 0);
    }
    s.stateScatterReactions(row.slice(1, 7));
    // Link loads use world axes, while the two output records use link axes.
    const world = i => [row[i + 2], row[i], row[i + 1]];
    const loads = s.linkReactions(slide);
    assert.equal(loads.length, 2);
    loads.forEach(({ force, torque }, k) => {
        for (const [load, i] of [[force, 7], [torque, 13]]) {
            const expected = world(i + 3 * k);
            assert.ok(load.every((v, j) => v === expected[j]));
        }
    });
    s.openOutput({ format: "ascii" });
    assert.equal(s.writeOutput(sample), true);
    const text = s.finishOutput();
    for (const [name, expected] of [["slide", row.slice(7, 23)], ["ball", row.slice(23)]]) {
        checkJoint(text, sample, name, expected);
    }
}

function jointValues(text, name) {
    const joint = text.split(`'${name}'`)[1];
    const actual = [];
    for (const label of ["REACTION FORCE 1/2:", "REACTION TORQUE 1/2:", "VIOLATIONS:"]) {
        const values = joint.split(label)[1].split("\n")[0];
        actual.push(...values.trim().split(/\s+/).filter(v => v !== "|").map(Number));
    }
    return actual;
}

function checkJoint(text, sample, name, expected) {
    const actual = jointValues(text, name);
    assert.equal(actual.length, expected.length);
    // The C++ generator records 17 digits. Public ASCII output writes six.
    if (name === "gear" || name === "clearance" || name === "screw") expected = expected.map(x => Number(x.toPrecision(6)));
    const tolerance = ["spline", "actuator", "pulley", "gear", "clearance"].includes(name) ? 1e-13 : 0;
    for (const [i, value] of actual.entries()) {
        // Rotating a tilted screw load back to the marker can leave roundoff
        // on a zero component. Keep the aligned frames and nonzero loads exact.
        const nearZero = name === "screw" && sample >= 13 && Math.abs(expected[i]) < 1e-13;
        const limit = nearZero ? 1e-13 : tolerance;
        assert.ok(Math.abs(value - expected[i]) <= limit, `sample ${sample} ${name} field ${i}: ${value} vs ${expected[i]}`);
    }
}

const path = await createSystem(wasm, [0, 0, 0]);
path.addBody({});
path.addBody({});
const pose = initial.slice();
path.stateScatter(pose, v, 0);
const law = { kind: "ramp", intercept: 0.8125, slope: 1 };
const index = path.addTrajectory(0, 1, pivot, [[-0.25, 0.5, 0], [0.75, 0, 0.5]], law, true);
path.setItemName({ kind: "joint", index }, "path");
const trajectory = await readFile(new URL("system-output-trajectory.csv", import.meta.url), "utf8");
const samples = trajectory.trimEnd().split("\n");
assert.equal(samples.length, 6);
for (const [sample, line] of samples.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 19);
    assert.equal(row[0], sample);
    if (sample === 1) pose[8] += 0.125;
    if (sample === 4) {
        pose.fill(-0.5, 4, 7);
        pose.fill(0.5, 11, 14);
    }
    path.stateScatter(pose, v, sample * 0.125);
    path.stateScatterReactions(row.slice(1, 4));
    path.openOutput({ format: "ascii" });
    assert.equal(path.writeOutput(sample), true);
    checkJoint(path.finishOutput(), sample, "path", row.slice(4));
}

// Exercise each independent row on both sides of a change of orientation.
await checkMarkers("system-output-spherical.csv", "pivot", 3, world => world.addLockSpherical(0, 1, pivot));
await checkMarkers("system-output-revolute.csv", "hinge", 5,
    world => world.addLockRevolute(0, 1, pivot, [0.5, -0.5, 0.5, 0.5]));
await checkMarkers("system-output-weld.csv", "weld", 6, world => world.addWeld(0, 1, pivot));

await checkMarkers("system-output-universal.csv", "cardan", 4, world => {
    assert.throws(() => world.addUniversalFrame(0, 1, pivot, [0, 0, 0, 0]), RangeError);
    assert.throws(() => world.addUniversalFrame(0, 0, pivot, [1, 0, 0, 0]), RangeError);
    return world.addUniversalFrame(0, 1, pivot, [1, -1, 1, 1]);
});

await checkMarkers("system-output-actuator.csv", "actuator", 1,
    world => world.addLinActuator(0, 1, [0.25, -0.5, 1.625], [0.25, -0.125, 1.625],
        { kind: "ramp", intercept: 0.25, slope: 0.5 }, 0.125));
await checkMarkers("system-output-slider.csv", "slider", 5, world => world.addPrismatic(0, 1, pivot, [1, 0, 0]));
{
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({ fixed: true });
    world.setOrientation(0, [0.5, 0.5, 0.5, 0.5]);
    world.addBody({ mass: 2, position: [0, 0, 1] });
    world.setVelocity(1, [1, 1, 0]);
    const index = world.addPrismatic(0, 1, [0, 0, 0], [1, 0, 0]);
    world.setItemName({ kind: "joint", index }, "slider");
    world.step(0.125);
    world.openOutput({ format: "ascii" });
    assert.equal(world.writeOutput(1), true);
    checkJoint(world.finishOutput(), 1, "slider", [-16, 0, 0, 16, 0, 0, 0, 0, 16, 0, 2, -16, 0, 0, 0, 0, 0]);
}
await checkMarkers("system-output-prismatic.csv", "prismatic", 7, world => {
    const handle = world.addPrismatic(0, 1, pivot, [1, 0, 0]);
    world.setPrismaticLimits(handle, { min: -0.25, max: 0.125 });
    return handle;
});
await checkMarkers("system-output-clearance.csv", "clearance", 3,
    world => world.addClearance(0, 1, { position: pivot, rotation: [1, 0, 0, 0] },
        { position: [0.125, -0.5, -0.25], rotation: [1, 0, 0, 0] }, 0.125));
await checkMarkers("system-output-gear.csv", "gear", 1,
    world => world.addLockGear(0, 1, {
        shaftA: { position: [-0.5, 0.25, 0], rotation: [1, 0, 0, 0] },
        shaftB: { position: [1, -0.25, 0.5], rotation: [1, 0, 0, 0] },
        ratio: 0.5, pressureAngle: 0.2, helixAngle: -0.15, phase: 0.3, enforcePhase: true
    }));
await checkMarkers("system-output-pulley.csv", "pulley", 1,
    world => world.addPulley(0, 1, {
        pointA: [-0.5, 0.375, 0], axisA: [1, 1, 1], radiusA: 0.375,
        pointB: [1.125, -0.25, 0.5], axisB: [1, 1, 1], radiusB: 0.25
    }));
await checkMarkers("system-output-spline.csv", "spline", 2,
    world => world.addPointSpline(0, 1, pivot, [[-2, 0.5, 0], [2, 0.5, 0]]));

async function checkMarkers(file, name, rows, install) {
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({});
    world.addBody({});
    const coords = initial.slice();
    world.stateScatter(coords, v, 0);
    const item = { kind: "joint", index: install(world) };
    world.setItemName(item, name);
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const trace = csv.trimEnd().split("\n");
    assert.equal(trace.length, 2 * rows + 3);
    for (const [sample, line] of trace.entries()) {
        const row = line.split(",").map(Number);
        const gaps = name === "prismatic" ? 5 : name === "clearance" ? 2 : rows;
        const inputs = name === "slider" ? 2 * rows : rows;
        assert.equal(row.length, 13 + inputs + gaps);
        assert.equal(row[0], sample);
        if (sample === 1) coords[8] += 0.125;
        if (sample === rows + 1) {
            coords.splice(3, 4, 0.5, -0.5, -0.5, -0.5);
            coords.splice(10, 4, 0.5, 0.5, 0.5, 0.5);
        }
        world.stateScatter(coords, v, sample * 0.125);
        if (sample === rows + 2) {
            const checkpoint = world.checkpoint();
            world.restore(checkpoint);
            assert.deepEqual(world.checkpoint(), checkpoint);
            // Restore the output label separately from the numerical state.
            world.setItemName(item, name);
        }
        const lambda = row.slice(1, rows + 1);
        // Only the three point rows of ChLinkUniversal change sign in the solver.
        if (name === "cardan") {
            for (let i = 0; i < 3; ++i) lambda[i] = -lambda[i];
        }
        if (name === "slider") {
            world.setMaxPenetrationRecoverySpeed(null);
            world.stateScatterReactions(row.slice(6, 11));
            world.openOutput({ format: "ascii" });
            assert.equal(world.writeOutput(sample), true);
            checkJoint(world.finishOutput(), sample, name, row.slice(11));
            world.setMaxPenetrationRecoverySpeed(0.6);
        }
        world.stateScatterReactions(lambda);
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(sample), true);
        checkJoint(world.finishOutput(), sample, name, row.slice(inputs + 1));
        if (name === "prismatic" && (lambda[5] === 1 || lambda[6] === 1)) {
            const lower = lambda[5] === 1;
            world.setPrismaticLimits(item.index, lower ? { min: -0.25 } : { max: 0.125 });
            lambda.splice(lower ? 6 : 5, 1);
            world.stateScatterReactions(lambda);
            world.openOutput({ format: "ascii" });
            assert.equal(world.writeOutput(sample), true);
            checkJoint(world.finishOutput(), sample, name, row.slice(inputs + 1));
            world.setPrismaticLimits(item.index, { min: -0.25, max: 0.125 });
        }
    }
}

// Each handedness uses the compact solver inputs recovered from C++ Cq^T L.
const screws = (await readFile(new URL("system-output-screw.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(screws.length, 50);
for (const [hand, lead] of [Math.PI / 4, -Math.PI / 4].entries()) {
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({});
    world.addBody({});
    const coords = initial.slice();
    world.stateScatter(coords, v, 0);
    world.addScrew(0, 1, pivot, axis, lead);
    const item = { kind: "joint", index: 0 };
    world.setItemName(item, "screw");
    for (const [sample, line] of screws.slice(hand * 25, hand * 25 + 25).entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 24);
        assert.deepEqual(row.slice(0, 2), [sample, lead]);
        if (sample === 1) coords[8] += 0.125;
        if (sample === 6) {
            coords.splice(3, 4, 0.5, -0.5, -0.5, -0.5);
            coords.splice(10, 4, 0, 0, -1, 0);
        }
        if (sample >= 13) {
            const tilted = [
                [-0.5, -0.5, -0.5, -0.5],
                [-0.5, -0.5, 0.5, -0.5],
                [-0.8, -0.4, -0.4, -0.2],
                [0.8, -0.4, -0.4, -0.2],
            ];
            coords.splice(10, 4, ...tilted[Math.floor((sample - 13) / 3)]);
        }
        world.stateScatter(coords, v, sample * 0.125);
        if (sample === 6 || sample === 16) {
            world.restore(world.checkpoint());
            world.setItemName(item, "screw");
        }
        world.stateScatterReactions(row.slice(2, 7));
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(sample), true);
        checkJoint(world.finishOutput(), sample, "screw", row.slice(7));
    }
}

{
    // Unit mass and inertia. With pitch 1/8 the axial impulse is -1 N s.
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({ fixed: true });
    world.addBody({ mass: 1 });
    world.setVelocity(1, [0, 0, 65 / 64]);
    world.addScrew(0, 1, [0, 0, 0], [0, 0, 1], Math.PI / 4);
    world.setItemName({ kind: "joint", index: 0 }, "screw");
    world.step(1 / 64);
    world.openOutput({ format: "ascii" });
    assert.equal(world.writeOutput(1), true);
    const text = world.finishOutput();
    const pair = label => text.split(label)[1].split("\n")[0].trim().split(/\s+/).filter(t => t !== "|").map(Number);
    assert.deepEqual(pair("REACTION FORCE 1/2:").map(x => x + 0), [0, 0, -64, 0, 0, 64]);
    assert.deepEqual(pair("REACTION TORQUE 1/2:").map(x => x + 0), [0, 0, 8, 0, 0, -8]);
}

// Moving marker 1 on B and guide marker 2 on A, including a restart after a half-turn.
const slideTable = (await readFile(new URL("system-output-slide.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let slideRow = 0;
for (const [kind, n] of [2, 1, 4, 3, 4, 4].entries()) {
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({});
    world.addBody({});
    const coords = initial.slice();
    const mount = coords.slice();
    if (kind === 5) mount.splice(10, 4, 0.5, 0.5, 0.5, -0.5);
    world.stateScatter(mount, v, 0);
    if (kind >= 4) {
        world.addRevolutePrismatic(0, 1, [1.25, -0.25, 0.5], [0, 1, 0], [1, 0, 0]);
    } else {
        const add = ["addPointLine", "addPointPlane", "addCylindrical", "addPlanar"][kind];
        world[add](0, 1, pivot, kind === 0 ? [0, 1, 0] : [1, 0, 0]);
    }
    const item = { kind: "joint", index: 0 };
    world.setItemName(item, "slide");
    const last = (kind < 2 ? 2 : 4) * (n + 1);
    for (let sample = 0; sample <= last; ++sample) {
        const row = slideTable[slideRow++];
        assert.equal(row.length, 23);
        assert.deepEqual(row.slice(0, 3), [kind, sample, n]);
        if (sample === 1) coords[8] += 0.125;
        if (sample === n + 1) {
            coords.splice(3, 4, 0.5, -0.5, -0.5, -0.5);
            coords.splice(10, 4, 0, 0, -1, 0);
        }
        if (sample === 2 * n + 2) coords.splice(10, 4, 0.5, 0.5, 0.5, 0.5);
        if (sample === 3 * n + 3) coords.splice(10, 4, 0.5, -0.5, 0.5, 0.5);
        if (sample === 4 * n + 4) coords.splice(10, 4, 0, 1, 0, 0);
        world.stateScatter(coords, v, sample * 0.125);
        if (sample === n + 1 || sample === 3 * n + 3) {
            const saved = world.checkpoint();
            world.restore(saved);
            assert.deepEqual(world.checkpoint(), saved);
            world.setItemName(item, "slide");
        }
        world.stateScatterReactions(row.slice(3, 3 + n));
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(sample), true);
        checkJoint(world.finishOutput(), sample, "slide", row.slice(7, 19 + n));
    }
}
assert.equal(slideRow, slideTable.length);

// Compact joints have world point rows, without a stored pair of markers.
const compact = (await readFile(new URL("system-output-compact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let compactRow = 0;
for (const [kind, n] of [3, 5, 4].entries()) {
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({});
    world.addBody({});
    world.stateScatter(initial, v, 0);
    if (kind === 0) world.addSpherical(0, 1, pivot);
    if (kind === 1) world.addRevolute(0, 1, pivot, [0, 0, 1]);
    if (kind === 2) world.addUniversal(0, 1, pivot, [1, 0, 0], [0, 1, 0]);
    let coords = initial.slice();
    const samples = [11, 27, 8][kind];
    for (let sample = 0; sample < samples; ++sample) {
        const row = compact[compactRow++];
        assert.equal(row.length, 25);
        assert.deepEqual(row.slice(0, 3), [kind, sample, n]);
        if (sample === 1) coords = [0.125, -1.25, 0.875, -0.5, 0.5, 0.5, 0.5, 0.625, 0.25, 0.375, 1, 0, 0, 0];
        if (sample === n + 2) coords[8] += 0.125;
        if (sample === n + 4) coords.splice(7, 3, 0.875, 0.125, 0.75);
        if (sample === n + 5) coords.splice(7, 3, 0.375, 0.375, 0);
        if (sample === n + 6) coords.splice(7, 3, 0.625, 0.25, 0.75);
        if (kind === 1) {
            if (sample === 13) coords.splice(10, 4, 0.5, 0.5, 0.5, 0.5);
            if (sample === 17 || sample === 26) coords.splice(10, 4, 0.5, -0.5, -0.5, -0.5);
            if (sample === 21) {
                coords.splice(3, 4, 0.5, 0.5, 0.5, 0.5);
                coords.splice(10, 4, 0.8, 0, 0.6, 0);
            }
            if (sample === 25) coords.splice(10, 4, -0.5, -0.5, -0.5, 0.5);
        }
        world.stateScatter(coords, v, sample * 0.125);
        if (sample === 1 || (kind === 1 && sample === 21)) world.restore(world.checkpoint());
        world.setItemName({ kind: "joint", index: 0 }, "compact");
        world.stateScatterReactions(row.slice(3, 3 + n));
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(sample), true);
        const actual = jointValues(world.finishOutput(), "compact");
        assert.equal(actual.length, 12 + n);
        for (const [i, value] of actual.entries()) {
            const cpp = row[8 + i];
            // The live ASCII stream prints six significant digits. Compact
            // tilt uses radians, unlike the two quaternion components in C++.
            const tilted = kind === 1 && sample >= 13;
            const expected = tilted ? Number(cpp.toPrecision(6)) : cpp;
            const tolerance = tilted && sample >= 21 && sample <= 24 ? 1e-13 : 0;
            assert.ok(Math.abs(value - expected) <= tolerance,
                `kind ${kind}, sample ${sample}, field ${i}: ${value} vs ${expected}`);
        }
        if (kind === 1 && sample === 13) {
            // Body B's local Z is world X after the first tilt.
            const residual = world.loadResidualCqL(Array(12).fill(0), row.slice(3, 3 + n), 1);
            assert.equal(residual[11] + 0, 0);
            assert.equal(actual[9], 0.25);
        }
        if (kind < 2 && sample === n + 2) {
            const residual = world.loadResidualCqL(Array(12).fill(0), row.slice(3, 3 + n), 1);
            assert.deepEqual(Array.from(residual.slice(9)), [0.75, -0.375, 0]);
            assert.equal(actual[9], 0.125);
        }
    }
}
assert.equal(compactRow, compact.length);

{
    // A unit mass stopped at its anchor in 1/64 s transfers 64 N to the support.
    const world = await createSystem(wasm, [0, 0, 0]);
    world.addBody({ fixed: true });
    world.addBody({ mass: 1 });
    world.setVelocity(1, [0, 1, 0]);
    world.addSpherical(0, 1, [0, 0, 0]);
    world.setItemName({ kind: "joint", index: 0 }, "ball");
    world.step(1 / 64);
    world.openOutput({ format: "ascii" });
    assert.equal(world.writeOutput(1), true);
    checkJoint(world.finishOutput(), 1, "ball", [0, 64, 0, 0, -64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}
