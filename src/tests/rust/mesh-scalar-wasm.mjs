// Run beside box/ and cylinder/ from mesh-refresh.sh.
// node mesh-scalar-wasm.mjs /path/to/wasm-runtime [box-dir cylinder-dir] [--verbose]
// Replay the full one-step system, including broad phase, contact reporting
// and the NSC solve. Only the C++ raw.csv files are needed.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const args = process.argv.slice(2);
const verbose = args.includes("--verbose");
const [directory, ...paths] = args.filter(arg => arg !== "--verbose");
assert.ok(directory && (paths.length === 0 || paths.length === 2),
    "expected a runtime directory, optionally two trace directories and --verbose");
const runtime = pathToFileURL(resolve(directory) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const world = await createSystem(await readFile(new URL("chrono_rs.wasm", runtime)));
const dt = 1 / 64;
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
const error = (a, b) => Math.max(0, ...a.map((v, i) => Math.abs(v - b[i])));

function setup(shape, r) {
    const [reverse, sweepRadius, em, ep, , seam, margin] = r;
    world.reset([0, 0, 0]);
    world.setJointSolver("bb-contact");
    world.setNsc({friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8});
    world.setMeshContactMode("scalar");
    assert.equal(world.meshContactMode(), "scalar");
    const mesh = {
        vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0], [2, 2, 0]],
        triangles: seam ? [[0, 1, 2], [1, 3, 2]] : [[0, 1, 2]],
        sweepRadius,
    };
    const addFloor = () => world.addBody({fixed: true, mesh});
    const size = shape === "box" ? [0.5, 0.25, 0.375] : [0.1875, 0.5];
    const addBody = () => world.addBody({mass: 2, [shape]: size, position: r.slice(7, 10)});
    const [floor, body] = reverse ? [addBody(), addFloor()].reverse() : [addFloor(), addBody()];
    world.setCollisionEnvelope(floor, em);
    world.setCollisionEnvelope(body, ep);
    if (shape === "box") world.setMeshBoxMargin(body, margin);
    else world.setMeshCylinderMargin(body, margin);
    world.setOrientation(body, r.slice(13, 17));
    world.setInertia(body, [1, 1, 1]);
    world.setVelocity(body, r.slice(10, 13).map(x => -2 * x));
    return body;
}

// Match the C++ callback's mesh-to-primitive convention for either insertion
// order. The seam can have two hits in either order, including equal depths.
function contacts(body, expected) {
    const hits = world.contacts().map(h => {
        const forward = h.b === body;
        assert.equal(forward ? h.a : h.b, 1 - body);
        assert.equal(forward ? h.b : h.a, body);
        const [mesh, primitive] = forward ? [h.pointA, h.pointB] : [h.pointB, h.pointA];
        return [h.depth, h.effectiveRadius, ...mesh, ...primitive, ...h.normal.map(v => forward ? v : -v)];
    });
    if (hits.length === 2 && expected.length === 22) {
        const reversed = [...hits[1], ...hits[0]];
        if (error(reversed, expected) < error(hits.flat(), expected)) return reversed;
    }
    return hits.flat();
}

let passed = true;
for (const shape of ["box", "cylinder"]) {
    const dir = paths[shape === "box" ? 0 : 1] ?? shape;
    const rows = (await readFile(resolve(dir, "raw.csv"), "utf8")).trim().split(/\r?\n/).slice(1);
    assert.equal(rows.length, 2880);
    let reported = 0, countMismatch = 0, geometryMismatch = 0, dynamicsMismatch = 0;
    const peaks = {};
    for (const [index, row] of rows.entries()) {
        const [pose, ...values] = row.split(",");
        const r = values.map(Number);
        const label = shape + " trial " + (index + 1) + " " + pose;
        assert.ok(r.every(Number.isFinite) && [0, 1, 2].includes(r[22]) && r.length === 23 + 11 * r[22], label);
        function track(field, value) {
            assert.ok(Number.isFinite(value), label + " " + field);
            if (!peaks[field] || value > peaks[field].error) peaks[field] = {error: value, trial: index + 1};
        }
        const body = setup(shape, r);
        const expected = r.slice(23), actual = contacts(body, expected);
        assert.ok(actual.every(Number.isFinite), label);
        reported += actual.length / 11;
        const sameCount = actual.length === expected.length;
        if (!sameCount || error(actual, expected) > 1e-12) {
            if (verbose || countMismatch + geometryMismatch < 3) console.error(label, {expected, actual});
            if (sameCount) geometryMismatch++;
            else countMismatch++;
        }
        if (sameCount) {
            for (let i = 0; i < actual.length; i += 11) {
                const delta = (start, end) =>
                    error(actual.slice(i + start, i + end), expected.slice(i + start, i + end));
                track("depth", delta(0, 1));
                track("radius", delta(1, 2));
                track("mesh", delta(2, 5));
                track("primitive", delta(5, 8));
                track("normal", delta(8, 11));
            }
        }
        world.step(dt);
        const state = world.state(body), n = r.slice(10, 13);
        const impulse = dt * dot(world.contactLoad(body).force, n);
        const speed = dot(state.velocity, n);
        assert.ok(Math.abs(speed + 2 - impulse / 2) < 1e-9, label);
        const dynamics = {
            impulse: Math.abs(impulse - r[17]),
            speed: Math.abs(speed - r[18]),
            spin: error(state.angularVelocity, r.slice(19, 22)),
        };
        for (const [field, value] of Object.entries(dynamics)) track(field, value);
        if (Math.max(...Object.values(dynamics)) > 1e-9) {
            if (verbose || dynamicsMismatch < 3) console.error(label, dynamics);
            dynamicsMismatch++;
        }
    }
    console.log({shape, trials: rows.length, reported, countMismatch, geometryMismatch, dynamicsMismatch, peaks});
    if (reported !== (shape === "box" ? 2048 : 2019) || countMismatch || geometryMismatch || dynamicsMismatch) {
        passed = false;
    }
}
assert.ok(passed, "C++ and scalar Wasm replay differ");
