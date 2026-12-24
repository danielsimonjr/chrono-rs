// Run beside box/ and cylinder/ from mesh-refresh.sh.
// node mesh-separated-wasm.mjs /path/to/wasm-runtime [--all] [--verbose]
// Default: separated cores. --all runs the full scalar query on all 5760 placements.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const args = process.argv.slice(2);
const all = args.includes("--all"), verbose = args.includes("--verbose");
const paths = args.filter(arg => arg !== "--all" && arg !== "--verbose");
assert.equal(paths.length, 1, "expected a runtime directory and optional --all, --verbose");
const runtime = pathToFileURL(resolve(paths[0]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const world = await createSystem(await readFile(new URL("chrono_rs.wasm", runtime)));
const rows = async path => (await readFile(path, "utf8")).trim().split(/\r?\n/).slice(1);
const f = Math.fround;
const xyz = (t, i) => t.slice(i, i + 3);
const matches = (v, t, i) => v.length === 3 && v.every((x, j) => x === t[i + j]);

// Use the recorded Bullet matrix to verify the world coordinates independently
// of the API, which receives the original double-precision quaternion.
function transform(t, base, local) {
    return [0, 1, 2].map(i => {
        const product = j => f(t[base+3*i+j] * t[local+j]);
        const dot = f(f(product(0) + product(1)) + product(2));
        return f(dot + t[base+9+i]);
    });
}

function equalVec(actual, expected, label) {
    assert.ok(actual.length === 3 && actual.every((v,i) => v === expected[i]),
        label + " got " + actual + " expected " + expected);
}

// Reproduce cbtBoxShape and cbtCylinderShape initialization followed by
// setSafeMargin and Chrono's setMargin, retaining float rounding at each step.
function core(cylinder, envelope, full) {
    const size = cylinder ? [0.1875, 0.1875, 0.25] : [0.25, 0.125, 0.1875];
    const outer = size.map(s => f(s + envelope));
    const safe = f(f(0.1) * Math.min(...outer));
    return outer.map(s => {
        const initial = f(s - f(0.04));
        const resized = f(f(initial + f(0.04)) - safe);
        return f(f(resized + safe) - full);
    });
}

const floor = [
    [[0, 0, 0], [2, 0, 0], [0, 2, 0]],
    [[2, 0, 0], [2, 2, 0], [0, 2, 0]],
];
let passed = true;
for (const shape of ["box", "cylinder"]) {
    const cylinder = shape === "cylinder";
    const input = await rows(shape + "/raw.csv");
    assert.equal(input.length, 2880);
    const events = input.map(() => []);
    for (const line of await rows(shape + "/trace.csv")) {
        const t = line.split(",").map(Number);
        assert.ok(t.length === 48 && t.every(Number.isFinite));
        const trial = events[t[0] - 1];
        assert.equal(t[1], trial.length);
        trial.push(t);
    }

    let matched = 0, retained = 0, reported = 0, extra = 0, missing = 0;
    for (const [index, line] of input.entries()) {
        const r = line.split(",").slice(1).map(Number);
        assert.ok(r.every(Number.isFinite) && r.length === 23 + 11 * r[22]);
        const [reverse, sweep, em, ep, bare, seam, safe] = r;
        // Only for these discrete placements, this selects the separated
        // core cases that use Bullet method 1.
        if (!all && bare + f(safe) <= 0) continue;
        const primitiveFrame = {position: xyz(r, 7), orientation: r.slice(13, 17)};
        const meshFirst = !reverse || Boolean(seam);
        const [a, b] = meshFirst ? [{}, primitiveFrame] : [primitiveFrame, {}];
        const meshMargin = f(f(sweep) + f(em));
        const primitiveMargin = f(f(safe) + f(ep));
        const half = core(cylinder, f(ep), primitiveMargin);
        const threshold = f(f(0.3) * Math.min(meshMargin, primitiveMargin));
        const reportMargin = f(sweep) + f(safe);
        const trial = events[index], label = shape + " trial " + (index + 1);
        let count = 0;
        for (const [child, triangle] of floor.slice(0, seam ? 2 : 1).entries()) {
            const options = {
                triangle, primitiveFrame, half, cylinder, meshFirst, meshMargin, primitiveMargin, threshold,
            };
            const hit = all ? world.scalarTriangleContact(options) : world.separatedTriangleContact(options);
            if (!hit) continue;
            // Children of a compound floor may be visited in either order.
            const i = trial.findIndex(t => hit.distance === t[3] && matches(hit.normalOnB, t, 15)
                && matches(hit.pointA, t, 18) && matches(hit.pointB, t, 21));
            if (i < 0) {
                // This pair query runs without the world's broad phase.
                if (verbose) console.error(label + " child " + child + " extra", JSON.stringify(hit));
                extra++;
                continue;
            }
            const [t] = trial.splice(i, 1);
            assert.equal(threshold, t[2], label);
            assert.equal(reportMargin, t[8], label);
            const point = world.manifoldPointFromWorld(hit.pointA, hit.pointB, hit.normalOnB, a, b);
            assert.ok(matches(point.localA, t, 9) && matches(point.localB, t, 12), label);
            const result = world.refreshManifoldPoint(point, a, b, threshold, reportMargin);
            equalVec(result.pointA, transform(t, 24, 9), label);
            equalVec(result.pointB, transform(t, 36, 12), label);
            assert.ok(result.distance === t[4] && result.transverseSquared === t[5], label);
            assert.equal(result.retained, t[7] === 0, label);
            assert.equal(result.reported, t[7] === 0 && t[4] < t[8], label);
            matched++;
            if (result.retained) retained++;
            if (result.reported) count++;
        }
        if (!trial.length) assert.equal(count, r[22], label);
        else if (verbose) {
            for (const t of trial) console.error(label + " ordinal " + t[1] + " missing", JSON.stringify({
                distance: t[3], normalOnB: xyz(t, 15), pointA: xyz(t, 18), pointB: xyz(t, 21), input: r.slice(0, 17),
            }));
        } else if (missing < 3) console.error(label + " missed " + trial.length + " traced contacts");
        missing += trial.length;
        reported += count;
    }
    console.log({shape, matched, retained, reported, missing, extra});
    const expected = all ? (cylinder ? 2175 : 2208) : (cylinder ? 1306 : 1349);
    if (matched !== expected || missing || extra) passed = false;
}
assert.ok(passed, "contact trace mismatch");
