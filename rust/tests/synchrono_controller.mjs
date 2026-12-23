// SynControllerFunctions through Wasm against the C++ functions
// (synchrono-controller.csv, src/tests/rust/synchrono-controller.sh).
// Usage: node rust/tests/synchrono_controller.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynLanes } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const lanes = await createSynLanes(wasm);
const rows = readFileSync(new URL("synchrono-controller.csv", import.meta.url), "utf8").trim().split("\n");
// Closed-form arithmetic in the same operation order: about 1e-11 absolute.
const TOL = 1e-11;

const lane = (width, a, b) => ({ width, control_points: [a, b] });
const approach = list => ({ time: 0, lanes: list });
// The AddLane calls of the generator: intersection 2 is blank up to approach 1.
const map = {
    source: [0, 0], destination: [0, 0], type: "map", time: 0,
    intersections: [
        [approach([lane(2, [10, 0, 0], [0, 0, 0]), lane(2, [10, 3, 0], [0, 3, 0])]), approach([lane(1.5, [0, 10, 0], [0, 20, 0])])],
        [approach([lane(4, [50, 50, 0], [60, 60, 0]), lane(4, [10, 1.5, 0], [0, 1.5, 0])])],
        [approach([]), approach([lane(1, [-5, -5, 0], [-5, -15, 0])])],
    ],
};
// The SetColor calls of the generator (green 0, yellow 1, red 2).
const spat = {
    source: [0, 0], destination: [0, 0], type: "spat", time: 0,
    lanes: [[0, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 2], [1, 0, 1, 0], [2, 2, 2, 1], [2, 2, 2, 0]],
};

let worst = 0;
function close(got, cpp, row) {
    if (got === null) return assert.ok(Number.isNaN(cpp), row);
    const e = Math.abs(got - cpp);
    assert.ok(e <= TOL, `${row}: ${got}`);
    worst = Math.max(worst, e);
}

const counts = {};
for (const row of rows) {
    const [kind, ...rest] = row.split(",");
    const f = rest.map(Number);
    const p = k => f.slice(k, k + 3);
    counts[kind] = (counts[kind] ?? 0) + 1;
    if (kind === "line") close(lanes.distanceToLine(p(0), p(3), p(6)), f[9], row);
    else if (kind === "box") assert.equal(lanes.insideBox(p(0), p(3), p(6), f[9]), f[10] === 1, row);
    else if (kind === "bary") {
        const b = lanes.barycentric(p(0), p(3), p(6), p(9));
        for (let k = 0; k < 3; k++) close(b && b[k], f[12 + k], row);
    } else if (kind === "quad") assert.equal(lanes.insideQuad(p(0), p(3), p(6), p(9), p(12)), f[15] === 1, row);
    else if (kind === "approach") {
        const hit = lanes.findLane(map, p(1), { compiledQuirks: true, intersection: 0, approach: f[0] });
        assert.equal(hit !== null, f[4] === 1, row);
        assert.equal(hit ? hit.lane : -7, f[5], row);
        close(hit ? hit.distance : -1, f[6], row);
    } else if (kind === "map") {
        const hit = lanes.findLane(map, p(0), { compiledQuirks: true });
        assert.equal(hit !== null, f[3] === 1, row);
        assert.deepEqual(hit ? [hit.lane, hit.approach, hit.intersection] : [-7, -8, -9], f.slice(4, 7), row);
        close(hit ? hit.distance : -1, f[7], row);
    } else if (kind === "spat") assert.equal(lanes.laneColor(spat, f[0], f[1], f[2]) ?? 2, f[3], row);
    else assert.fail(row);
}
assert.deepEqual(counts, { line: 8, box: 16, bary: 5, quad: 14, approach: 24, map: 12, spat: 8 });

// The documented half width moves (5, 1.2) from lane (0, 0, 0) to the 4 m lane of intersection 1.
const at = options => {
    const h = lanes.findLane(map, [5, 1.2, 0], options);
    return h && [h.intersection, h.approach, h.lane];
};
assert.deepEqual(at({ compiledQuirks: true }), [0, 0, 0]);
assert.deepEqual(at({}), [1, 0, 1]);
assert.equal(lanes.laneColor(spat, 1, 0, 0), null);
// An environment message carries both: its MAP and SPAT are found.
const environment = { source: [1, 1], destination: [0, 0], type: "environment",
    map: { source: [1, 1], destination: [0, 0], state: { time: 0, intersections: map.intersections } },
    spat: { source: [1, 1], destination: [0, 0], state: { time: 0, lanes: spat.lanes } } };
assert.deepEqual(lanes.findLane(environment, [0.5, 15, 0], { compiledQuirks: true }).approach, 1);
assert.equal(lanes.laneColor(environment, 2, 2, 2), 1);
// GetProximityToPointCloud: returns below 0.1 intensity are ignored.
assert.equal(lanes.proximity([[4, 0.5], [2, 0.0999], [3, 0.1], [0, 0]], 10), 3);
assert.equal(lanes.proximity([], 7), 7);
// The largest buffer, 2^22 pairs (64 MiB), is read in place: the call stays below 96 MiB of memory.
{
    const raw = (await WebAssembly.instantiate(wasm, {})).instance.exports;
    const n = 2 ** 22;
    const at = raw.mesh_values(2 * n) >>> 0;
    const pairs = new Float64Array(raw.memory.buffer, at, 2 * n);
    for (let i = 0; i < n; i++) pairs.set([10 + i, 0.5], 2 * i);
    pairs.set([1.25, 0.2], 2 * (n - 1));
    assert.equal(raw.syn_point_cloud_proximity(100), 1.25);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength} bytes`);
}
// Rejections: no MAP in a SPAT, an approach that does not exist, bad points.
assert.throws(() => lanes.findLane(spat, [0, 0, 0]));
assert.throws(() => lanes.findLane(map, [0, 0, 0], { intersection: 0, approach: 5 }));
assert.throws(() => lanes.laneColor(map, 0, 0, 0));
assert.throws(() => lanes.insideBox([0, 0], [1, 0, 0], [0, 0, 0], 1));
assert.throws(() => lanes.insideBox([0, 0, 0], [1, 0, 0], [0, 0, 0], NaN));
console.log(`synchrono controller ok ${rows.length} rows, largest error ${worst}`);
