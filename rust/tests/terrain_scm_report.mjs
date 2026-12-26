// Replays terrain-scm-report.csv (src/tests/rust/terrain-scm-report.sh) through the Wasm module: the back-ends and GPU
// settings, the text of PrintStepStatistics with the compiled times, the node forces of a deformable surface, the
// phases that scmMeasureStep times, rejections, and the memory of the largest surface.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("terrain-scm-report.csv", import.meta.url), "utf8")).trim().split("\n");
const rows = kind => lines.filter(l => l.startsWith(`${kind},`)).map(l => l.split(",").slice(1).map(Number));
const text = lines.filter(l => l.startsWith("text,")).map(l => l.slice(5));
const [before, after] = [text.slice(0, 17), text.slice(17)].map(l => `${l.join("\n")}\n`);
// The bounds of terrain_scm_report.rs, in N and N m; measured 3.4e-13 and 1.1e-13.
const LOAD_TOL = 3e-12, NODE_TOL = 1e-12;
const DELTA = 0.0625, DT = 0.01;
const soil = { kPhi: 2e5, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30, janosi: 0.01, elastic: 4e7, damping: 3e4 };
const flat = { origin: [-1.25, -0.75, 0], columns: 41, rows: 25, spacing: DELTA, soil };
const box = {
    vertices: Array.from({ length: 8 }, (_, k) => [k & 1 ? 0.15 : -0.15, k & 2 ? 0.1 : -0.1, k & 4 ? 0.05 : -0.05]),
    triangles: [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2],
        [2, 4, 6], [1, 3, 5], [3, 7, 5]],
    margin: 0.0078125,
};
const largest = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));

const world = await createSystem(module);
assert.throws(() => world.scmBackend(), RangeError);
assert.throws(() => world.scmStatistics(), RangeError);
assert.throws(() => world.scmMeasureStep(DT), RangeError);
const body = world.addBody({ mass: 1000 });
world.setScm({ ...flat, bodies: [{ body, mesh: box }], activeDomains: [{ body, dimensions: [0.5, 0.4, 0.3] }],
    bulldozing: { erosionAngleDegrees: 40, flowFactor: 1.2, iterations: 0, propagations: 2 } });

// The back-ends and the GPU settings.
const kinds = ["auto", "cpu", "gpu"];
const backends = () => { const b = world.scmBackend(); return [b.rayCast, b.contactForce].map(k => kinds.indexOf(k)); };
const settings = () => Object.values(world.scmBackend().gpuSettings).map(Number);
assert.deepEqual(backends(), rows("backend")[0]);
world.scmSetBackend({ rayCast: "cpu", contactForce: "auto" });
assert.deepEqual(backends(), rows("backend")[1]);
world.scmSetBackend({ rayCast: "gpu", contactForce: "gpu" });
assert.deepEqual(backends(), rows("backend")[2]);
assert.deepEqual(settings(), rows("gpu")[0]);
world.scmSetGpuSettings({ minHits: 12, reserveHits: 4096, async: false, profile: true, raycastFp64: true });
assert.deepEqual(settings(), rows("gpu")[1]);
for (const bad of [{ rayCast: "cuda", contactForce: "cpu" }, { rayCast: "cpu" }])
    assert.throws(() => world.scmSetBackend(bad), RangeError);
for (const bad of [{ minHits: -1 }, { minHits: 1.5 }, { reserveHits: 2 ** 32 }, { async: 1 }])
    assert.throws(() => world.scmSetGpuSettings(bad), RangeError);
assert.deepEqual([backends(), settings()], [rows("backend")[2], rows("gpu")[1]]);

// The steps of the box and the text before and after them.
const impose = k => {
    const t = k * DT, a = 0.5 * (0.3 + 0.2 * t);
    world.setOrientation(body, [Math.cos(a), 0, 0, Math.sin(a)]);
    world.setPosition(body, [-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k]);
    world.setVelocity(body, [0.4, -0.1, -0.08]);
    world.setAngularVelocity(body, [0, 0, 0.2]);
};
assert.equal(world.scmStatistics(), before);
let measured;
for (let k = 0; k < 20; k++) {
    impose(k);
    // A clock that moves by 1 ms at each reading: every phase lasts 1 ms.
    let ticks = 0;
    if (k === 19) {
        const saved = world.checkpoint();
        measured = world.scmMeasureStep(DT, () => ticks++);
        assert.deepEqual(world.checkpoint(), saved);
        assert.equal(ticks, 18);
    }
    world.step(DT);
}
const phases = { activeDomains: 1, rayTesting: 1, rayCasting: 2, contactPatches: 1, contactForces: 1, bulldozing: 3,
    bulldozingBoundary: 1, bulldozingDomain: 1, bulldozingErosion: 1, visualization: 1 };
for (const times of [measured, world.scmTimers()]) {
    assert.deepEqual(Object.keys(times), Object.keys(phases));
    for (const [name, ms] of Object.entries(phases)) assert.ok(Math.abs(times[name] - ms) < 1e-12, name);
}
const load = world.scmLoad(body);
const loadError = largest([...load.force, ...load.torque], rows("force")[0]);
assert.ok(loadError <= LOAD_TOL, `load error ${loadError}`);
const b = world.scmBackend();
assert.deepEqual([Number(b.gpuAvailable), b.rayCastGpuSteps, b.contactForceGpuSteps], rows("available")[0]);
const part = label => Number(after.split("\n").find(l => l.includes(label)).split(/\s+/).at(-1));
const [activeDomains, rayTesting, rayCasting, contactPatches, contactForces, bulldozing, visualization] = rows("timers")[0];
world.scmSetTimers({ activeDomains, rayTesting, rayCasting, contactPatches, contactForces, bulldozing, visualization,
    bulldozingBoundary: part("Raise boundary:"), bulldozingDomain: part("Compute domain:"),
    bulldozingErosion: part("Apply erosion:") });
assert.equal(world.scmStatistics(), after);
for (const bad of [{ bulldozing: -1 }, { rayTesting: NaN }, { contactForces: Infinity }])
    assert.throws(() => world.scmSetTimers(bad), RangeError);
for (const bad of [[0], [NaN], [DT, 1], [DT, () => NaN]]) assert.throws(() => world.scmMeasureStep(...bad), RangeError);
assert.equal(world.scmStatistics(), after);

// The node forces of the plate. The grid also needs a body, which stays above the rays.
const ground = await createSystem(module);
const idle = ground.addBody({ mass: 1, position: [0, 0, 5] });
ground.setScm({ ...flat, bodies: [{ body: idle, mesh: box }] });
const triangles = [0, 1, 3, 4].flatMap(c => [[c, c + 1, c + 4], [c, c + 4, c + 3]]);
const nine = f => Array.from({ length: 9 }, (_, i) => f(i % 3, Math.floor(i / 3), i));
const plate = k => nine((x, y) => [-0.3 + 0.3 * x + 0.004 * k, -0.2 + 0.2 * y + 0.001 * k,
    x === 2 ? 0.05 : -0.003 * k - 0.002 * y]);
const velocities = nine((x, y, i) => [0.4, 0.1 + 0.05 * i, x === 2 ? 0 : -0.3]);
const surface = ground.scmAddSurface({ vertices: plate(0), triangles, sweep: 0.005 });
assert.equal(ground.scmSurfaceForce(surface, 0), null);
let nodeError = 0, loaded = 0;
for (const [k, i, inContact, ...force] of rows("nodes")) {
    if (i === 0) {
        ground.scmMoveSurface(surface, { vertices: plate(k), triangles, velocities });
        ground.setPosition(idle, [0, 0, 5]);
        ground.step(DT);
    }
    const f = ground.scmSurfaceForce(surface, i);
    assert.equal(Number(f !== null), inContact);
    nodeError = Math.max(nodeError, largest(f ?? [0, 0, 0], force));
    loaded += inContact;
}
assert.ok(loaded > 40);
assert.ok(nodeError <= NODE_TOL, `node error ${nodeError}`);
const last = ground.scmSurfaceForce(surface, 0);
assert.throws(() => ground.scmMoveSurface(surface + 1, { vertices: plate(0), triangles, velocities }), RangeError);
assert.throws(() => ground.scmMoveSurface(surface, { vertices: plate(0), triangles, velocities: velocities.slice(1) }), RangeError);
assert.throws(() => ground.scmMoveSurface(surface, { vertices: plate(0), triangles: triangles.slice(1), velocities }), RangeError);
assert.throws(() => ground.scmAddSurface({ vertices: plate(0), triangles, sweep: -1 }), RangeError);
assert.throws(() => ground.scmAddSurface({ vertices: plate(0), triangles: [[0, 1, 9]] }), RangeError);
assert.deepEqual(ground.scmSurfaceForce(surface, 0), last);
assert.equal(ground.scmSurfaceForce(surface + 1, 0), null);

// 65,536 triangles are accepted and one more is not. The ray tree of a surface has a budget of 2^24 box tests, which a
// flat sheet reaches between 166 and 168 nodes a side: a larger one is refused by the step, without a change.
const sheet = async (n, rows) => {
    const big = await createSystem(module);
    const high = big.addBody({ mass: 1, position: [0, 0, 5] });
    big.setScm({ origin: [0, 0, 0], columns: 512, rows, spacing: 0.01, soil, bodies: [{ body: high, mesh: box }],
        bulldozing: { erosionAngleDegrees: 40, flowFactor: 1.2, iterations: 3, propagations: 4 } });
    big.scmEnableVisualizationMesh(true);
    const vertices = Array.from({ length: n * n }, (_, i) => [0.02 * (i % n), 0.02 * Math.floor(i / n), -0.005]);
    const faces = [];
    for (let r = 0; r + 1 < n; r++) {
        for (let c = 0; c + 1 < n; c++) {
            const v = r * n + c;
            faces.push([v, v + 1, v + n + 1], [v, v + n + 1, v + n]);
        }
    }
    return { big, vertices, faces };
};
const { big, vertices, faces } = await sheet(182, 2);
while (faces.length < 2 ** 16) faces.push(faces.at(-1));
assert.throws(() => big.scmAddSurface({ vertices, triangles: [...faces, faces[0]] }), RangeError);
big.scmAddSurface({ vertices, triangles: faces });
assert.throws(() => big.step(1e-3), RangeError);
// Memory with bulldozing and a visualization mesh: the step of the largest grid, and the measured step of the largest
// grid that scmMeasureStep accepts.
let bytes = 0;
for (const [rows, accepted] of [[512, false], [256, true], [257, false]]) {
    const wide = await sheet(166, rows);
    const id = wide.big.scmAddSurface({ vertices: wide.vertices, triangles: wide.faces });
    if (accepted) assert.ok(wide.big.scmMeasureStep(1e-3).rayTesting >= 0);
    else assert.throws(() => wide.big.scmMeasureStep(1e-3), RangeError);
    if (rows === 257) continue;
    wide.big.step(1e-3);
    wide.big.step(1e-3);
    assert.ok(wide.big.scmSurfaceForce(id, 5000)[2] > 0);
    bytes = Math.max(bytes, wide.big.scmMemoryBytes());
}
const mib = bytes / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
console.log(`terrain_scm_report.mjs: load ${loadError}, node ${nodeError}; ${mib.toFixed(1)} MiB at the largest surface`);
