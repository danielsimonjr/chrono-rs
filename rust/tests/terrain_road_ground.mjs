// Replays terrain-road-ground.csv (src/tests/rust/terrain-road-ground.sh) in
// WebAssembly: the ground bodies of RandomSurfaceTerrain and ObsModTerrain and
// the contacts of a sphere with them. Bounds as in terrain_road_ground.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRandomSurfaceTerrain, createSystem } from "../web/chrono.mjs";

const TOL = 2e-14, CONTACT_TOL = 1e-5;
const wasm = await readFile(process.argv[2]);
const table = (await readFile(new URL("./terrain-road-ground.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
const rows = (c, kind) => table.filter(r => r[0] === String(c) && r[1] === kind).map(r => r.slice(2).map(Number));

async function random(compiledQuirks) {
    const t = await createRandomSurfaceTerrain(wasm, { length: 6, width: 4, height: 0.25, compiledQuirks });
    t.initialize({ preset: "ISO8608_C_NOCORR" });
    return t;
}
async function obstacle(z, approach, length, relief) {
    const world = await createSystem(wasm);
    world.addWheelObstacle([0, 0, z], approach, length, relief);
    return world;
}
const lane = (startLength, sweepRadius) => ({ startLength, sweepRadius });
const road = async (z, a, l, r, visual, collision) =>
    (await obstacle(z, a, l, r)).wheelObstacleGround({ visual, collision, compiledQuirks: true });
const cases = [
    async () => (await random(true)).ground(),
    async () => (await random(true)).ground({ visual: "lines", collision: lane(5, 0.01) }),
    async () => (await random(true)).ground({ visual: "none", collision: {} }),
    () => road(0.5, 150, 6, 0.6, "mesh", lane(4, 0.005)),
    () => road(0.5, 215, 3, 0.4, "none", lane(0, 0.005)),
    () => road(0.5, 180, 3, 0, "none", lane(4, 0.005)),
    () => road(0.5, 150, 6, 0.6, "none"),
    () => road(0, 150, 6, 0.6, "mesh", lane(4, 0.005)),
];

const largest = { shape: 0, contact: 0 };
function close(got, want, kind, message) {
    assert.equal(got.length, want.length, message);
    got.forEach((x, i) => {
        const error = Math.abs(x - want[i]);
        assert.ok(error <= (kind === "shape" ? TOL : CONTACT_TOL), `${message}: ${got} is not ${want}`);
        largest[kind] = Math.max(largest[kind], error);
    });
}

const names = ["", "ISO_track", "leftContour", "rightContour"], types = ["mesh", "line", "box"];
let count = 0;
for (const [c, make] of cases.entries()) {
    const ground = await make();
    const where = `case ${c}`;
    const shapes = rows(c, "shape").map((want, i) => {
        const b = ground.bodies[i];
        assert.equal(b.fixed, true);
        const data = b.mesh ? [b.mesh.sweepRadius, b.mesh.vertices.length, b.mesh.triangles.length] : b.box;
        close([i, b.mesh ? 8 : 2, ...b.position ?? [0, 0, 0], ...data], want, "shape", where);
    });
    assert.equal(ground.bodies.length, shapes.length);
    const visuals = rows(c, "visual"), knots = rows(c, "knot");
    assert.equal(ground.shapes.length, visuals.length);
    ground.shapes.forEach((s, i) => {
        const data = s.type === "mesh" ? [ground.mesh.vertices.length, ground.mesh.faces.length]
            : s.type === "line" ? [s.renderPoints, s.knots.length] : s.lengths;
        close([i, types.indexOf(s.type), names.indexOf(s.name), ...s.color, ...s.center ?? [0, 0, 0], ...data], visuals[i], "shape", where);
        s.knots?.forEach((p, k) => close([names.indexOf(s.name), k, ...p], knots.shift(), "shape", where));
    });
    assert.equal(knots.length, 0);
    const vertices = rows(c, "vertex");
    assert.equal(ground.mesh?.vertices.length ?? 0, vertices.length);
    vertices.forEach((want, i) => close([i, ...ground.mesh.vertices[i], ...ground.mesh.normals[i]], want, "shape", where));
    rows(c, "face").forEach((want, i) => assert.deepEqual([i, ...ground.mesh.faces[i], ...ground.mesh.faces[i]], want));

    for (const [sphere, ...position] of rows(c, "sphere")) {
        const world = await createSystem(wasm);
        ground.bodies.forEach(b => world.addBody(b));
        world.setCollisionEnvelope(world.addBody({ position, radius: 0.25 }), 0);
        const got = world.contacts().filter(h => h.depth < 0).map(h => [...h.normal, h.depth, ...h.pointA]);
        const want = rows(c, "contact").filter(r => r[0] === sphere).map(r => r.slice(1));
        // Bullet drops most points of a mesh without a sweep radius (case 2).
        assert.ok(c === 2 ? got.length >= want.length : got.length === want.length, `${where}, sphere ${sphere}`);
        for (const w of want) {
            const far = got.map(g => Math.max(...g.map((x, i) => Math.abs(x - w[i]))));
            close(got.splice(far.indexOf(Math.min(...far)), 1)[0], w, "contact", `${where}, sphere ${sphere}`);
            count++;
        }
    }
}
assert.equal(count, 33);

// Without compiled quirks the road has the height of its lanes.
const level = (await obstacle(0.5, 150, 6, 0.6)).wheelObstacleGround({ visual: "none", collision: lane(4, 0) });
assert.equal(level.shapes.length, 2);
assert.equal(level.mesh.vertices[0][2], 0.5);
const named = (await random(false)).ground({ visual: "lines" });
assert.deepEqual(named.shapes.map(s => s.name), ["leftContour", "rightContour"]);
assert.equal(named.bodies.length, 0);
assert.equal(named.mesh, undefined);

const surface = await random(false), empty = await createRandomSurfaceTerrain(wasm), world = await obstacle(0, 150, 6, 0.6);
const plain = await createSystem(wasm);
for (const bad of [{ visual: "MESH" }, { collision: { startLength: -1 } }, { collision: { sweepRadius: NaN } },
    { collision: { startLength: 1e5 } }, { collision: { radius: 1 } }, { other: 1 }, null]) {
    assert.throws(() => surface.ground(bad));
    assert.throws(() => world.wheelObstacleGround(bad));
}
assert.throws(() => empty.ground());
assert.throws(() => plain.wheelObstacleGround());
assert.throws(() => world.wheelObstacleGround({ visual: "lines" }));
assert.throws(() => world.wheelObstacleGround({ compiledQuirks: 1 }));

// 65,520 faces fit a collision mesh; the longest road has a visual mesh only.
const sized = async length => {
    const t = await createRandomSurfaceTerrain(wasm, { length });
    t.initialize({ preset: "FLAT" });
    return t;
};
assert.equal((await sized(546)).ground({ collision: {} }).mesh.faces.length, 65520);
await assert.rejects(async () => (await sized(547)).ground({ collision: {} }));
assert.equal((await sized(1000)).ground().mesh.faces.length, 120000);

// The largest reply, read from the exports to measure their memory.
const { instance: { exports: raw } } = await WebAssembly.instantiate(wasm);
assert.ok(raw.random_surface_new(1000, 5, 0, 0.8) && raw.random_surface_preset(0, 2));
assert.ok(raw.random_surface_ground(2, false, 0, 0) > 6 * 70007 + 3 * 120000);
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 << 20, `${memory} bytes`);
assert.equal(raw.random_surface_ground(3, false, 0, 0), 0);
assert.equal(raw.random_surface_ground(2, true, 0, 0), 0);
console.log(`road grounds: shapes within ${largest.shape.toExponential(2)}, ${count} contacts within ${largest.contact.toExponential(2)}, ${(memory / 2 ** 20).toFixed(1)} MiB`);
