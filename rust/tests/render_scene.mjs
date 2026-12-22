// Display scenes through WebAssembly: the C++ vertex buffers of vsg-shapes.sh, then the packed
// buffers against the same calculation in JavaScript.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const scene = await createRenderScene(module);
const plain = scene.material();

// ChVisualSystemVSG scales the unit shapes, so the fixture holds sizes of one.
const shapes = [
    ["box", [2, 2, 2]], ["die", [2, 2, 2]], ["sphere", [1]], ["cylinder", [1, 1]], ["cone", [1, 1]], ["capsule", [1, 2]],
    ["roundedBox", [2, 1, .5, .125]], undefined, ["roundedCylinder", [.75, 2, .25]], undefined,
    ["barrel", [-1, 1.5, 2, 1, .5]], ["barrel", [-3, 1, 2, 1, 0]], ["barrel", [-.25, 2, 1, .5, .25]], ["barrel", [-1, 1, 1, 1, 0]],
];
const { attributes, instanceFloats, viewFloats, pipelines } = scene.layout;
const vertexFloats = attributes.reduce((n, [, size]) => n + size, 0);
const first = shapes.map(shape => {
    const start = [scene.buffer(6, Float32Array).length / vertexFloats, scene.buffer(7, Uint32Array).length];
    if (shape) scene.shape(...shape, plain);
    return start;
});
const vertices = scene.buffer(6, Float32Array).slice(), indices = scene.buffer(7, Uint32Array).slice();
const count = shapes.map(() => [0, 0]);
let compared = 0;
for (const line of (await readFile(new URL("vsg-shapes.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const [shape, kind, ...row] = line.split(",").map(Number);
    if (!shapes[shape]) continue; // These two use another number of divisions.
    const k = count[shape][kind]++;
    if (kind) {
        const at = first[shape][1] + 3 * k;
        assert.deepEqual(Array.from(indices.subarray(at, at + 3), i => i - first[shape][0]), row);
    } else {
        const at = (first[shape][0] + k) * vertexFloats;
        row.forEach((v, i) => assert.ok(Math.abs(vertices[at + i] - v) <= 1e-6, `shape ${shape} vertex ${k} channel ${i}`));
        assert.deepEqual(Array.from(vertices.subarray(at + 8, at + 12)), [1, 1, 1, 1]);
    }
    compared++;
}
assert.ok(compared > 6000);
assert.deepEqual(scene.changes(), new Float64Array([0, vertices.length]));
assert.equal(scene.changes(), undefined);

// The packed matrices give the pixels of project().
{
    const s = await createRenderScene(module);
    const material = s.material({ diffuse: [.5, 1, 0], roughness: .4 });
    const angle = .6, rotation = [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
    const pose = { position: [1, 2, 3], rotation }, size = [2, 1, .5];
    const id = s.shape("box", size, material, { pose, color: [1, 0, 0] });
    const camera = { eye: [8, -7, 6], target: [0, 1, 2], fov: 35 }, width = 640, height = 480;
    const clear = s.pack({ width, height, camera, background: [1, .5, 0] });
    assert.ok(clear[0] === 1 && Math.abs(clear[1] - .21404114) < 1e-6 && clear[2] === 0 && clear[3] === 1);
    const view = s.buffer(0, Float32Array).slice(), instances = s.buffer(2, Float32Array).slice();
    assert.equal(view.length, viewFloats);
    assert.equal(instances.length, instanceFloats);
    assert.deepEqual(Array.from(instances.subarray(12)), [1, 0, 0, 1]);
    const corner = [1, -1, 1];
    const local = corner.map((c, i) => c * size[i] / 2);
    const world = [
        1 + Math.cos(angle) * local[0] - Math.sin(angle) * local[1], 2 + Math.sin(angle) * local[0] + Math.cos(angle) * local[1], 3 + local[2],
    ];
    const packed = [0, 4, 8].map(r => corner.reduce((sum, c, i) => sum + c * instances[r + i], instances[r + 3]));
    packed.forEach((v, i) => assert.ok(Math.abs(v - world[i]) < 1e-6));
    const clip = [0, 1, 2, 3].map(r => packed.reduce((sum, v, i) => sum + v * view[4 * i + r], view[12 + r]));
    const [[x, y, depth], behind] = s.project(camera, [world, [9, -8, 7]], width, height);
    assert.ok(Math.abs((clip[0] / clip[3] + 1) * width / 2 - x) < 1e-3 && Math.abs((1 - clip[1] / clip[3]) * height / 2 - y) < 1e-3);
    assert.ok(Math.abs(clip[3] - depth) < 1e-5 && behind.every(Number.isNaN));

    // One draw: pipeline, material, first index, indices, first instance, instances.
    const [draw] = [Array.from(s.buffer(3, Uint32Array))];
    assert.equal(pipelines[draw[0]].vertex, "vs_mesh");
    assert.equal(pipelines[draw[0]].cullBack, true);
    assert.deepEqual(draw.slice(1), [material, 0, 36, 0, 1]);

    // The ray through the projected center of the box hits the box.
    const [[cx, cy]] = s.project(camera, [[1, 2, 3]], width, height);
    const ray = s.ray(camera, cx, cy, width, height);
    const hit = s.pick(ray);
    assert.equal(hit.object, id);
    assert.equal(hit.particle, 0);
    assert.ok(hit.distance > 8 && hit.distance < Math.hypot(7, 9, 3));
    s.setObject(id, { visible: false });
    assert.equal(s.pick(ray), undefined);
    s.setObject(id, { visible: true, scale: [1, 1, 1] });
    assert.ok(Math.abs(s.bounds().max[2] - 4) < 1e-12);

    // Shadows add one view for each cascade and a second light.
    s.pack({ width, height, camera, sun: { shadows: true }, shadowMaps: { cascades: 3, size: 1024 } });
    assert.equal(s.buffer(1, Float32Array).length, 3 * viewFloats);
    assert.equal(s.buffer(4, Uint32Array).length, 6);
    assert.deepEqual(Array.from(s.buffer(0, Float32Array).subarray(48, 52)), [1, 2, 0, 0]);
    s.pack({ width, height, camera, sun: false, lights: [{ type: "point", position: [0, 0, 9], intensity: 80 }] });
    assert.deepEqual(Array.from(s.buffer(0, Float32Array).subarray(48, 60)), [0, 0, 1, 0, 1, 1, 1, 80, 0, 0, 9, 0]);

    // Particles, lines, a mesh with new vertices and textures.
    const ball = s.shape("sphere", [.1], material);
    s.setParticles(ball, [0, 1, 2].map(i => ({ pose: { position: [i, 0, 0] }, visible: i !== 1 })));
    const line = s.lines([0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1]);
    s.object(line, material, { overlay: true });
    s.pack({ width, height, camera });
    const draws = s.buffer(3, Uint32Array);
    assert.equal(draws.length, 18);
    assert.equal(pipelines[draws[12]].vertex, "vs_line");
    assert.equal(pipelines[draws[12]].compare, "always");
    s.updateLines(line, [0, 0, 0, 2, 0, 0, 1, 1, 1, 1, 1, 1]);
    assert.throws(() => s.updateLines(line, []), RangeError);
    const flat = { positions: [0, 0, 0, 1, 0, 0, 0, 1, 0], normals: [0, 0, 1, 0, 0, 1, 0, 0, 1] };
    const mesh = s.mesh({ ...flat, indices: [0, 1, 2] });
    s.changes();
    s.updateMesh(mesh, { ...flat, positions: [0, 0, 1, 1, 0, 1, 0, 1, 1] });
    assert.equal(s.changes()[1], s.buffer(6, Float32Array).length);
    const texture = s.texture({ width: 2, height: 2, data: Uint8Array.of(0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 255) });
    assert.deepEqual(Array.from(s.textureLevel(texture, 1).data), [188, 188, 188, 255]);
    assert.equal(s.textureLevel(texture, 2), undefined);
    s.setMaterial(material, { maps: { base: texture } });

    for (const bad of [
        () => s.shape("sphere", [-1], material), () => s.shape("torus", [1], material), () => s.shape("sphere", [1], 99),
        () => s.material({ opacity: 2 }), () => s.material({ maps: { base: 7 } }), () => s.material({ maps: { color: 0 } }),
        () => s.mesh({ ...flat, indices: [0, 1, 3] }), () => s.mesh({ ...flat, indices: [0, 1, .5] }), () => s.mesh({ ...flat, normals: [], indices: [] }),
        () => s.lines([0, 0, 0]), () => s.setObject(99, {}), () => s.setObject(id, { hidden: true }), () => s.setPoses([99, 0, 0, 0, 1, 0, 0, 0]),
        () => s.updateMesh(mesh, { positions: [0], normals: [0] }), () => s.texture({ width: 2, height: 2, data: new Uint8Array(15) }),
        () => s.pack({ width: 0, height, camera }), () => s.pack({ width, height, camera: { eye: [0, 0, 0] } }),
        () => s.pack({ width, height, camera, lights: [{ type: "laser" }] }), () => s.ray({ up: [1, 0, 0] }, 0, 0, width, height),
    ]) assert.throws(bad, RangeError, String(bad));
    // A rejected call changes nothing.
    s.pack({ width, height, camera });
    assert.equal(s.buffer(3, Uint32Array).length, 18);
}
console.log(`display scene: ${compared} rows of the C++ shape buffers match`);
