// `raySensors().colorCamera` against the C++ programs, optix-camera.csv.
// Usage: node rust/tests/ray_camera.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { photo, rayWorld } from "./ray-scene.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("optix-camera.csv", import.meta.url), "utf8");
// The last scene has boxes and spheres only.
const table = text.slice(text.lastIndexOf("\nw,") + 1).trim().split("\n").slice(1).map(row => row.split(","));
const rows = tag => table.filter(row => row[0] === tag).map(row => row.slice(1).map(Number));
const triple = (v, i) => v.slice(i, i + 3);
const palette = rows("m").map(v => ({
    color: triple(v, 0), specular: triple(v, 3), emissive: triple(v, 6), emissivePower: v[9], opacity: v[10],
    roughness: v[11], metallic: v[12], specularWorkflow: v[13] === 1,
}));
const world = await createSystem(source);
world.reset([0, 0, 0]);
const materials = [];
for (const [kind, ...v] of rows("o")) {
    const body = world.addBody({ ...(kind === 0 ? { box: triple(v, 0) } : { radius: v[0] }), position: triple(v, 3) });
    world.setOrientation(body, v.slice(6, 10));
    world.setCollisionFilter(body, 0, 0);
    materials.push(palette[v[17]]);
}
const lights = rows("l").map(([type, constant, ...v]) => {
    const light = { constant: constant === 1, position: triple(v, 0), color: triple(v, 3), range: v[6] };
    return [
        () => ({ type: "point", ...light }),
        () => ({ type: "spot", ...light, direction: triple(v, 7), falloffStart: v[10], width: v[11] }),
        () => ({ type: "directional", color: light.color, elevation: v[7], azimuth: v[8] }),
        () => ({ type: "rectangle", ...light, edges: [triple(v, 7), triple(v, 10)] }),
        () => ({ type: "disk", ...light, direction: triple(v, 7), radius: v[10] }),
    ][type]();
});
const [b] = rows("b");
const lighting = { lights, background: { zenith: triple(b, 1), horizon: triple(b, 4) }, ambient: triple(b, 8),
    fogColor: triple(b, 11), fogScattering: b[14] };
const sensors = await world.raySensors({ materials });
// The images of a table: compared pixels and the ones that differ.
async function replay(rowsOf, light, scene = sensors) {
    let run, frame, pixels = 0, differ = 0;
    for (const [tag, ...cells] of rowsOf) {
        const v = cells.map(Number);
        if (tag === "s") {
            const [fov, , , , , factor, gamma, integrator, indirect, fog, seed] = v.slice(19);
            run = { i: 0 };
            frame = await scene.colorCamera({ ...light, width: v[1], height: v[2], fov, factor, gamma, seed,
                integrator: integrator === 0 ? "path" : "legacy", indirect: indirect === 1, fog: fog === 1, compiledQuirks: v[0] === 7,
                physical: v[0] === 7,
                position: triple(v, 3), rotation: v.slice(6, 10) });
        } else if (tag === "r") {
            const at = [run.i % frame.width, Math.floor(run.i++ / frame.width)];
            const actual = [...frame.color(...at), ...frame.albedo(...at), ...frame.normal(...at)];
            const expected = [...triple(v, 0), ...v.slice(4)];
            pixels++;
            // The bound of optix_camera.rs without the turned images. A ray at an edge can
            // hit another surface in f32.
            differ += !actual.every((x, k) => Math.abs(x - expected[k]) <= 2e-4 * Math.max(Math.abs(expected[k]), 1));
        }
    }
    return [pixels, differ];
}
const [pixels, differ] = await replay(table, lighting);
assert.equal(pixels, 616);
assert.ok(differ <= 6, `${differ} pixels differ`);
// The same scene with SetSceneEpsilon(2.5), optix-epsilon.csv.
let farDiffer;
{
    const far = (await readFile(new URL("optix-epsilon.csv", import.meta.url), "utf8")).trim().split("\n").map(row => row.split(","));
    const [epsilon] = far.filter(row => row[0] === "e").map(row => Number(row[1]));
    assert.equal(epsilon, 2.5);
    for (const tag of ["o", "m", "l", "b"]) assert.deepEqual(far.filter(r => r[0] === tag), table.filter(r => r[0] === tag));
    const [count, wrong] = await replay(far, { ...lighting, epsilon });
    farDiffer = wrong;
    assert.equal(count, 616);
    assert.ok(wrong <= 6, `${wrong} pixels differ with the scene epsilon`);
    const [, usual] = await replay(far, lighting);
    // Outside the bound that the replay accepts.
    assert.ok(usual > 6, `${usual} pixels show the epsilon`);
}
// The integrators that camera_shader.cuh does not dispatch leave a surface black under compiledQuirks, as
// optix-integrators.csv shows for camera_raygen.cu (optix_camera.rs); misses keep the background.
{
    const view = { ...lighting, width: 22, height: 14, fov: 1.5, position: [0.2, -0.1, 0.3], fog: true };
    const legacy = await sensors.colorCamera(view);
    let hits = 0;
    for (const integrator of ["volumetric", "transient", "timegated", "mitransient"]) {
        const frame = await sensors.colorCamera({ ...view, integrator, compiledQuirks: true });
        for (let i = 0; i < 22 * 14; i++) {
            const at = [i % 22, Math.floor(i / 22)];
            if (legacy.distance(...at) > 0) {
                // The normal of the payload is zero (a sign may remain from the turn to screen axes).
                assert.ok([...frame.color(...at), ...frame.albedo(...at), ...frame.normal(...at)].every(x => x === 0));
                hits++;
            } else {
                assert.deepEqual(frame.color(...at), legacy.color(...at));
            }
        }
        // The documented estimators see the surfaces.
        const lit = await sensors.colorCamera({ ...view, integrator });
        let seen = 0;
        for (let i = 0; i < 22 * 14; i++) {
            const at = [i % 22, Math.floor(i / 22)];
            seen += legacy.distance(...at) > 0 && lit.color(...at).some(x => x > 0);
        }
        assert.ok(seen > 0, integrator);
    }
    assert.ok(hits > 100, `${hits} hits`);
}
sensors.dispose();

// Images, a sky and a seed in the wrapper.
const other = await rayWorld(createSystem, source);
const { options, ...studio } = photo;
const camera = await other.raySensors(studio);
const [first, again, seeded] = [await camera.colorCamera(options), await camera.colorCamera(options),
    await camera.colorCamera({ ...options, seed: 9 })];
assert.deepEqual(first.data, again.data);
// Without a gamma the camera uses the 2.2 of ChCameraSensor (options set 2.2), not 1.
const { gamma: _, ...defaultGamma } = options;
assert.equal(options.gamma, 2.2);
assert.deepEqual((await camera.colorCamera(defaultGamma)).data, first.data);
assert.notDeepEqual((await camera.colorCamera({ ...options, gamma: 1 })).data, first.data);
assert.notDeepEqual(first.data, seeded.data);
// compiledQuirks applies the fog of the scene to a physical camera whatever `fog` says, as phys_cam_raygen.cu:32 does. The
// table replay above reads the first world only, whose fog scattering is zero.
{
    const foggy = { ...options, fog: false, fogScattering: 0.2, fogColor: [0.9, 0.9, 0.9] };
    const fogged = await camera.colorCamera({ ...foggy, fog: true });
    assert.notDeepEqual(fogged.data, (await camera.colorCamera(foggy)).data);
    assert.deepEqual(fogged.data, (await camera.colorCamera({ ...foggy, compiledQuirks: true, physical: true })).data);
    assert.notDeepEqual(fogged.data, (await camera.colorCamera({ ...foggy, compiledQuirks: true })).data);
}
assert.equal(first.rgba().length, 4 * options.width * options.height);
assert.ok(first.data.every(Number.isFinite));
const plain = await camera.colorCamera({ ...options, fog: false, background: [0.25, 0.5, 1], gamma: 2 });
assert.ok(plain.data.some((v, i) => i % 10 === 0 && Math.abs(v - 0.5) < 1e-12));
for (const bad of [{ integrator: "mitsuba" }, { lights: [{ type: "laser" }] }, { lights: [{ type: "environment", map: 7 }] },
    { factor: 0 }, { gamma: 0 }, { maxDepth: 10 }, { fogScattering: -1 }]) {
    await assert.rejects(async () => camera.colorCamera({ ...options, ...bad }), RangeError);
}
await assert.rejects(other.raySensors({ materials: [{ textures: { diffuse: 0 } }] }), RangeError);
// The first scene of optix-volume.csv is the same scene, and material 2 is one of a volume: rays end there without light.
let volumeDiffer;
{
    const all = (await readFile(new URL("optix-volume.csv", import.meta.url), "utf8")).split("\nw,1\n")[0].split("\n").map(row => row.split(","));
    for (const tag of ["o", "m", "l", "b"]) assert.deepEqual(all.filter(r => r[0] === tag), table.filter(r => r[0] === tag));
    assert.deepEqual(all.filter(r => r[0] === "h"), [["h", "2", "10"]]);
    const scene = await world.raySensors({ materials: materials.map(m => m === palette[2] ? { ...m, reflectance: "vdbvol" } : m) });
    const [count, wrong] = await replay(all, lighting, scene);
    volumeDiffer = wrong;
    assert.equal(count, 616);
    assert.ok(wrong <= 6, `${wrong} pixels differ with a volume`);
    // SchlickPhase, with the bound of optix_camera.rs.
    const phases = (await readFile(new URL("optix-phase.csv", import.meta.url), "utf8")).trim().split("\n");
    assert.equal(phases.length, 25);
    for (const row of phases) {
        const [cosine, k, expected] = row.split(",").map(v => Math.fround(Number(v)));
        const roundings = 5 + k * k / (1 - k * k) + 2 * Math.abs(k * cosine) / (1 - k * cosine);
        assert.ok(Math.abs(scene.schlickPhase(cosine, k) / expected - 1) <= 1.01 * roundings * 2 ** -24, row);
    }
    for (const bad of [[1.1, 0], [0, 1], [0, -1], [NaN, 0], [0, NaN], [0]]) assert.throws(() => scene.schlickPhase(...bad), RangeError);
    // The materials without the volume give other images.
    const plain = await world.raySensors({ materials });
    const [, usual] = await replay(all, lighting, plain);
    assert.ok(usual > 6, `${usual} pixels show the volume`);
}
console.log(`ray camera: ${pixels} C++ pixels, ${differ} at an edge, ${farDiffer} with the scene epsilon, ${volumeDiffer} with a volume`);
