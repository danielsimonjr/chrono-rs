// Supply blender-scene.sh's OUT after the Wasm path to write the Blender scripts.
import assert from "node:assert/strict";
import { readFile, mkdir, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-scene.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 4);

function compare(text, prefix, expected) {
    const line = text.split("\n").find(line => line.startsWith(prefix));
    assert.ok(line, prefix);
    const actual = line.slice(prefix.length).split(",", expected.length).map(x => Number(x.replace(/[()]/g, "")));
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 5e-6, prefix + actual[i]));
}

const frames = [[{}], [{ position: [.25, -.125, .5], rotation: [.8, 0, .6, 0] }]];
const primary = { position: [0, 0, 4], aim: [0, 0, 0], angleDeg: 50 };
const light = { body: 0, position: [.5, .25, 2], color: [1, .875, .75], energy: 400, castShadow: false };
for (const [mode, folder] of ["standard", "custom"].entries()) {
    const custom = Boolean(mode);
    const base = process.argv[3] ? resolve(process.argv[3], folder) : "/images";
    const model = await createVisualModel(source);
    const mat = model.addMaterial();
    const mesh = model.addMesh({ positions: [-1,-1,0, 1,-1,0, 1,1,0, -1,1,0], indices: [0,1,2, 2,3,0] }, mat);
    model.addInstance(mesh, { wireframe: custom });
    const uvMaps = [{ mesh, coords: [0,0, 1,0, 1,1, 0,1] }];
    const frameMaterials = ["first", "second"].map(name => [{
        diffuseTexture: base + "/" + name + ".png", roughness: .75,
    }]);
    const scene = {
        resolution: [96, 64], wireframeThickness: .0625,
        ...(custom ? { itemAxes: .25, assetAxes: .03, frame: { position: [1, 2, 3], rotation: [.8, 0, .6, 0] } } : {}),
        cameras: [{ ...primary, orthographic: custom }, {
            body: 0, position: [1, 2, 3], aim: [.125, .25, -.5], up: [0, 1, 1],
            angleDeg: 37, orthographic: !custom,
        }],
        lights: [light],
    };
    const files = model.exportBlender(frames, { uvMaps, frameMaterials, scene });
    assert.equal(files.length, 3);
    const assets = files[0].text;
    assert.equal(assets.match(/bpy.ops.object.camera_add/g).length, 2);
    assert.ok(assets.includes("bpy.context.scene.camera = new_object"));
    assert.equal(assets.includes("chrono_view_item_csys = True"), custom);
    assert.equal(assets.includes("chrono_view_asset_csys = True"), custom);
    for (let t = 0; t < 2; t++) {
        const row = rows[mode * 2 + t];
        const script = files[t+1].text;
        assert.equal(row.length, 38);
        assert.deepEqual(row.slice(0, 2), [mode, t]);
        assert.ok(script.includes(frameMaterials[t][0].diffuseTexture));
        compare(assets, "bpy.context.scene.render.resolution_x = ", [row[2]]);
        compare(assets, "bpy.context.scene.render.resolution_y = ", [row[3]]);
        if (custom) compare(assets, "new_object.modifiers.new(name='wireframe', type='WIREFRAME').thickness = ", [row[4]]);
        compare(script, "make_chrono_object_assetlist('body_0',", row.slice(5,12));
        for (const [i, text, name] of [[12, assets, "default_camera"], [21, script, "camera_1"]]) {
            compare(assets, "new_object.data." + (row[i] ? "ortho_scale" : "angle") + "=", [row[i+1]]);
            compare(text, "update_camera_coordinates('" + name + "',", row.slice(i+2,i+9));
        }
        compare(script, "chrono_cameras.objects['light_0'].location = ", row.slice(30, 33));
        compare(assets, "lamp.color = ", row.slice(33, 36));
        compare(assets, "lamp.energy = ", [row[36]]);
        assert.equal(assets.includes("lamp.use_shadow = False"), !row[37]);
    }
    if (process.argv[3]) {
        await mkdir(resolve(base, "wasm", "output"), {recursive: true});
        for (const file of files) await writeFile(resolve(base, "wasm", file.path), file.text);
    }
    const submit = scene => model.exportBlender(frames, { scene });
    for (const bad of [{ resolution: [96] }, {resolution: [3,64]}, { itemAxes: 0 }, { wireframeThickness: NaN },
        { frame: { rotation: [0,0,0,0] } }, { cameras: [primary,primary] }, { arbitraryScript: "cmd()" }])
        assert.throws(() => submit(bad));
    for (const bad of [{ body: 1 }, { body: -1 }, { angleDeg: 179 }, { up: [0,0,1] }, { aim: [0,0,4] },
        { orthographic: 2 }, { position: [NaN,0,0] }])
        assert.throws(() => submit({ cameras: [{ ...primary, ...bad }] }));
    for (const bad of [{ body: 1 }, { energy: -1 }, { color: [1.1,0,0] }, { castShadow: "False" }])
        assert.throws(() => submit({ lights: [{ ...light, ...bad }] }));
    const fixed = submit({ lights: [{ ...light, body: undefined }] });
    assert.ok(fixed[0].text.includes("objects['light_0'].location"));
    assert.ok(!fixed[1].text.includes("objects['light_0']"));
    assert.deepEqual(submit({}), model.exportBlender(frames));
}

// A malformed scene header must also fail at the raw ABI, before any
// generated text is returned. Keep the original mapped format separate.
const wasm = (await WebAssembly.instantiate(source)).exports;
function put(data) {
    const offset = wasm.mesh_values(data.length);
    new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
}
const pose = [0,0,0, 1,0,0,0];
assert.equal(wasm.visual_material(-1,1,1,1,1), 0);
put([0,0,0, 1,0,0, 0,1,0, 0,1,2]);
assert.equal(wasm.visual_mesh_add(3,1,0), 0);
put(pose);
assert.equal(wasm.visual_add_instance(0,0), 0);
// Header: resolution, wire, item and asset axes, frame flag, cameras, lights, COG show and size.
const packet = [96,64,.125,0,0,1,1,1, 0,.04, ...pose,
    -1,0,0,4,0,0,0,0,1,0,50,0,
    0,1,2,3,1,1,1,200,1, ...pose, 0,0];
function submit(values) {
    put(values);
    wasm.input_buffer(0);
    return wasm.visual_blender_scene(0,1,1,1);
}
for (let i=0; i<packet.length; i++) assert.equal(submit(packet.slice(0,i)), 0);
for (const [i,v] of [[5,2], [6,1025], [7,-1], [8,2], [17,-2], [28,2], [29,1.5], [33,1.00000001], [37,NaN]]) {
    const invalid = packet.slice();
    invalid[i] = v;
    assert.equal(submit(invalid), 0);
}
assert.ok(submit(packet)>0);
// SetShowCOGs: a shown COG needs a positive size; the stored setting writes nothing.
const shown = packet.slice();
shown[8] = 1;
shown[9] = 0.1;
assert.ok(submit(shown) > 0);
shown[9] = -1;
assert.equal(submit(shown), 0);
