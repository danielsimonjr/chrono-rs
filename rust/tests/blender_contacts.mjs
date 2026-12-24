// Optional argv[3] is OUT from src/tests/rust/blender-contacts.sh.
import assert from "node:assert/strict";
import { readFile, mkdir, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("blender-contacts.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 15);
const model = await createVisualModel(source);
const scene = { resolution: [128,96], cameras: [{ position: [0,.5,4], aim: [0,.5,0], angleDeg: 48 }] };
const fixed = [.125,.75,.25];
const styles = [
    { type: "arrow", length: { perNewton: .012 }, width: .045, color: "force" },
    { type: "bar", length: .6, width: { perNewton: .001 }, color: fixed },
    { type: "sphere", size: { perNewton: .003 }, color: fixed },
];

function compare(values, expected) {
    assert.equal(values.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(x - values[i]) <= Math.max(1, Math.abs(x))*5e-6,
        values[i] + " vs " + x));
}

for (const [mode, folder] of ["arrows","bars","spheres"].entries()) {
    const hits = [0,1,2,3].map(t => rows.filter(r => r[0] === mode && r[1] === t));
    assert.deepEqual(hits.map(h => h.length), [2,1,0,2]);
    const frameContacts = hits.map(frame => frame.map(row => ({
        pointA: row.slice(3,6), normal: row.slice(6,9), force: row.slice(9,12),
    })));
    const contactStyle = { ...styles[mode], range: [0,100] };
    const files = model.exportBlender(hits.map(() => []), { scene, frameContacts, contactStyle });
    assert.equal(files.length, 5);
    for (const [i, frame] of hits.entries()) {
        const script = files[i+1].text;
        if (!frame.length) {
            assert.equal(script, "");
            continue;
        }
        const row = frame[0];
        assert.equal(row.length, 40);
        assert.ok(script.startsWith("if chrono_view_contacts:"));
        const data = JSON.parse(script.split("np.array(")[1].split(")")[0].replace(/,\s*\]/,"]"));
        assert.equal(data.length, frame.length);
        frame.forEach((hit, j) => {
            assert.equal(hit[2], j);
            compare(data[j], hit.slice(12,22));
        });
        const base = script.split("update_make_glyphs(glyphsetting, 'contacts',")[1].split(", list(")[0];
        compare(base.replace(/[()]/g,"").split(",").map(Number), row.slice(33));
        assert.ok(script.includes("min=0.0, max=100.0, per_instance=True"));
        assert.ok(script.includes(row[26] ? "color_type='PROPERTY'" : "const_color=(0.125,0.75,0.25)"));
        if (mode === 2) {
            // Original sphere selection emits default vector style instead.
            assert.deepEqual(row.slice(22,26), [1,.1,0,.001]);
            assert.ok(script.includes("glyph_type='POINT', width_type='PROPERTY', width_scale=0.003"));
        } else {
            assert.ok(script.includes("glyph_type='VECTOR LOCAL'"));
            for (const [name, k] of [["length",22],["width",24]]) {
                assert.ok(script.includes(name + "_type='" + (row[k] ? "PROPERTY" : "CONST") + "'"));
                assert.ok(script.includes(name + "_scale=" + row[k+1] + ","));
            }
            assert.ok(script.includes("do_tip=" + (row[32] ? "True" : "False")));
        }
    }
    if (process.argv[3]) {
        const out = resolve(process.argv[3], folder, "wasm");
        await mkdir(resolve(out, "output"), { recursive:true });
        for (const file of files) await writeFile(resolve(out, file.path), file.text);
    }
}

const hit = {pointA:[1,2,3], normal:[1,0,0], force:[1,2,3]};
const submit = (row, contactStyle) => model.exportBlender([[]], {scene,frameContacts:[row],contactStyle})[1].text;
for (const invalid of [{normal:[0,0,0]}, {force:[Infinity,0,0]}, {pointA:[1,2]}, {force:undefined}])
    assert.throws(() => submit([{ ...hit, ...invalid }]));
for (const style of [{type:"bad"}, {width:-.1}, {length:{perNewton:0}}, {color:[0,2,0]}, {range:[3,3]},
    {type:"sphere",width:.2}, {size:.3}, {length:Infinity}, {type:"arrow",script:"unsafe()"}])
    assert.throws(() => submit([hit],style));
assert.throws(() => model.exportBlender([[]],{scene,frameContacts:[]}));
assert.throws(() => submit(Array(100001).fill(hit)));
assert.equal(submit([{...hit,force:[1e-8,1e-8,-1e-8]}]), "");
assert.ok(submit([{...hit,force:[1e-8,1e-8,-1.01e-8]}]).includes("loc_rot"));

// Combine contacts with an ordinary visible object and per-frame materials.
const mesh = model.addMesh({positions:[0,0,0,1,0,0,0,1,0],indices:[0,1,2]},model.addMaterial());
model.addInstance(mesh);
const mixed = model.exportBlender([[{}],[{}]], { up:"Z", frameMaterials:[[{}],[{}]],frameContacts:[[hit],[]] });
assert.ok(mixed[1].text.includes("make_chrono_object_assetlist"));
assert.ok(mixed[1].text.includes("update_make_glyphs(glyphsetting, 'contacts',(0.0,0.0,0.0),(1.0,0.0,0.0,0.0)"));
assert.ok(mixed[2].text.includes("chrono_frame_materials.append"));
assert.ok(!mixed[2].text.includes("update_make_glyphs"));

// Bypass the wrapper to check contact packet boundaries. Supply a camera so
// that even a model without meshes can render forces.
const wasm = (await WebAssembly.instantiate(source)).exports;
const packet = [1,1,.012,0,.045,0,0,0,0,0,100, 1, ...hit.pointA, ...hit.normal, ...hit.force];
const tail = [128,96,.001,0,0,0,1,0, 0,.04, -1,0,.5,4,0,.5,0,0,1,0,48,0, 0,0];
function raw(values, size = values.length) {
    const data = [...values, ...tail];
    const offset = wasm.mesh_values(data.length);
    new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
    wasm.input_buffer(0);
    return wasm.visual_blender_contacts(0,0,1,1,size);
}
for (let i=0; i<packet.length; i++) assert.equal(raw(packet.slice(0,i)), 0);
for (const [index, bad] of [[0,3],[1,2],[5,NaN],[9,100],[11,.5],[11,100001],[15,0],[20,Infinity]]) {
    const values = packet.slice();
    values[index] = bad;
    assert.equal(raw(values), 0);
}
assert.equal(raw(packet, 0xffffffff), 0);
assert.equal(raw([...packet, 1]), 0);
assert.ok(raw(packet) > 0);
