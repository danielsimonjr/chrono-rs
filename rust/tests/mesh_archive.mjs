import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { readMeshArchive, writeMeshArchive, parseConnectedObj,
    transformConnectedMesh, mergeConnectedMeshes } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const cpp = await readFile(new URL("mesh-archive.json",import.meta.url),"utf8");
const asset = await readMeshArchive(source,cpp);
assert.equal(asset.filename,"assets/panel.obj");
assert.deepEqual([...asset.uvIndices],[0,1,2,3,2,4]);
assert.deepEqual(asset.vertexProperties.map(p=>p.kind),["scalar","quaternion"]);
assert.deepEqual(asset.faceProperties.map(p=>p.kind),["vector","color"]);
assert.deepEqual([...asset.faceProperties[0].data],[1,2,-1,-3,0,.5]);
const rewritten = await writeMeshArchive(source,asset);
assert.deepEqual(JSON.parse(rewritten),JSON.parse(cpp));
assert.deepEqual(await readMeshArchive(source,rewritten),asset);
if (process.env.CHRONO_MESH_ARCHIVE_DUMP) {
    await writeFile(process.env.CHRONO_MESH_ARCHIVE_DUMP,rewritten);
}
const transform = await transformConnectedMesh(source,asset,[2,1,-3],[[1,0,0],[0,1,0],[0,0,1]]);
assert.equal(transform.filename,asset.filename);
const combined = await mergeConnectedMeshes(source,[asset,transform]);
assert.equal(combined.filename,"");
assert.deepEqual(await readMeshArchive(source,await writeMeshArchive(source,combined)),combined);
const plain = await parseConnectedObj(source,"v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 1 0 0\nf 1//1 2 3");
plain.filename = "部品.obj";
const restored = await readMeshArchive(source,await writeMeshArchive(source,plain));
assert.deepEqual([...restored.normalIndices],[0,-1,-1]);
assert.equal(restored.filename,plain.filename);
assert.equal(restored.uv.length,0);
for (const change of [
    m => m._version_ChTriangleMeshConnected=2,
    m => m.m_properties_per_face[0]._object_ID=m.m_properties_per_vertex[0]._object_ID,
    m => m.m_properties_per_vertex[0]._type="Unregistered",
    m => delete m.m_properties_per_vertex[0]._type,
    m => m.m_properties_per_face[1].data.pop(),
    m => m.m_face_v_indices[0].x=-1,
    m => m.m_face_col_indices[1].z=-1,
    m => m.m_face_uv_indices[0].x=99,
    m => m.m_face_mat_indices.push(2),
    m => m._reference_ID=1000000001,
    m => m.m_filename="embedded\nnewline",
]) {
    const bad = JSON.parse(cpp);
    change(bad.mesh);
    await assert.rejects(readMeshArchive(source,JSON.stringify(bad)));
}
await assert.rejects(readMeshArchive(source,cpp.replace('"mesh"','"mesh":{},"mesh"')));
await assert.rejects(writeMeshArchive(source,{...asset,filename:'"unsafe"'}));
console.log("Matched C++ connected mesh archive and validated edits and rejected records");
