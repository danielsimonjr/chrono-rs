// The internal state of ChMesh through WebAssembly: the fixture of fea_mesh_checkpoint.rs (fea-mixed-checkpoint.csv, option
// --checkpoint of src/tests/rust/fea-mixed-step.sh), with the same tolerance of 1e-9 relative to the largest value of a record.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { build, table } from "./common/fea_mixed.mjs";

const TOLERANCE = 1e-9;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = await table("fea-mixed-step.csv");
const records = new Map((await table("fea-mixed-checkpoint.csv")).map(([id, ...values]) => [id, values]));
const mesh = (await build(module, rows, false)).mesh;
let [samples, largest] = [0, 0];
const check = (what, got, expected) => {
    assert.equal(got.length, expected.length, what);
    const scale = Math.max(...expected.map(Math.abs));
    const error = Math.max(...got.map((g, i) => Math.abs(g - expected[i]))) / scale;
    assert.ok(error <= TOLERANCE, `${what}: ${error}`);
    largest = Math.max(largest, error);
    samples += got.length;
};
// The block of the port from one of Chrono: node 0 of the port, the fixed body that ChMesh does not hold, counts as a node and as
// a fixed one, has the first block (index, length, eight rates) and shifts the indices of the others.
const body = mesh.internalState().slice(4, 14);
const withBody = chrono => {
    const block = [chrono[0] + 1, chrono[1], chrono[2] + 1, chrono[3] + 1, ...body, ...chrono.slice(4)];
    for (let k = 0, at = 14; k < chrono[3]; k++, at += 2 + block[at + 1]) block[at]++;
    return block;
};
const strain = [60, 65];
const advance = m => {
    m.step(1e-3);
    const { x, v } = m.state();
    return [...x, ...v];
};
const saved = withBody(records.get(33));
assert.equal(Number(mesh.supportsCheckpoint()), records.get(35)[0]);
check("new mesh", mesh.internalState(), withBody(records.get(34)));
for (let k = 0; k < 10; k++) advance(mesh);
check("x", mesh.state().x, records.get(30));
check("v", mesh.state().v, records.get(31));
check("a", mesh.accelerations(), records.get(32));
check("block", mesh.internalState(), saved);
for (const [what, part] of [["rates", [14, 54]], ["enhanced strain", strain]])
    check(what, mesh.internalState().slice(...part), saved.slice(...part));
const second = (await build(module, rows, false)).mesh;
second.setState({ x: records.get(30), v: records.get(31) });
second.setAccelerations(records.get(32));
second.loadInternalState(saved);
check("loaded block", second.internalState(), saved);

// Refused blocks leave the mesh as it was.
const before = [second.state(), second.accelerations(), second.internalState()];
const moved = saved.with(47, saved[47] + 0.5);
for (const block of [[], saved.slice(0, -1), [...saved, 0], moved.with(0, 20), moved.with(1, 3), moved.with(2, 7),
    moved.with(44, 21), moved.with(45, 7), moved.with(46, NaN), moved.with(55, 4), moved.with(57, 2), moved.with(60, Infinity)]) {
    assert.throws(() => second.loadInternalState(block));
    assert.deepEqual([second.state(), second.accelerations(), second.internalState()], before);
}
for (let k = 1; k <= 10; k++) {
    check("same mesh", advance(mesh), records.get(40 + k));
    check("restart", advance(second), records.get(60 + k));
}
console.log(`fea-mixed-checkpoint.csv: ${samples} samples, largest relative error ${largest}`);

// The mesh of a system: a copy of the scene that takes the state of the mesh and of the body goes on in the same way.
{
    const scene = async () => {
        const world = await createSystem(module, [0, 0, -9.81]);
        const spot = { x: [0, 0, 0, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] };
        const id = world.addMesh(m => {
            m.addNode("xyzrot", spot, true);
            m.addNode("xyzrot", { ...spot, x: [0.5, 0, 0, 1, 0, 0, 0] });
            m.addEulerBeam([0, 1], { widthY: 0.02, widthZ: 0.03, density: 1000, young: 1e8, shear: 4e7, alpha: 0.05, beta: 0.002 });
        });
        return { world, mesh: world.mesh(id) };
    };
    const [a, b] = [await scene(), await scene()];
    for (let k = 0; k < 10; k++) a.world.step(1e-3);
    b.mesh.setState(a.mesh.state());
    b.mesh.setAccelerations(a.mesh.accelerations());
    b.mesh.loadInternalState(a.mesh.internalState());
    for (let k = 0; k < 10; k++) {
        a.world.step(1e-3);
        b.world.step(1e-3);
    }
    const [p, q] = [a.mesh.state(), b.mesh.state()];
    assert.ok(p.x.every((x, i) => Math.abs(x - q.x[i]) < 1e-12) && p.v.every((x, i) => Math.abs(x - q.v[i]) < 1e-9));
    assert.ok(Math.abs(p.x[2]) > 1e-6);
}
