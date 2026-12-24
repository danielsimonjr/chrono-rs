// Replay of precice-sph.csv (src/tests/rust/precice-sph.sh) through Wasm: ChPreciceAdapterSph on the scripted fluid of
// precice-sph-mock.hpp, then on the SPH driver.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceSphYaml } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-sph.csv", import.meta.url), "utf8");
const all = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(all.length, 249);
const text = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const TOLERANCE = 1e-14;  // relative, as in precice_sph.rs
const YAML = 1, GRAVITY = 6, INVALID = 7, INTERFACE = 9, SOLVER = 10;  // precice::Error
const xml = await text("sph.xml"), full = await text("yaml-sph.yaml");
const files = { "yaml-ball.txt": await text("yaml-ball.txt"), "yaml-net.txt": await text("yaml-net.txt") };
const nodes = "      mesh_type: FEA_MESH_NODES\n      read_data:\n        - name: ";
const last = "type: LINEAR_ACCELERATIONS\n      write_data:\n        - name: ";
const bad = [
    ["        - [4, 2]", "        - [5, 2]", INVALID],
    ["        - [3, 2]\n", "", INVALID],
    ["node_directions: average", "node_directions: exact", YAML],
    ["bce_pattern_1D: STAR", "bce_pattern_1D: CROSS", YAML],
    ["      points: yaml-ball.txt\n", "", YAML],
    [`${nodes}Position\n          type: POSITIONS`, `${nodes}Rotation\n          type: ROTATIONS`, INTERFACE],
    [`${last}Force\n          type: FORCES`, `${last}Torque\n          type: TORQUES`, INTERFACE],
    ["type: POSITIONS", "type: DISPLACEMENTS", INTERFACE],
    ["mesh_type: RIGID_BODY_REFS", "mesh_type: RIGID_BODY_POINTS", INTERFACE],
    ["  meshes:", "  unused:", INTERFACE],
];
const cases = [
    { yaml: full, end: 0.2, initialData: true },
    { yaml: full, end: 0.1, accelerate: true },
    { yaml: await text("yaml-sph-part.yaml"), end: 0.1 },
    { yaml: full, end: 0.1, iterations: 2, error: SOLVER },
    ...bad.map(([from, to, error]) => {
        assert.ok(full.includes(from), from);
        return { yaml: full.replace(from, to), end: 0.1, error };
    }),
];
let worst = 0;
for (const [id, { error = null, ...options }] of cases.entries()) {
    const run = await tracePreciceSphYaml(wasm, { xml, files, scripted: true, compiledQuirks: true, ...options });
    assert.equal(run.error, error, `case ${id}`);
    let expected = all.filter(r => r[0] === id).map(r => r.slice(1));
    if (error !== null) assert.deepEqual(expected.pop(), [99]);
    // The C++ registers the meshes before the bad one, and checks the nodes after it added a bad cable.
    if (error === INTERFACE) expected = expected.filter(r => r[0] !== 15);
    if (error === INVALID) expected = expected.slice(0, run.rows.length);
    assert.equal(run.rows.length, expected.length, `case ${id}`);
    for (const [k, row] of run.rows.entries()) {
        assert.equal(row.length, expected[k].length);
        row.forEach((v, j) => assert.ok((worst = Math.max(worst, Math.abs(v - expected[k][j]) /
            (1 + Math.abs(expected[k][j])))) <= TOLERANCE, `case ${id}: ${row} vs ${expected[k]}`));
    }
    if (id === 0) assert.deepEqual([run.name, run.bodies, run.meshes, run.file.length], ["scripted", 2, 2, 0]);
}
// The SPH driver: a sphere held in a tank; the written force is the buoyancy.
const tank = { xml, yaml: await text("yaml-sph-tank.yaml"), window: 0.002, end: 0.004, output: true,
    files: { "yaml-sph-model.yaml": await text("yaml-sph-model.yaml"),
        "yaml-sph-solver.yaml": await text("yaml-sph-solver.yaml") } };
const run = await tracePreciceSphYaml(wasm, tank);
assert.equal(run.error, null);
assert.deepEqual([run.name, run.bodies, run.meshes, run.file.length], ["tank", 1, 0, 0]);
assert.ok(run.particles > 100 && run.memoryBytes < 96 * 2 ** 20, `${run.particles} ${run.memoryBytes}`);
const forces = run.rows.filter(r => r[0] === 14 && r[2] === 1).map(r => r.slice(4));
assert.equal(forces.length, 4);
assert.ok(forces.every(f => f[2] > 0), `${forces}`);
const moving = tank.yaml.replace("  gravity:",
    "  frame_acceleration:\n    direction: [1, 0, 0]\n    function:\n      type: CONSTANT\n      value: 1\n  gravity:");
assert.equal((await tracePreciceSphYaml(wasm, { ...tank, yaml: moving })).error, GRAVITY);
await assert.rejects(tracePreciceSphYaml(wasm, { ...tank, end: 0.4 }));  // 400 passes
console.log(`precice_sph: ok, largest relative error ${worst.toExponential(2)}, buoyancy ${forces.at(-1)[2].toFixed(3)} N`);
