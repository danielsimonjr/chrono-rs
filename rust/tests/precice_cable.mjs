// Replay of precice-cable.csv (src/tests/rust/precice-cable.sh) through Wasm: the FEA meshes of ChPreciceAdapterMbs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceMbsYaml } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-cable.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n").map(line => line.split(","));
assert.equal(lines.length, 179);
const text = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const xml = await text("cable.xml"), yaml = await text("yaml-cable.yaml");
const files = { "yaml-cable-model.yaml": await text("yaml-cable-model.yaml"),
    "yaml-cable-solver.yaml": await text("yaml-cable-solver.yaml") };
// As in precice_cable.rs: other values, velocities (data code 10) and accelerations (12).
const TOLERANCE = 1e-11, VELOCITY = 1e-9, ACCELERATION = 2 * VELOCITY / 0.001;
const bound = row => row[0] !== 14 ? TOLERANCE : row[2] === 10 ? VELOCITY : row[2] === 12 ? ACCELERATION : TOLERANCE;
const MODEL = 11, INTERFACE = 9, SOLVER = 10;  // precice::Error
const options = { xml, files, window: 0.002, initialData: true, smallForces: true, compiledQuirks: true };
let positions = 0, velocities = 0;
for (const [id, end] of [[0, 0.01], [1, 0.004]]) {
    const run = await tracePreciceMbsYaml(wasm, { ...options, yaml, end, connectivity: id === 0, output: id === 0 });
    assert.equal(run.error, null);
    // The before-step and after-step rows (2 and 5) list no body here and are not in the reference.
    const rows = run.rows.filter(r => r[0] !== 2 && r[0] !== 5);
    const expected = lines.filter(f => f[0] === String(id) && f[1] !== "51").map(f => f.slice(1).map(Number));
    assert.equal(rows.length, expected.length);
    for (const [k, row] of rows.entries()) {
        const e = expected[k];
        assert.equal(row.length, e.length);
        const error = Math.max(...row.map((v, j) => Math.abs(v - e[j]) / (1 + Math.abs(e[j]))));
        assert.ok(error <= bound(e), `case ${id}: ${row} vs ${e}`);
        if (row[0] === 14 && row[2] === 8) positions = Math.max(positions, error);
        if (row[0] === 14 && row[2] === 10) velocities = Math.max(velocities, error);
    }
    if (id > 0) continue;
    const edges = rows.find(r => r[0] === 17).slice(2);
    assert.deepEqual(edges, [0, 1, 1, 2, 2, 3, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9]);
    const nodes = new TextDecoder().decode(run.file).split("\n").filter(l => l.startsWith("FEA node"));
    const compiled = lines.filter(f => f[0] === "0" && f[1] === "51").map(f => Buffer.from(f[2], "hex").toString())
        .filter(l => l.startsWith("FEA node"));
    assert.ok(nodes.length > 0);
    assert.deepEqual(nodes.sort(), compiled.sort());
}
const list = "    - name: beam2\n    - name: beam1\n";
const refused = async (text, more = {}) => (await tracePreciceMbsYaml(wasm,
    { ...options, yaml: text, end: 0.004, ...more })).error;
assert.equal(await refused(yaml.replace(list, "    - name: beam3\n")), MODEL);
assert.equal(await refused(yaml.replace(`  meshes:\n${list}`, "")), INTERFACE);
assert.equal(await refused(yaml, { iterations: 2 }), SOLVER);
console.log(`precice_cable: ok, largest relative errors: position ${positions.toExponential(2)}, velocity ${
    velocities.toExponential(2)}`);
