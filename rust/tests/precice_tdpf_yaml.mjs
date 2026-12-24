// Replay of precice-tdpf-yaml.csv (src/tests/rust/precice-tdpf-yaml.sh) through Wasm: the YAML constructor of
// ChPreciceAdapterTdpf and its empty OnWriteOutput.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceTdpfYaml } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-tdpf-yaml.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 37);
const TOLERANCE = 1e-11;  // relative, as in precice_tdpf_yaml.rs
const YAML = 1, MODEL = 11;  // precice::Error
const names = ["yaml-tdpf.yaml", "yaml-tdpf-model.yaml", "yaml-tdpf-solver.yaml", "tdpf.xml"];
const texts = Object.fromEntries(await Promise.all(names.map(async name =>
    [name, await readFile(new URL(`precice/${name}`, import.meta.url), "utf8")])));
const oswec = new Uint8Array(await readFile(new URL("../../data/fsi-tdpf/oswec/oswec.h5", import.meta.url)));
const run = (changed = {}) => {
    const { "yaml-tdpf.yaml": yaml, "tdpf.xml": xml, ...files } = { ...texts, ...changed };
    return tracePreciceTdpfYaml(wasm, { xml, yaml, files: { ...files, "oswec.h5": oswec }, end: 0.4, output: true,
        compiledQuirks: true, initialData: true });
};
const done = await run();
assert.equal(done.error, null);
assert.deepEqual([done.name, done.bodies], ["oswec_fluid", 2]);
assert.deepEqual(done.visualization, { updateFps: 25, type: "HEIGHT", map: "BLUE", min: -1.5, max: 1.25 });
// oswec.h5 has 28 MB.
assert.ok(done.memoryBytes < 96 * 2 ** 20, `${done.memoryBytes}`);
const expected = rows.filter(r => r[0] === 0).map(r => r.slice(1));
assert.deepEqual(expected.pop(), [41, 1, done.file.length]);
assert.equal(done.rows.length, expected.length);
let worst = 0;
for (const [k, row] of done.rows.entries()) {
    assert.equal(row.length, expected[k].length);
    row.forEach((v, j) => assert.ok((worst = Math.max(worst, Math.abs(v - expected[k][j]) / (1 + Math.abs(expected[k][j]))))
        <= TOLERANCE, `${row} vs ${expected[k]}`));
}
const bad = [
    ["yaml-tdpf.yaml", "      location: [0, 0, -10.9]", "      place: [0, 0, -10.9]", YAML],
    ["yaml-tdpf.yaml", "  interfaces:", "  meshes:", YAML],
    ["yaml-tdpf-model.yaml", "h5_file: oswec.h5", "h5_file: absent.h5", MODEL],
];
for (const [k, [name, from, to, error]] of bad.entries()) {
    assert.deepEqual(rows.filter(r => r[0] === 1 + k), [[1 + k, 99]]);
    assert.ok(texts[name].includes(from));
    const refused = await run({ [name]: texts[name].replace(from, to) });
    assert.deepEqual([refused.error, refused.rows.length, refused.name], [error, 0, null], `case ${1 + k}`);
}
console.log(`precice_tdpf_yaml: ok, largest relative error ${worst.toExponential(2)}`);
