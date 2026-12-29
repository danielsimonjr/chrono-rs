// Replay of precice-mbs-yaml.csv (src/tests/rust/precice-mbs-yaml.sh) through Wasm: the YAML constructor of
// ChPreciceAdapterMbs with its bodies, points, added mass, real-time flag and output file.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceMbsYaml } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-mbs-yaml.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n").map(line => line.split(","));
assert.equal(lines.length, 353);
const text = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const files = { "sphere.h5": new Uint8Array(await readFile(
    new URL("../../data/fsi-tdpf/sphere_5.0/sphere.h5", import.meta.url))) };
for (const name of ["yaml-solver.yaml", "yaml-model.yaml", "yaml-free.yaml", "yaml-ball.txt", "yaml-rotor.obj"]) {
    files[name] = await text(name);
}
// Bounds as in precice_mbs_yaml.rs: 1e-12, and for the motor-driven rotor of case 0 the residual of the joint solver.
// The accelerations of case 2 have 5e-12: the C++ itself moves by 2.0e-12 there between two of its solvers.
const TOLERANCE = 1e-12, HEAVY = 5e-12, ROTOR = 5e-9, ROTOR_ACCELERATION = 2 * ROTOR / 0.025;
const acceleration = row => row[0] === 14 && (row[2] === 12 || row[2] === 13);
const bound = (row, k) => {
    const rotor = row[0] === 2 ? k >= 5 && k < 8 : row[0] === 5 ? k >= 3 && k < 16
        : row[0] === 14 && k >= 4 && k < 4 + 3 * (row[3] === 2 ? 1 : 4);
    if (!rotor) return TOLERANCE;
    return acceleration(row) ? ROTOR_ACCELERATION : ROTOR;
};
const YAML = 1, MODEL = 11;  // precice::Error
const am = "mbs-am-static.xml";
const cases = [
    { xml: "mbs.xml", yaml: "yaml-mbs.yaml", bodies: ["rotor", "ball"], realtime: false, output: true },
    { xml: am, yaml: "yaml-am.yaml", bodies: ["first", "second"], realtime: true },
    { xml: am, yaml: "yaml-h5.yaml", bodies: ["second"], realtime: false },
];
let worst = 0;
for (const [id, { xml, yaml, bodies, realtime, output = false }] of cases.entries()) {
    const expected = lines.filter(f => f[0] === String(id) && f[1] !== "51").map(f => f.slice(1).map(Number));
    const run = await tracePreciceMbsYaml(wasm, { xml: await text(xml), yaml: await text(yaml), files, output,
        compiledQuirks: true });
    assert.equal(run.error, null);
    assert.deepEqual([run.bodies, run.realtime], [bodies, realtime]);
    assert.equal(run.rows.length, expected.length);
    for (const [k, row] of run.rows.entries()) {
        const e = expected[k];
        assert.equal(row.length, e.length);
        row.forEach((v, j) => {
            const error = Math.abs(v - e[j]) / (1 + Math.abs(e[j]));
            if (id > 0) worst = Math.max(worst, error);
            assert.ok(error <= (id === 0 ? bound(e, j) : id === 2 && acceleration(e) ? HEAVY : TOLERANCE), `case ${id} value ${j}: ${row} vs ${e}`);
        });
    }
    if (!output) {
        assert.equal(run.file.length, 0);
        continue;
    }
    const written = new TextDecoder().decode(run.file).trimEnd().split("\n");
    const compiled = lines.filter(f => f[0] === "0" && f[1] === "51").map(f => Buffer.from(f[2], "hex").toString());
    assert.equal(written.length, compiled.length);
    // The identifiers in "Body <id> '<name>'" count the objects of each process.
    const words = line => line.replace(/^Body \d+/, "Body").split(" ");
    let rotor = false;
    for (const [k, line] of written.entries()) {
        if (line.startsWith("Body ")) rotor = line.endsWith("'rotor'");
        const absolute = !rotor ? TOLERANCE : line.includes(" acc:") ? ROTOR_ACCELERATION : ROTOR;
        const a = words(line), b = words(compiled[k]);
        assert.equal(a.length, b.length);
        a.forEach((w, j) => {
            const [x, y] = [Number(w), Number(b[j])];
            if (w === "" || Number.isNaN(x)) assert.equal(w, b[j]);
            else assert.ok(Math.abs(x - y) <= 1e-5 * Math.abs(y) + absolute, `${line} vs ${compiled[k]}`);
        });
    }
}
// File, text, replacement and error of the inputs that the constructor rejects, from case 3 on.
const bad = [
    ["yaml-am.yaml", "    - name: second\n  added_mass", "    - name: third\n  added_mass", MODEL],
    ["yaml-am.yaml", "  added_mass:", "  other_mass:", YAML],
    ["yaml-h5.yaml", "    h5_filename: sphere.h5", "    h5_filename: sphere.h5\n    frame: INERTIAL", YAML],
    ["yaml-am.yaml", "      - name: first\n        data", "      - name: second\n        data", YAML],
    ["yaml-am.yaml", "    blocks:", "    parts:", YAML],
    ["yaml-am.yaml", "    frame: body", "    frame: world", YAML],
    ["yaml-am.yaml", "      - name: first\n        location", "      - name: second\n        location", YAML],
];
for (const [k, [name, from, to, error]] of bad.entries()) {
    assert.deepEqual(lines.filter(f => f[0] === String(3 + k)), [[String(3 + k), "99"]]);
    const yaml = await text(name);
    assert.ok(yaml.includes(from));
    const run = await tracePreciceMbsYaml(wasm, { xml: await text(am), yaml: yaml.replace(from, to), files });
    assert.deepEqual([run.error, run.rows.length], [error, 0], `case ${3 + k}`);
}
// A speed drive under HHT carries state outside the coupling checkpoint.
// The same input with a torque drive does not need that state.
{
    const solver = files["yaml-solver.yaml"].replace("Euler_implicit_linearized", "HHT").replace("Barzilai_Borwein", "SPARSE_LU");
    const xml = await text("mbs.xml"), yaml = await text("yaml-mbs.yaml");
    const run = model => tracePreciceMbsYaml(wasm, { xml, yaml, end: 0.05,
        files: { ...files, "yaml-solver.yaml": solver, "yaml-model.yaml": model } });
    const model = files["yaml-model.yaml"];
    const rejected = await run(model);
    assert.deepEqual([rejected.error, rejected.rows.length], [MODEL, 0]);
    assert.equal((await run(model.replace("actuation_type: SPEED", "actuation_type: FORCE"))).error, null);
}
// An absent model file, then a file above 32 MiB.
const input = { xml: await text(am), yaml: await text("yaml-am.yaml") };
assert.equal((await tracePreciceMbsYaml(wasm, { ...input })).error, MODEL);
await assert.rejects(tracePreciceMbsYaml(wasm, { ...input, files: { big: new Uint8Array((32 << 20) + 1) } }));
console.log(`precice_mbs_yaml: ok, largest relative error without a joint ${worst.toExponential(2)}`);
