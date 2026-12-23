// ChLoadNodeXYZBodySpring on the ChNodeFEAxyzD nodes of an ANCF 3423 shell and a free body through WebAssembly
// (fea_mixed_gradient.rs, src/tests/rust/fea-mixed-gradient.sh): the compiled load is refused on a node with a slope,
// the compiled body of the table turns free of the spring torque, and the documented springs step and turn it.
// Tolerance as in fea_mixed_gradient.rs: 1e-12 on the free rotation.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const TOL = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-mixed-gradient.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const inertia = [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]];
const bodyRow = rows.find(r => r[0] === 1 && r[2] === 4);

async function build() {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, 0] });
    for (const r of rows.filter(r => r[0] === 1)) {
        const [kind, np, nv] = r[2] === 1 ? ["xyzD", 6, 6] : ["xyzrot", 7, 6];
        assert.equal(mesh.addNode(kind, { x: r.slice(3, 3 + np), v: r.slice(3 + np, 3 + np + nv) }, [0, 3].includes(r[1])), r[1]);
    }
    mesh.setMass(4, 2, inertia);
    mesh.addShellAncf([0, 1, 2, 3], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers: [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }] });
    return mesh;
}

const mesh = await build();
const before = Array.from(mesh.residual());
assert.throws(() => mesh.addBodySpring(2, 4, { stiffness: 0.03, compiledQuirks: true }));
assert.throws(() => mesh.addBodySpring(2, 4, { stiffness: 0.03, stiff: true, compiledQuirks: true }));
assert.throws(() => mesh.addBodySpring(4, 4, { stiffness: 1 }));
assert.deepEqual(Array.from(mesh.residual()), before);
assert.equal(mesh.addBodySpring(2, 4, { stiffness: 0.03, damping: 0.001, rest: 0.1 }), 0);
assert.equal(mesh.addBodySpring(1, 4, { stiffness: 0.02, damping: 0.0005, rest: 0.05, application: [0.05, -0.02, 0.01] }), 1);

const alone = await createMixedMesh(module, { gravity: [0, 0, 0] });
alone.addNode("xyzrot", { x: bodyRow.slice(3, 10), v: bodyRow.slice(10, 16) });
alone.setMass(0, 2, inertia);
let free = 0, departed = 0;
for (let step = 1; step <= 40; step++) {
    mesh.step(1e-3);
    alone.step(1e-3);
    const r = rows.find(r => r[0] === 2 && r[1] === step);
    const want = [...r.slice(54, 58), ...r.slice(61, 64)];
    const a = alone.node(0, "xyzrot"), d = mesh.node(4, "xyzrot");
    [...a.x.slice(3, 7), ...a.v.slice(3, 6)].forEach((x, i) => { free = Math.max(free, Math.abs(x - want[i])); });
    [...d.x.slice(3, 7), ...d.v.slice(3, 6)].forEach((x, i) => { departed = Math.max(departed, Math.abs(x - want[i])); });
}
console.log("free body", free.toExponential(2), "documented rows", departed.toExponential(2));
assert.ok(free <= TOL && departed > 1e-4);
console.log("fea_mixed_gradient.mjs: ok");
