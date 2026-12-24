// Replay of the C++ RigidTire on a fixed box floor through Wasm: the same CSV file and
// the same tolerances as tire_rigid.rs, which documents them and what is not replayed. The mass
// and inertia rows are replayed natively only: Wasm has no read of the spindle inertia.
// Generator: src/tests/rust/tire-rigid.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = await read("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const cylinder = await read("../../data/vehicle/hmmwv/tire/HMMWV_RigidTire.json");
const meshTire = await read("../../data/vehicle/hmmwv/tire/HMMWV_RigidMeshTire.json");
const prism = await read("tire-rigid-prism.obj");
const rows = (await read("tire-rigid.csv")).trim().split("\n").map(line => {
    const [part, variant, ...values] = line.split(",");
    return { part, variant: Number(variant), values: values.map(Number) };
});

// The C++ scene: a fixed box floor with its top at z = 0, and a spindle of mass 10 that
// carries the HMMWV wheel and the tire. The contact method is NSC.
async function scene(variant, z, gravity) {
    // The mesh variants run on the default System (NSC, scalar contact mode, ChronoPsor). The cylinder
    // variants take the analytic contact path and the converged PSOR, and variant 1 has no envelope:
    // tire_rigid.rs gives the reasons.
    const world = await createSystem(module, [0, 0, -gravity]);
    if (variant < 2) {
        world.setMeshContactMode("auto");
        world.setJointSolver("psor");
    }
    const add = spec => {
        const id = world.addBody(spec);
        if (variant === 1) world.setCollisionEnvelope(id, 0);
        return id;
    };
    add({ mass: 1, position: [0, 0, -0.5], box: [20, 20, 1], fixed: true });
    const spindle = add({ mass: 10, position: [0, 0, z] });
    const offset = [0, 0.1][variant % 2];
    // The C++ places the cylinder with the offset along the spindle Z axis.
    if (variant < 2) world.addRigidWheel(spindle, rim, cylinder, { offset, compiledQuirks: true });
    else world.addRigidWheel(spindle, rim, meshTire, { offset, mesh: prism });
    return { world, spindle };
}

// Deepest penetration: 1e-4 for the cylinder, 1e-7 for the mesh (see tire_rigid.rs).
const deepest = [];
for (const { part, variant, values } of rows) {
    if (part !== "2") continue;
    const [lift, , , , , , , , , , , , distance] = values;
    const last = deepest.at(-1);
    if (last && last.variant === variant && last.lift === lift) last.distance = Math.min(last.distance, distance);
    else deepest.push({ variant, lift, distance });
}
const worst = [0, 0];
let cases = 0;
for (const { variant, lift, distance } of deepest) {
    if (lift >= 0) continue;
    const { world } = await scene(variant, 0.467 + lift, 0);
    const rust = Math.min(Infinity, ...world.contacts().map(h => h.depth));
    if (distance === 0) {
        assert.equal(rust, Infinity, `variant ${variant} lift ${lift}`);
        continue;
    }
    const kind = variant < 2 ? 0 : 1;
    const error = Math.abs(rust - distance);
    worst[kind] = Math.max(worst[kind], error);
    assert.ok(error < (kind === 0 ? 1e-4 : 1e-7), `variant ${variant} lift ${lift}: ${rust} against ${distance}`);
    cases++;
}
assert.ok(cases >= 4, String(cases));
console.log(`deepest penetration: cylinder ${worst[0].toExponential(2)}, mesh ${worst[1].toExponential(2)}`);

// Dropped wheel: free fall 1e-12, then the rest height within 1e-4 (cylinder) and 1e-5 (mesh).
for (const variant of [0, 1, 2, 3]) {
    const [freeFall, tolerance] = variant < 2 ? [50, 1e-4] : [35, 1e-5];
    const { world, spindle } = await scene(variant, 0.487, 9.81);
    const rest = [];
    let step = 0, fall = 0;
    for (const row of rows) {
        if (row.part !== "4" || row.variant !== variant) continue;
        while (step < row.values[0]) { world.step(1e-3); step++; }
        const z = world.state(spindle).position[2];
        if (step <= freeFall) {
            fall = Math.max(fall, Math.abs(z - row.values[3]));
            assert.ok(Math.abs(z - row.values[3]) < 1e-12, `variant ${variant} step ${step}`);
        }
        if (step >= 1000) rest.push([z, row.values[3]]);
    }
    const expected = rest.reduce((s, r) => s + r[1], 0) / rest.length;
    let deviation = 0;
    for (const [z] of rest) {
        deviation = Math.max(deviation, Math.abs(z - expected));
        assert.ok(Math.abs(z - expected) < tolerance, `variant ${variant}: rest ${z} against ${expected}`);
    }
    console.log(`variant ${variant}: free fall error ${fall.toExponential(2)}, rest height ${expected.toFixed(6)}, largest deviation ${deviation.toExponential(2)}`);
}
