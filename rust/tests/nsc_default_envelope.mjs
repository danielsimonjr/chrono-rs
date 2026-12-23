// Replays rust/tests/nsc-default-envelope.csv (src/tests/rust/nsc-default-envelope.sh) through Wasm with the
// tolerance of nsc_default_envelope.rs: ChSystemNSC with default materials, the suggested envelope of
// 0.03 m and margin of 0.01 m, 100 steps of each scene.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("nsc-default-envelope.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 1000);
const dt = 1 / 128;
const steps = 100;
const converged = { maxIterations: 20000, tolerance: 1e-14 };

// Bullet detection with every collision setting at its default; `edit` changes one body setting.
async function scene(id, psor, edit) {
    const world = await createSystem(module, id === 2 ? [2, 0, -8] : [0, 0, -9.81]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings(psor);
    world.setNsc();
    edit(world, world.addBody({ fixed: true, box: [8, 8, 1], position: [0, 0, -0.5] }));
    const sphere = (mass, inertia, position, velocity) => {
        const b = world.addBody({ mass, radius: 0.5, inertia: [inertia, inertia, inertia], position });
        world.setVelocity(b, velocity);
        edit(world, b);
    };
    if (id === 0) {
        for (const z of [0.5 - 1 / 64, 1.5 - 1 / 64 - 1 / 512, 2.5 - 1 / 64 - 1 / 512 - 1 / 2048])
            sphere(1, 0.1, [0, 0, z], [0, 0, 0]);
    } else if (id === 1) {
        sphere(2, 0.2, [0, 0, 0.5 - 1 / 1024], [2, 0, 0]);
    } else {
        sphere(1, 0.1, [0, 0, 0.5 + 1 / 256], [0.5, 0, -2]);
    }
    return world;
}

// Largest deviation per step over all bodies; q and -q are one rotation.
async function replay(mode, id, edit = () => {}) {
    const world = await scene(id, mode === 0 ? {} : converged, edit);
    const rows = table.filter(r => r[0] === mode && r[1] === id);
    const bodies = id === 0 ? 3 : 1;
    assert.equal(rows.length, steps * bodies);
    const errors = [];
    for (let step = 0; step < steps; ++step) {
        world.step(dt);
        let worst = 0;
        for (let i = 0; i < bodies; ++i) {
            const row = rows[step * bodies + i];
            assert.deepEqual(row.slice(2, 4), [step, i]);
            const { position, orientation, velocity, angularVelocity } = world.state(i + 1);
            const dot = orientation.reduce((sum, q, k) => sum + q * row[8 + k], 0);
            const q = dot < 0 ? orientation.map(x => -x) : orientation;
            [...position, ...q, ...velocity, ...angularVelocity].forEach((value, k) => {
                worst = Math.max(worst, Math.abs(value - row[5 + k]));
            });
        }
        errors.push(worst);
    }
    return errors;
}

let largest = 0;
for (let mode = 0; mode < 2; ++mode) {
    for (let id = 0; id < 3; ++id) {
        const error = Math.max(...await replay(mode, id));
        largest = Math.max(largest, error);
        assert.ok(error < 1.4e-13, `mode ${mode}, scene ${id}: ${error}`);
        // The replay fails without the envelope or without the rounding of the floor box.
        const sharp = await replay(mode, id, (world, b) => world.setCollisionEnvelope(b, 0));
        assert.ok(sharp[0] > 5e-7 && Math.max(...sharp) > 0.25, `no envelope, mode ${mode}, scene ${id}`);
        const square = await replay(mode, id, (world, b) => {
            if (b === 0) world.setMeshBoxMargin(b, 0);
        });
        assert.ok(Math.max(...square) > 3e-5, `no rounding, mode ${mode}, scene ${id}`);
    }
}
console.log(`nsc_default_envelope: 6 blocks of 100 steps, largest deviation ${largest}`);
