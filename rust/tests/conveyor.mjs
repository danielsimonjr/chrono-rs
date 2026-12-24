// Replays rust/tests/conveyor.csv (src/tests/rust/conveyor.sh) through Wasm with the tolerance of conveyor.rs:
// ChConveyor with a fixed truss in the SMC step, two spheres on the belt, then the getters and rejections.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("conveyor.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1e-3, steps = 400, radius = 0.05, top = 0.05, tolerance = 1e-11;

// Hamilton product of two quaternions (w, x, y, z).
const mul = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const rotation = yaw => mul([Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)], [Math.cos(Math.PI / 4), Math.sin(Math.PI / 4), 0, 0]);

async function scene(id) {
    const w = await createSystem(module, [0, 0, -9.81]);
    w.setSmc({});
    w.setSmcForceLaw("hooke");
    w.setMeshContactMode("auto");
    const c = w.addConveyor({ length: 2, thickness: 0.1, width: 0.5 });
    w.configureConveyor(c, { fixed: true, materialSurface: { friction: 0.5, kn: 3e4, kt: 1.2e4, gn: 30, gt: 12 } });
    const { plate } = w.conveyorState(c);
    w.setCollisionEnvelope(plate, 0.01);
    w.setMeshBoxMargin(plate, 0);
    if (id === 0) w.configureConveyor(c, { position: [0, 0, 0], rotation: rotation(0.3), speed: 0.5 });
    else w.configureConveyor(c, { coordsys: { position: [0, 0, 0], rotation: rotation(-0.7) }, speed: 1.2 });
    w.addBody({ mass: 1, position: [0, 0, 10] });
    const spheres = [[0.1, -0.2, top + radius - 1e-3], [0.3, -0.1, top + 0.08]].map(position => {
        const s = w.addBody({ mass: 0.2, radius, inertia: [2e-3, 2e-3, 2e-3], position });
        w.setSmcMaterial(s, { kn: 1e4, kt: 8e3, gn: 10, gt: 8 });
        w.setMaterial(s, { friction: 0.4 });
        w.setCollisionEnvelope(s, 0.01);
        return s;
    });
    w.setVelocity(spheres[1], [0, 0.1, -0.3]);
    w.setAngularVelocity(spheres[1], [2, -1, 4]);
    return { w, c, items: [...spheres, plate] };
}

for (let id = 0; id < 2; ++id) {
    const rows = table.filter(r => r[0] === id);
    const { w, c, items } = await scene(id);
    let worst = 0;
    for (let step = 0; step < steps; ++step) {
        if (id === 0 && step === 200) w.configureConveyor(c, { speed: -0.3 });
        w.step(dt);
        items.forEach((body, item) => {
            const row = rows.find(r => r[1] === step && r[2] === item);
            const { position, orientation, velocity, angularVelocity } = w.state(body);
            const dot = orientation.reduce((sum, q, k) => sum + q * row[6 + k], 0);
            const q = dot < 0 ? orientation.map(x => -x) : orientation;
            [...position, ...q, ...velocity, ...angularVelocity].forEach((value, k) => {
                const error = Math.abs(value - row[3 + k]) / Math.max(1, Math.abs(row[3 + k]));
                assert.ok(error < tolerance, `scene ${id} step ${step} item ${item}: ${value} against ${row[3 + k]}`);
                worst = Math.max(worst, error);
            });
        });
    }
    const info = rows.find(r => r[1] === -1);
    const s = w.conveyorState(c);
    const actual = [s.speed, +s.fixed, s.numCoordsPosLevel, s.numCoordsVelLevel, s.numConstraintsBilateral, +s.collide,
        ...s.position, ...s.rotation];
    actual.forEach((value, k) => assert.ok(Math.abs(value - info[2 + k]) < 1e-15, `scene ${id} getter ${k}`));
    assert.deepEqual(s.materialSurface, { friction: 0.5, kn: 3e4, kt: 1.2e4, gn: 30, gt: 12 });
    console.log(`scene ${id}: ${worst}`);
}

// Rejections leave the conveyor unchanged.
{
    const { w, c } = await scene(0);
    const before = JSON.stringify(w.conveyorState(c));
    assert.throws(() => w.addConveyor({ length: 0 }));
    assert.throws(() => w.addConveyor({ height: 1 }));
    assert.throws(() => w.configureConveyor(c, { fixed: false }));
    assert.throws(() => w.configureConveyor(c, { speed: Infinity }));
    assert.throws(() => w.configureConveyor(c, { rotation: [0, 0, 0, 0] }));
    assert.throws(() => w.configureConveyor(c, { position: [0, 0] }));
    assert.throws(() => w.configureConveyor(c, { materialSurface: { friction: 0.5, kn: -1, kt: 1, gn: 1, gt: 1 } }));
    assert.throws(() => w.configureConveyor(c, { belt: 1 }));
    assert.throws(() => w.configureConveyor(c, { compiledQuirks: 1 }));
    assert.throws(() => w.conveyorState(3));
    assert.equal(JSON.stringify(w.conveyorState(c)), before);
    const s = w.conveyorState(c);
    assert.ok(Math.abs(s.beltVelocity[0] - 0.5 * Math.cos(0.3)) < 1e-15 && Math.abs(s.beltVelocity[1] - 0.5 * Math.sin(0.3)) < 1e-15);
}
// C++ defect, ChConveyor.cpp:281: compiledQuirks adds the truss position to the belt velocity, as the compiled code.
{
    const { w, c } = await scene(0);
    const position = [0.1, -0.2, -0.05], along = [0.5 * Math.cos(0.3), 0.5 * Math.sin(0.3), 0];
    w.configureConveyor(c, { position, speed: 0.5 });
    const near = (a, b) => a.every((v, i) => Math.abs(v - b[i]) < 1e-15);
    assert.ok(near(w.conveyorState(c).beltVelocity, along) && !w.conveyorState(c).compiledQuirks);
    w.configureConveyor(c, { compiledQuirks: true });
    assert.ok(near(w.conveyorState(c).beltVelocity, along.map((v, i) => v + position[i])) && w.conveyorState(c).compiledQuirks);
    w.configureConveyor(c, { compiledQuirks: false });
    assert.ok(near(w.conveyorState(c).beltVelocity, along));
}
console.log("conveyor: ok");
