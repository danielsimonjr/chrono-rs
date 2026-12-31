// The shared wrapper of the model classes through Wasm (addVehicleModel), against the same compiled wrapper
// table as rust/tests/models_wrapper.rs (models-wrapper.csv, variant 0: hmmwv::HMMWV_Full with TMeasy tires),
// using the compiled Pitman plane row and powertrain timing for the Full vehicle. Together they reduce peak
// Wasm position error from 9.57 mm to 0.00986 mm. Rear-left spindle error rises from 0.102 to 0.292 rad/s.
// See wheeled-jacobian.md for paired effects and skipped terms. Both phases use the Rust smoke limits with
// 150 BB iterations, a recovery speed of 0.6 m/s, exact gear and mass to 1e-12 relative.
import assert from "node:assert/strict";
import { measurements, paired } from "./support/pitman.mjs";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-wrapper.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const reference = variant => table.filter(r => r[0] === variant).map(r => r.slice(1));

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// Refused names and options leave the system empty.
const refused = [
    ["HMMWV", { tire: "tmeasy" }],
    ["HMMWV_Full", { tire: "rigidMesh" }],
    ["HMMWV_Full", { tire: "ancf" }],
    ["HMMWV_Full", { tire: "tmeasy", wheelSpeeds: [1, 1, 1, 1, 1, 1] }],
    ["HMMWV_Full", { tire: "tmeasy", drive: "fwd" }],
    ["HMMWV_Full", { tire: "tmeasy", rotation: [2, 0, 0, 0] }],
    ["HMMWV_Full", { tire: "tmeasy", engine: "simpleMap" }],
];
for (const [name, options] of refused) assert.throws(() => system.addVehicleModel(name, options), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "spline" }), RangeError);
assert.throws(() => system.addVehicleModel("HMMWV_Full", { tire: "tmeasy", speed: NaN }), RangeError);
assert.equal(world.addBody(), 0);
// HMMWV_Reduced (variant 2) with the tolerances of models_wrapper.rs: until 0.4 s position 5e-7, rotation 2e-6,
// speed 4e-6, spindle omegas 1e-5, engine speed 1.5e-3; over 1.5 s x and y 1.5e-3, z 3e-5, rotation 3.5e-4, speed
// 2.5e-3, spindle omegas 0.03, engine speed 0.012.
// x, y, z, quaternion e0..e3, speed, four spindle speeds, gear, engine.
const fullStart = [6.9e-07, 1.94e-07, 3.51e-07, 3.12e-10, 2.26e-07, 4.29e-07, 2.63e-07, 0.0005, 0.0025, 0.00126, 0.00118, 0.0025, 0, 1.44e-06];
const fullWhole = [4.79e-05, 1.24e-05, 1.53e-05, 2.22e-07, 8.75e-06, 5.21e-06, 5.44e-06, 0.00357, 0.0457, 0.0328, 0.55, 0.55, 0, 0.00519];
const tolerances = {
    defaultFull: (column, start) => {
        if (column >= 2 && column <= 8) return start ? 4e-5 : column <= 3 ? 0.02 : column === 4 ? 8e-4 : 2.7e-3;
        if (column === 9) return start ? 5e-4 : 0.035;
        if (column >= 10 && column <= 13) return start ? 2.5e-3 : 0.55;
        if (column === 15) return start ? 2e-3 : 0.2;
        return undefined;
    },
    HMMWV_Full: (column, start) => (start ? fullStart : fullWhole)[column - 2],
    HMMWV_Reduced: (column, start) => {
        if (column >= 2 && column <= 4) return start ? 5e-7 : column <= 3 ? 1.5e-3 : 3e-5;
        if (column >= 5 && column <= 8) return start ? 2e-6 : 3.5e-4;
        if (column === 9) return start ? 4e-6 : 2.5e-3;
        if (column >= 10 && column <= 13) return start ? 1e-5 : 0.03;
        if (column === 15) return start ? 1.5e-3 : 0.012;
        return undefined;
    },
};
const inputs = t => ({
    throttle: t < 0.2 ? 0 : Math.min(1, (t - 0.2) / 0.3),
    steering: t > 0.4 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
});
async function replay(name, variant, compiled, timing) {
    const control = name === "HMMWV_Full" && compiled !== timing;
    const defaultFull = name === "HMMWV_Full" && !compiled && !timing;
    const label = timing ? "wrapper-timing" : "wrapper";
    const report = measurements(label, compiled), startup = measurements(label + "-start", compiled);
    const rows = reference(variant);
    assert.equal(rows.length, 76);
    const s0 = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    s0.world.setCompiledQuirks({ revoluteSphericalJacobian: compiled });
    s0.world.setJointSolver("chrono-bb");
    s0.world.setBbContactSettings({ maxIterations: 150 });
    s0.world.setMaxPenetrationRecoverySpeed(0.6);
    s0.world.resetWheelTerrain(0, Math.fround(0.9));
    const car = s0.addVehicleModel(name, { tire: "tmeasy", position: [0, 0, 0.5], compiledQuirks: timing });
    assert.ok(car.powertrain);
    // A second vehicle in the same world is refused.
    assert.throws(() => s0.addVehicleModel(name, { tire: "tmeasy" }), RangeError);
    const tolerance = defaultFull ? tolerances.defaultFull : tolerances[name];
    const worst = Array(16).fill(0);
    let time = 0;
    for (let i = 0, row = 0; i <= 1500; i++) {
        if (i % 20 === 0) {
            const s = car.state();
            const r = [i, time, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed, s.mass];
            const c = rows[row++];
            assert.equal(r[0], c[0]);
            assert.equal(r[14], c[14], `gear at step ${i}`);
            assert.ok(Math.abs(r[16] - c[16]) <= 1e-12 * c[16], `mass ${r[16]} ${c[16]}`);
            if (name === "HMMWV_Full" && paired) {
                if (i <= 400) startup.sample(i, r.slice(2), c.slice(2));
                report.sample(i, r.slice(2), c.slice(2));
            }
            for (let column = 2; column < 16; column++) {
                const limits = [tolerance(column, false), i <= 400 ? tolerance(column, true) : undefined];
                if (limits[0] === undefined) continue;
                const error = Math.abs(r[column] - c[column]);
                worst[column] = Math.max(worst[column], error);
                for (const l of limits) {
                    if (!control && l !== undefined) assert.ok(error <= l, `${name} column ${column} step ${i}: ${r[column]} ${c[column]}`);
                }
            }
        }
        if (i === 1500) break;
        car.synchronize(inputs(time));
        time += 1e-3;
        car.advance(1e-3);
    }
    const last = rows.at(-1);
    assert.ok(last[2] > 2 && Math.abs(last[3]) > 0.1 && last[15] > 200);
    if (name === "HMMWV_Full") {
        startup.print();
        report.print();
    }
    console.log(`models wrapper ${name}${defaultFull ? " default smoke" : ""} largest errors`, worst.slice(2).map(v => v.toPrecision(2)).join(" "));
}
await replay("HMMWV_Full", 0, true, true);
await replay("HMMWV_Full", 0, false, false);
await replay("HMMWV_Reduced", 2, false, false);
if (paired) {
    for (const [compiled, timing] of [[false, true], [true, false]])
        await replay("HMMWV_Full", 0, compiled, timing);
}
// Every option key reaches the wrapper; a fixed chassis keeps its place through a step.
{
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const fixed = s.addVehicleModel("HMMWV_Full", {
        tire: "pac02", chassisFixed: true, speed: 3, aerodynamicDrag: [0.5, 5, 1.2], drive: "awd", brake: "simple",
        steering: "pitmanArm", engine: "shafts", transmission: "automaticShafts", contactMethod: "nsc",
        chassisCollision: "none", tirePressure: 0, tireStepSize: 5e-4, tireCollision: "fourPoints", wheelSpeeds: [0, 0, 0, 0], brakeLocking: false,
        rotation: [1, 0, 0, 0],
    });
    fixed.lockAxleDifferential(1, true);
    fixed.lockAxleDifferential(-1, false);
    fixed.lockCentralDifferential(true);
    fixed.synchronize();
    fixed.advance(1e-3);
    assert.deepEqual(fixed.state().position, [0, 0, 1]);
}
// The contact method, tire step, tire collision type, wheel speeds and brake locking reach the parts.
for (const compiledQuirks of [false, true]) {
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const smc = { tire: "tmeasy", contactMethod: "smc" };
    // A given system keeps its contact law, which is NSC here.
    assert.throws(() => s.addVehicleModel("HMMWV_Full", smc), RangeError);
    s.world.setSmc();
    const car = s.addVehicleModel("HMMWV_Full", { ...smc, tireCollision: "envelope", wheelSpeeds: [1, 2, 3, 4],
        engine: "simpleMap", transmission: "automaticSimpleMap", brakeLocking: true, compiledQuirks });
    for (const wheel of car.wheels) {
        assert.equal(s.world.wheelDiscMethod(wheel), "envelope");
        // ChTire keeps 1 ms, the port follows the system.
        assert.equal(s.world.tireStep(wheel), compiledQuirks ? 1e-3 : null);
    }
    car.state().spindleOmegas.forEach((w, i) => assert.ok(Math.abs(Math.abs(w) - (i + 1)) <= 1e-14, `wheel ${i}: ${w}`));
    car.synchronize({ braking: 1 });
    car.synchronize({ braking: 1 });
    assert.ok(car.brakes.every(id => s.world.brakeState(id).locked));
    const other = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const free = other.addVehicleModel("HMMWV_Full", { tire: "tmeasy", tireStepSize: 1e-4, tireCollision: "fourPoints" });
    for (const wheel of free.wheels) {
        assert.equal(other.world.wheelDiscMethod(wheel), "four-points");
        assert.equal(other.world.tireStep(wheel), 1e-4);
    }
    free.synchronize({ braking: 1 });
    free.synchronize({ braking: 1 });
    assert.ok(free.brakes.every(id => !other.world.brakeState(id).locked));
}
// tierodBodies: four tie rod bodies of 6 kg in place of four distance constraints, for HMMWV_Full alone.
{
    const options = { tire: "tmeasy", position: [0, 0, 0.6] };
    const build = async extra => (await createShaftCoupledSystem(module, [0, 0, -9.81]))
        .addVehicleModel("HMMWV_Full", { ...options, ...extra }).state();
    const [plain, off, rods] = [await build({}), await build({ tierodBodies: false }), await build({ tierodBodies: true })];
    assert.deepEqual(off, plain);
    assert.ok(Math.abs(rods.mass - plain.mass - 24) < 1e-9);
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]), before = s.checkpoint();
    assert.throws(() => s.addVehicleModel("HMMWV_Reduced", { ...options, tierodBodies: true }), RangeError);
    assert.throws(() => s.addVehicleModel("HMMWV_Full", { ...options, tierodBodies: 1 }));
    assert.deepEqual(s.checkpoint(), before);
}
// The raw export refuses malformed option text without growing the memory.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.vehicle_model_add(), 0);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) assert.equal(raw.vehicle_model_add(), 0);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}

// SetRigidSteeringColumn on HMMWV_Full. Compare all four shaft states with
// GetShaftInformation after the same six Synchronize/Advance calls as Rust.
{
    const coupled = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const options = { tire: "tmeasy", rigidSteeringColumn: true };
    assert.throws(() => coupled.addVehicleModel("HMMWV_Reduced", options), RangeError);
    const vehicle = coupled.addVehicleModel("HMMWV_Full", options);
    assert.equal(vehicle.steeringColumn(), null);
    assert.ok(Number.isInteger(vehicle.actuator));
}
async function replayColumns(legacy, file) {
    const columns = (await readFile(new URL(file, import.meta.url), "utf8")).trim().split("\n").map(line => line.split(",").map(Number));
    for (const rigid of [false, true]) {
        const coupled = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        coupled.world.setJointSolver("chrono-bb");
        coupled.world.setCompiledQuirks({ revoluteSphericalJacobian: true });
        coupled.world.setBbContactSettings({ maxIterations: 2000 });
        coupled.world.setMaxPenetrationRecoverySpeed(0.6);
        const vehicle = coupled.addVehicleModel("HMMWV_Full", { chassisFixed: true, tire: "tmeasy",
            steering: "pitmanArmShafts", compiledQuirks: legacy, position: [0, 0, 1],
            ...(rigid ? { rigidSteeringColumn: true } : {}) });
        assert.equal(vehicle.actuator, null);
        const p = vehicle.steeringColumn();
        assert.equal(p.shafts.length, 4);
        const rows = columns.filter(r => r[0] === Number(rigid));
        assert.equal(rows.length, 6);
        for (const row of rows) {
            vehicle.synchronize({ steering: row[1] * 1e-4 });
            vehicle.advance(1e-3);
            const command = coupled.train.drivenMotorState(p.motor).command[0];
            assert.ok(Math.abs(command - row[2]) < 1e-14);
            p.shafts.forEach((id, i) => {
                const s = coupled.train.state(id);
                assert.ok(Math.abs(s.angle - row[3 + i]) < 5e-8, `angle ${rigid} ${row[1]} ${i}`);
                assert.ok(Math.abs(s.speed - row[7 + i]) < 5e-5, `speed ${rigid} ${row[1]} ${i}`);
            });
        }
    }
}
await replayColumns(false, "models-wrapper-column.csv");
await replayColumns(true, "models-wrapper-column-legacy.csv");

// HMMWV::SetTireContactSurfaceType, initial FEA meshes only.
{
    const models = await createVehicleModels(module);
    const rows = (await readFile(new URL("models-hmmwv-surfaces.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    // For each tire and surface the generator runs Full then Reduced.
    assert.equal(rows.length, 3 * 3 * 2 * 4);
    for (let start = 0; start < rows.length; start += 4) {
        const index = start / 4;
        const key = [index % 2, Math.floor(index / 6), Math.floor(index / 2) % 3 - 1];
        const [reduced, code, surface] = key;
        const name = reduced ? "HMMWV_Reduced" : "HMMWV_Full";
        const options = { tire: ["ancf", "ancfLumped", "reissner"][code], contactMethod: "smc" };
        if (surface >= 0) options.tireContactSurface = { type: surface ? "triangleMesh" : "nodeCloud", size: 0.006, family: 7 };
        const tires = models.initializeDeformableTires(name, options);
        assert.equal(tires.length, 4);
        for (const [i, tire] of tires.entries()) {
            const row = rows[start + i];
            assert.equal(row.length, 14);
            assert.deepEqual(row.slice(0, 3), key);
            assert.deepEqual([i, Number(tire.contact.type === "triangleMesh"), tire.contact.size, tire.contact.family,
                tire.nodes.length, tire.elements, tire.rim.length, tire.faces.length || tire.nodes.length], row.slice(3, 11));
            assert.ok(tire.nodes[0].position.every((v, j) => Math.abs(v - row[11 + j]) < 1e-12));
            assert.ok(tire.pressure > 0 && tire.rim.every(index => index < tire.nodes.length));
        }
    }
    for (const family of [0, 14]) {
        const tires = models.initializeDeformableTires("HMMWV_Reduced", {
            tire: "ancfLumped", contactMethod: "smc", tireContactSurface: { type: "nodeCloud", family },
        });
        assert.deepEqual(tires.map(t => t.contact.family), Array(4).fill(family));
    }
    for (const invalid of [{ type: "invalid" }, { type: "triangleMesh", size: -1 },
        ...[-1, 15, 16].map(family => ({ type: "nodeCloud", family }))])
        assert.throws(() => models.initializeDeformableTires("HMMWV_Full",
            { tire: "ancf", contactMethod: "smc", tireContactSurface: invalid }), RangeError);
    assert.throws(() => models.initializeDeformableTires("HMMWV_Full", { tire: "ancf" }), RangeError);
    assert.throws(() => models.initializeDeformableTires("FEDA", { tire: "ancf", contactMethod: "smc" }), RangeError);
}

// ChSolverSparseLU with Euler implicit linearized, see models-hmmwv-coupled.sh.
{
    const models = await createVehicleModels(module);
    const rows = (await readFile(new URL("models-hmmwv-coupled.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    const cases = [["ancfLumped", [5, 1, 1, 2]], ["ancfLumped", [10, 1, 2, 2]], ["ancf", [5, 1, 1, 1]],
        ["reissner", [5, 1, 1, 1]]];
    assert.equal(rows.length, 64 * cases.length);
    const replay = (steps, tire) => (name, resolution, height, changes = {}) => steps(name, {
        tire, contactMethod: "smc", compiledQuirks: true,
        tireContactSurface: { type: "nodeCloud", size: 0.01, family: 7 },
        resolution, ground: { center: [-1, 0, height], lengths: [10, 10, 0.2] },
        dt: 1e-5, steps: 2, ...changes,
    });
    const run = replay(models.lumpedTireSteps, "ancfLumped");
    const layered = replay(models.ancf4TireSteps, "ancf");
    const reissner = replay(models.reissnerTireSteps, "reissner");
    assert.throws(() => reissner("HMMWV_Full", [90, 2, 4, 6], 0), RangeError);
    assert.throws(() => reissner("HMMWV_Full", [5, 1, 1, 1], 0, { tire: "ancf" }), RangeError);
    assert.throws(() => run("HMMWV_Full", [5, 1, 1, 1], 0, { tire: "ancf" }), RangeError);
    assert.throws(() => layered("HMMWV_Full", [90, 2, 4, 6], 0), RangeError);
    assert.throws(() => layered("HMMWV_Full", [5, 1, 1, 1], 0, { tire: "reissner" }), RangeError);
    for (const family of [-1, 15, 16]) {
        const invalid = { tireContactSurface: { type: "nodeCloud", family } };
        assert.throws(() => reissner("HMMWV_Full", [5, 1, 1, 1], 0, invalid), RangeError);
        assert.throws(() => layered("HMMWV_Full", [5, 1, 1, 1], 0, invalid), RangeError);
        assert.throws(() => run("HMMWV_Full", [5, 1, 1, 1], 0, invalid), RangeError);
    }
    for (const changes of [{ resolution: [40, 1, 2, 2] }, { resolution: [5, 0, 1, 2] },
        { ground: { center: [NaN, 0, 0], lengths: [1, 1, 1] } },
        { ground: { center: [0, 0, 0], lengths: [1, 0, 1] } },
        { ground: { center: [0, 0, 0], lengths: [-1, 1, 1] } },
        { resolution: [2 ** 32 + 5, 1, 1, 2] }, { contactMethod: "nsc" }, { tireContactSurface: { type: "triangleMesh", size: 0 } },
        { tireContactSurface: { type: "unsupported" } }])
        assert.throws(() => run("HMMWV_Reduced", [5, 1, 1, 2], 0, changes), RangeError);
    const thin = { center: [-1, 0, 0.45], lengths: [1, 1, 1e-100], excludeFamily: 7 };
    assert.throws(() => run("HMMWV_Reduced", [5, 1, 1, 2], 0, { ground: thin }), RangeError);
    for (const excludeFamily of [-1, 15, 2 ** 32, 1.5, NaN]) {
        const ground = { center: [-1, 0, 0.45], lengths: [10, 10, 0.2], excludeFamily };
        assert.throws(() => run("HMMWV_Reduced", [5, 1, 1, 2], 0, { ground }), RangeError);
    }
    const calls = { ancf: layered, ancfLumped: run, reissner };
    for (const [grid, [tire, resolution]] of cases.entries()) {
        for (const [surface, type] of ["nodeCloud", "triangleMesh"].entries()) {
            for (const [model, name] of ["HMMWV_Reduced", "HMMWV_Full"].entries()) {
                const base = grid * 64 + surface * 32 + model * 16;
                const block = rows.slice(base, base + 16);
                checkShellModel(name, resolution, type, block, calls[tire]);
                if (resolution[0] === 5 && ((type === "nodeCloud" && tire === "ancfLumped" && !model)
                    || (type === "triangleMesh" && tire !== "ancfLumped" && model)))
                    checkShellModel(name, resolution, type, block, calls[tire], true);
            }
        }
    }
}

function checkShellModel(name, resolution, type, rows, run, filtered = false) {
    const [circ, bead, side, tread] = resolution;
    const nodeCount = circ * (2 * (bead + side + tread) + 1);
    const free = [];
    for (const [hit, z] of [-0.1, 0.45].entries()) {
        const settings = { tireContactSurface: { type, size: 0.01, family: 7 } };
        if (filtered) settings.ground = { center: [-1, 0, 0.45], lengths: [10, 10, 0.2], excludeFamily: hit ? 0 : 7 };
        const steps = run(name, resolution, z, settings);
        assert.equal(steps.length, 2);
        for (const [step, tires] of steps.entries()) {
            assert.equal(tires.length, 4);
            const count = tires.reduce((n, t) => n + t.contacts, 0);
            const force = tires.reduce((f, t) => f + t.groundForce[2], 0);
            for (const [i, { nodes, hub }] of tires.entries()) {
                const index = 4 * step + i;
                const row = rows[hit * 8 + index];
                assert.equal(row.length, 21);
                assert.equal(nodes.length, nodeCount);
                const lowest = nodes.reduce((idx, node, n) => node.position[2] < nodes[idx].position[2] ? n : idx, 0);
                assert.deepEqual(row.slice(0, 5), [hit, step + 1, i, lowest, count]);
                const actual = [force, ...hub.position, ...hub.velocity, ...nodes[0].velocity,
                    ...nodes[lowest].position, ...nodes[lowest].velocity];
                for (const [j, x] of actual.entries()) {
                    const bound = j === 0 ? 1e-3 : j <= 3 || (j >= 10 && j <= 12) ? 1e-10 : 1e-7;
                    assert.ok(Math.abs(x - row[5 + j]) < bound,
                        `${name} ${resolution} hit=${hit} step=${step} wheel=${i} field=${j}: ${x} vs ${row[5 + j]}`);
                }
                const errors = [11, 14].map(col => actual[col - 5] - row[col]);
                if (!hit) free[index] = errors;
                else assert.ok(errors.every((e, j) => Math.abs(e - free[index][j]) < 1e-8));
            }
        }
    }
}

// Unstepped stock meshes, C++ ComputeCollisions + ComputeContactForces.
{
    const models = await createVehicleModels(module);
    const rows = (await readFile(new URL("models-hmmwv-stock.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 24);
    for (const [i, row] of rows.entries()) {
        const [kind, full, triangles, raised] = [i >> 3, (i >> 2) & 1, (i >> 1) & 1, i & 1];
        assert.equal(row.length, 8);
        assert.deepEqual(row.slice(0, 4), [kind, full, triangles, raised]);
        const run = (changes = {}) => models.initialTireContacts(full ? "HMMWV_Full" : "HMMWV_Reduced", {
            tire: ["ancfLumped", "ancf", "reissner"][kind], contactMethod: "smc", compiledQuirks: true,
            tireContactSurface: { type: triangles ? "triangleMesh" : "nodeCloud", family: 7 },
            ground: { center: [-1, 0, raised ? 0.45 : -0.1], lengths: [10, 10, 0.2], ...changes },
        });
        const tires = run();
        assert.equal(tires.length, 4);
        assert.ok(tires.every(t => (t.contacts > 0) === Boolean(raised)));
        assert.equal(tires.reduce((sum, t) => sum + t.contacts, 0), row[4]);
        for (let axis = 0; axis < 3; axis++) {
            const total = tires.reduce((sum, t) => sum + t.groundForce[axis], 0);
            assert.ok(Math.abs(total - row[5 + axis]) < 1e-3, `case ${i} axis ${axis}: ${total} vs ${row[5 + axis]}`);
        }
        if (i === 1) {
            assert.ok(run({ excludeFamily: 7 }).every(t => t.contacts === 0 && t.groundForce.every(f => f === 0)));
            assert.throws(() => run({ excludeFamily: 7, lengths: [0, 0, 0] }), RangeError);
            assert.throws(() => run({ excludeFamily: 15 }), RangeError);
        }
    }
}

// One raised-box step with coarse rears, then two with both axles at stock resolution.
{
    const models = await createVehicleModels(module);
    const stock = [40, 1, 2, 2];
    const options = {
        dt: 1e-5, steps: 1, compiledQuirks: true,
        tire: "ancfLumped", contactMethod: "smc", tireContactSurface: { family: 7 },
        ground: { center: [-1, 0, 0.45], lengths: [10, 10, 0.2] },
    };
    const run = rearResolution => models.lumpedTireSteps("HMMWV_Reduced", {
        ...options, resolution: stock, rearResolution,
    });
    assert.throws(() => run(stock), RangeError);
    assert.throws(() => run([4294967301, 1, 1, 2]), RangeError);
    const stockRun = changes => models.stockLumpedTireSteps("HMMWV_Reduced", { ...options, ...changes });
    for (const changes of [{ resolution: stock }, { rearResolution: stock }, { tire: "ancf" },
        { tireContactSurface: { type: "triangleMesh", size: 0 } }]) {
        assert.throws(() => stockRun(changes), RangeError);
    }
    for (const [name, rear, file, type = "nodeCloud"] of [
        ["HMMWV_Reduced", 45, "models-hmmwv-axles.csv"],
        ["HMMWV_Reduced", 440, "models-hmmwv-stock-step.csv"],
        ["HMMWV_Full", 440, "models-hmmwv-full-stock-step.csv"],
        ["HMMWV_Reduced", 440, "models-hmmwv-stock-triangles.csv", "triangleMesh"],
        ["HMMWV_Full", 440, "models-hmmwv-full-stock-triangles.csv", "triangleMesh"],
    ]) {
        const rows = (await readFile(new URL(file, import.meta.url), "utf8"))
            .trim().split("\n").map(line => line.split(",").map(Number));
        const steps = rear === 45 ? 1 : 2;
        assert.equal(rows.length, 4 * steps);
        const states = rear === 45 ? run([5, 1, 1, 2]) : models.stockLumpedTireSteps(name, {
            ...options, steps, tireContactSurface: { type, family: 7 },
        });
        assert.equal(states.length, steps);
        for (const [step, tires] of states.entries()) {
            assert.deepEqual(tires.map(t => t.nodes.length), [440, 440, rear, rear]);
            const force = tires.reduce((sum, t) => sum + t.groundForce[2], 0);
            const count = tires.reduce((sum, t) => sum + t.contacts, 0);
            for (const [i, { hub, nodes }] of tires.entries()) {
                const row = rows[4 * step + i];
                const lowest = nodes.reduce((idx, node, n) => node.position[2] < nodes[idx].position[2] ? n : idx, 0);
                assert.equal(row.length, 21);
                assert.deepEqual(row.slice(0, 5), [1, step + 1, i, lowest, count]);
                const actual = [force, ...hub.position, ...hub.velocity, ...nodes[0].velocity,
                    ...nodes[lowest].position, ...nodes[lowest].velocity];
                for (const [j, x] of actual.entries()) {
                    const bound = j === 0 ? 1e-3 : j <= 3 || (j >= 10 && j <= 12) ? 1e-10 : 1e-7;
                    assert.ok(Math.abs(x - row[5 + j]) < bound, `${name} ${type} step ${step + 1} wheel ${i} field ${j}: ${x} vs ${row[5 + j]}`);
                }
            }
        }
    }
}
