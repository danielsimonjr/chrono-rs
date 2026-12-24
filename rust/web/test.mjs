import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics, createPeridynamics, createDruckerPrager, createVonMises, createSpatialNetwork, createTrussNetwork, createSpringNetwork, createHydraulic, parseUrdf, createEmitter, parseMesh, createAssembly, createDynamics, resumeDem, createPid, createDem, createSeatLogger, createDynamicsManager, createVehicle, createSoilNode, parseObj, parseStl, parseCollada, parsePath, createFlexibleSystem, createColormap, palettes, createShaftSystem, createShaftCoupledSystem, createPowertrain, createCoupledSystem, createShell, createSystem, createMesh, createFluid, createThermalMesh, solveFrame, solveSparse, factorSparse, factorSparseQr, factorComplex, factorHarmonic } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
assert.deepEqual(WebAssembly.Module.imports(module), []);
const sys = await createSystem(module, [0, -10, 0]);
sys.setSpringDamper();
sys.setJointSolver("psor");
const other = await createSystem(bytes);
other.setSpringDamper();
other.setJointSolver("psor");
const near = (x, expected) => assert.ok(Math.abs(x - expected) < 1e-10, x + " != " + expected);
const i = sys.addBody({mass: 2});
sys.setVelocity(i, [1, 0, 0]);
sys.applyForce(i, [4, 0, 0]);
sys.setInertia(i, [1, 1, 2]);
sys.applyTorque(i, [0, 0, 4]);
assert.throws(() => sys.step(0), RangeError);
for (let j = 0; j < 100; j++) sys.step(0.01);
near(sys.time, 1);
near(sys.state(i).position[0], 1.02);
near(sys.state(i).position[1], -5.05);
near(sys.state(i).orientation[3], Math.sin(0.01));
assert.equal(other.time, 0);
assert.throws(() => other.state(i), RangeError);
assert.throws(() => sys.state(2 ** 32), RangeError);
assert.throws(() => sys.addBody({mass: -1}), RangeError);
assert.throws(() => sys.setVelocity(i, [1, NaN, 1]), RangeError);
assert.throws(() => sys.addGuide(i, [0, 0, 0]), RangeError);
sys.reset();
sys.setSpringDamper();
sys.setJointSolver("psor");
const a = sys.addBody({fixed: true});
const b = sys.addBody({position: [2, 0, 0]});
sys.addGuide(b, [1, 0, 0]);
sys.addSpring(a, b, 1, 10, 2);
sys.applyForce(b, [100, 0, 0]);
sys.clearLoads(b);
sys.setVelocity(b, [0, 10, 0]);
sys.step(0.1);
assert.deepEqual(sys.state(b).position, [1.9, 0, 0]);
sys.addDistance(a, b, 1.9);
sys.step(0.1);
near(sys.state(b).position[0], 1.9);
near(sys.sine(0.25, 2, 1)[0], 2);
near(sys.sine(0, 2, 1)[1], 4 * Math.PI);
sys.reset();
sys.setSpringDamper();
sys.setJointSolver("psor");
// The closed form of the linear penalty law: 10,000 N/m on an overlap of 0.01 m.
sys.setSpringDamper();
sys.addBody({fixed: true, radius: 1});
sys.addBody({position: [1.99, 0, 0], radius: 1});
sys.step(0.001);
near(sys.state(1).velocity[0], 0.1);

const mesh = await createMesh(module);
const mat = { area: 0.01, density: 1000, young: 1e6 };
const p = mesh.addNode([0, 0, 0]);
for (const anchor of [[-1, 0, 0], [0, -1, 0], [0, 0, -1]]) {
    mesh.addBar(p, mesh.addNode(anchor, true), mat);
}
mesh.setLoad(p, [1, 2, 3]);
mesh.solveStatic();
near(mesh.node(p).position[2], 0.0003);
near(mesh.bar(2).mass, 10);
assert.throws(() => mesh.node(2 ** 32), RangeError);
mesh.reset();
mesh.addNode([0, 0, 0], true);
mesh.addNode([1, 0, 0]);
mesh.addBar(0, 1, { area: 1, density: 2, young: 100, damping: 0.1 });
mesh.setLoad(1, [3, 0, 0]);
mesh.step(0.1, "implicit");
near(mesh.node(1).velocity[0], 0.1);
near(mesh.bar(0).force, 2);
assert.throws(() => mesh.solveStatic(), RangeError);
near(mesh.time, 0.1);
mesh.step(0.01);
near(mesh.node(1).velocity[0], 0.11);

sys.reset([0, 0, -9.81]);
sys.setSpringDamper();
sys.setJointSolver("psor");
const sensor = sys.addBody();
sys.setAngularVelocity(sensor, [0, 0, 2]);
const imu = sys.imu(sensor, [0, 0, 0], [0, 0, 0], [1, 0, 0]);
near(imu.accelerometer[0], -4);
near(imu.accelerometer[2], 9.81);
near(imu.gyroscope[2], 2);
const ref = [-89, 43, 260];
const gps = sys.toGps([123, 456, 7], ref);
near(gps[2], 267);
assert.ok(Math.abs(sys.fromGps(gps, ref)[0] - 123) < 1e-8);
const engine = { maxTorque: 400, maxPower: 100000, maxSpeed: 500 };
const cvt = { speedStart: 10, ratioStart: 0.25, speedEnd: 100, ratioEnd: 1, efficiency: 0.9 };
near(sys.drive(engine, cvt, 10, 0.5, "reverse").shaftTorque, -720);
assert.throws(() => sys.drive(engine, cvt, 10, 0.5, "invalid"), RangeError);
const tire = sys.tireContact(0.05, [4.2, 0, 0], 10, 0.8);
near(tire.force[2], 29000);
near(tire.moment[1], -435);

const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ids = [0, 1, 2, 3];
mesh.reset();
points.forEach((p, i) => mesh.addNode(p, i < 3));
mesh.addTetra(ids, { density: 24, young: 6000, poisson: 0 });
mesh.setLoad(3, [0, 0, 1]);
mesh.solveStatic();
near(mesh.stress(0)[2], 6);
near(mesh.node(3).position[2], 1.001);
assert.throws(() => mesh.stress(1), RangeError);

const heat = await createThermalMesh(module);
points.forEach((p, i) => heat.addNode(p, 20, i < 3));
heat.addTetra(ids, { conductivity: 6, density: 4, specificHeat: 12 });
heat.setPower(3, 12);
heat.step(1);
near(heat.temperature(3), 24);
heat.solveSteady();
near(heat.temperature(3), 32);
near(heat.heatFlux(0)[2], -72);
heat.setPower(3, 0);
heat.stepDirect(1);
near(heat.temperature(3), 28);
heat.setPower(3, 2);
heat.stepDirect(1);
near(heat.temperature(3), 26);
assert.throws(() => heat.stepDirect(0), RangeError);
heat.stepDirect(2);
near(heat.temperature(3), 24);

const frame = await solveFrame(module, [
    { position: [0, 0, 0], fixed: true },
    { position: [2, 0, 0], force: [0, -3, 0] },
], [{ a: 0, b: 1, up: [0, 1, 0], ea: 1e6, gj: 100, eiy: 200, eiz: 400 }]);
near(frame[1].translation[1], -0.02);
near(frame[1].rotation[2], -0.015);

{
    // Unsorted triplets, including a repeated diagonal coordinate.
    const entries = [[1, 1, 3], [0, 0, 1], [0, 1, 1], [1, 0, 2], [0, 0, 3]];
    const rhs = new Float64Array([6, 8]);
    const solve = options => solveSparse(module, { entries, rhs, ...options });
    for (const options of [{}, { method: "bicgstab", precondition: false, restart: 0 }]) {
        const { x, iterations, relativeResidual } = await solve(options);
        assert.ok(x instanceof Float64Array && x.length === 2);
        near(x[0], 1);
        near(x[1], 2);
        assert.ok(Number.isInteger(iterations) && iterations > 0);
        assert.ok(relativeResidual >= 0 && relativeResidual <= 1e-10);
        const exact = await solve({ ...options, initial: new Float64Array([1, 2]) });
        assert.equal(exact.iterations, 0);
        assert.deepEqual(exact.x, new Float64Array([1, 2]));
    }
    await assert.rejects(solve({ maxIterations: 1 }), /did not converge/);
    await assert.rejects(solve({ entries: [], precondition: false }), /numerical breakdown/);
    await assert.rejects(solve({ entries: [[0, 0, 1e308], [0, 0, 1e308]] }), /matrix entry/);
    for (const invalid of [
        { entries: [[-1, 0, 1]] }, { entries: [[1, 2, 1]] }, { entries: [[0.5, 0, 1]] },
        { entries: [[0, 0, Infinity]] }, { entries: [[0, 0]] }, { entries: new Array(1000001) },
        { rhs: [] }, { rhs: [6, NaN] }, { rhs: new Float64Array(100001) },
        { initial: [1] }, { initial: [1, Infinity] }, { method: "unknown" },
        { tolerance: 0 }, { precondition: 1 }, { maxIterations: 100001 }, { maxIterations: 1.5 },
        { restart: 0 }, { restart: 257 }, { restart: 50, rhs: new Float64Array(100000) },
    ]) await assert.rejects(solve(invalid), RangeError);
}

{
    // Off-diagonal pivot, unsorted coordinates and a repeated entry.
    const entries = [[1, 1, 1], [0, 1, 1], [1, 0, 4], [0, 1, 1]];
    const factor = options => factorSparse(module, { size: 2, entries, ...options });
    const lu = await factor();
    assert.equal(lu.storedEntries, 3);
    const x = lu.solve(new Float64Array([4, 6]));
    const diagonal = await factor({ entries: [[0, 0, 2], [1, 1, 2]] });
    assert.deepEqual(diagonal.solve([4, 6]), new Float64Array([2, 3]));
    assert.deepEqual(lu.solveTranspose([8, 4]), new Float64Array([1, 2]));
    assert.deepEqual(lu.solve([-2, 7]), new Float64Array([2, -1]));
    assert.deepEqual(x, new Float64Array([1, 2]));
    assert.throws(() => lu.solve([4]), RangeError);
    assert.throws(() => lu.solveTranspose([0, NaN]), RangeError);
    assert.deepEqual(lu.solve([4, 6]), x);
    await assert.rejects(factor({ maxEntries: 2 }), /storage limit/);
    // Eliminating the first column fills both missing off-diagonals.
    const fill = { size: 3, entries: [
        [0, 0, 2], [0, 1, 1], [0, 2, 1], [1, 0, 1], [1, 1, 2], [2, 0, 1], [2, 2, 2],
    ] };
    await assert.rejects(factor({ ...fill, maxEntries: 8 }), /storage limit/);
    const full = await factor({ ...fill, maxEntries: 9 });
    assert.equal(full.storedEntries, 9);
    assert.deepEqual(full.solve([7, 5, 7]), new Float64Array([1, 2, 3]));
    await assert.rejects(factor({ entries: [[0, 0, 1]] }), /numerical breakdown/);
    for (const invalid of [
        { size: 0 }, { size: 2.5 }, { size: 100001 }, { maxEntries: 0 }, { maxEntries: 1000001 },
        { entries: [[0, 2, 1]] }, { entries: [[1, 0, NaN]] }, { entries: new Array(1000001) },
    ]) await assert.rejects(factor(invalid), RangeError);
}

{
    // Fit intercept and slope at t = 0, 1, 2 using one reusable QR factor.
    const entries = [[2, 1, 1], [0, 0, 1], [1, 0, 1], [2, 0, 1], [1, 1, 1], [2, 1, 1]];
    const factor = options => factorSparseQr(module, { rows: 3, columns: 2, entries, ...options });
    const qr = await factor();
    assert.ok(Number.isInteger(qr.storedEntries) && qr.storedEntries >= 2);
    const exact = qr.solve(new Float64Array([1, 3, 5]));
    const square = await factor({ rows: 2, entries: [[1, 0, 2], [0, 1, 1]] });
    const swapped = square.solve([3, 2]);
    near(swapped.x[0], 1);
    near(swapped.x[1], 3);
    near(swapped.residualNorm, 0);
    // [1, -2, 1] is orthogonal to both columns of the design matrix.
    const noisy = qr.solve([3, 1, 5]);
    near(noisy.x[0], 2);
    near(noisy.x[1], 1);
    near(noisy.residualNorm, Math.sqrt(6));
    assert.ok(exact.x instanceof Float64Array && exact.x.length === 2);
    near(exact.x[0], 1);
    near(exact.x[1], 2);
    near(exact.residualNorm, 0);
    assert.throws(() => qr.solve([1, 2]), RangeError);
    assert.throws(() => qr.solve([1, NaN, 3]), RangeError);
    await assert.rejects(factor({ maxEntries: 1 }), /storage limit/);
    await assert.rejects(factor({ entries: [[0, 0, 1], [0, 1, 2]] }), /rank deficient/);
    for (const invalid of [
        { columns: 0 }, { columns: 4 }, { columns: 1.5 }, { rows: 100001 }, { rows: 0 },
        { maxEntries: 0 }, { maxEntries: 1000001 }, { entries: [[2, 2, 1]] },
        { entries: [[3, 0, 1]] }, { entries: [[1, 1, NaN]] }, { entries: new Array(1000001) },
    ]) await assert.rejects(factor(invalid), RangeError);
}

{
    // A = [[1+i, 2], [0, 3-i]]. Both test loads give x = [1+2i, 2-i].
    const entries = [[1, 1, 3, -1], [0, 0, 1, 0], [0, 1, 2, 0], [0, 0, 0, 1]];
    const factor = options => factorComplex(module, { size: 2, entries, ...options });
    const lu = await factor();
    assert.ok(Number.isInteger(lu.storedEntries) && lu.storedEntries > 0);
    const first = lu.solve([3, 5], new Float64Array([1, -5]));
    const adjoint = lu.solveAdjoint([3, 9], [1, 3]);
    const realLoad = lu.solve([2, 0]);
    near(realLoad.real[0], 1);
    near(realLoad.imaginary[0], -1);
    for (const { real, imaginary } of [first, adjoint]) {
        assert.ok(real instanceof Float64Array && real.length === 2);
        assert.ok(imaginary instanceof Float64Array && imaginary.length === 2);
        near(real[0], 1);
        near(real[1], 2);
        near(imaginary[0], 2);
        near(imaginary[1], -1);
    }
    assert.throws(() => lu.solve([1]), RangeError);
    assert.throws(() => lu.solveAdjoint([1, 2], [3]), RangeError);
    assert.throws(() => lu.solve([1, 2], [0, Infinity]), RangeError);
    await assert.rejects(factor({ maxEntries: 1 }), /storage limit/);
    for (const bad of [
        { size: 0 }, { size: 50001 }, { maxEntries: 1000001 }, { entries: new Array(250001) },
        { entries: [[0, 0, 1]] }, { entries: [[0, 0, 1, NaN]] }, { entries: [[0, 2, 1, 0]] },
    ]) await assert.rejects(factor(bad), RangeError);

    // At omega = 2 rad/s, K - omega² M + i omega (alpha M + beta K) = 2 + 2i.
    const oscillator = options => factorHarmonic(module, {
        size: 1, stiffness: [[0, 0, 10]], mass: [[0, 0, 2]], frequency: 1 / Math.PI,
        alpha: 0.25, beta: 0.05, ...options,
    });
    const response = await oscillator();
    const load = response.solve([4]);
    near(load.real[0], 1);
    near(load.imaginary[0], -1);
    near(response.solveAdjoint([4]).imaginary[0], 1);
    near(response.solve([0], [4]).real[0], 1);
    near((await oscillator({ frequency: 0 })).solve([5]).real[0], 0.5);
    near(lu.solve([2, 0]).imaginary[0], -1);
    for (const bad of [
        { frequency: -1 }, { frequency: NaN }, { alpha: -1 }, { beta: Infinity },
        { size: 50001 }, { maxEntries: 0 }, { stiffness: [[0, 0, 1, 0]] },
        { mass: [[0, 1, 1]] }, { mass: new Array(250000) },
    ]) await assert.rejects(oscillator(bad), RangeError);
}

const fluid = await createFluid(module, {
    h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0.001, gravity: [0, 0, -10],
});
fluid.addParticle([0, 0, 0], [0, 0, 0], 1001);
fluid.addParticle([0.1, 0, 0], [0, 0, 0], 1001);
fluid.step(0.0001);
assert.ok(fluid.particle(0).velocity[0] < 0);
near(fluid.particle(0).velocity[0], -fluid.particle(1).velocity[0]);
near(fluid.particle(0).position[2], -5e-8);
assert.throws(() => fluid.step(-0.1), RangeError);
near(fluid.time, 0.0001);
const params = { h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0 };
const longRange = await createFluid(module, { ...params, kernel: "quintic", eos: "tait", basePressure: 10 });
longRange.addParticle([0, 0, 0]);
longRange.addParticle([0.25, 0, 0]);
near(longRange.particle(0).pressure, 10);
longRange.step(0.0001, "euler");
assert.ok(longRange.particle(1).velocity[0] > 0);
await assert.rejects(createFluid(module, { ...params, kernel: "unknown" }), RangeError);

const coupled = await createCoupledSystem(module, params);
const solid = coupled.addBody({ mass: 2 });
coupled.attachMarker(solid, [0, 0.2, 0]);
coupled.addParticle([0.1, 0.2, 0], [0, 0, 0], 1001);
coupled.step(0.0001);
const load = coupled.fluidLoad(solid);
assert.ok(load.force[0] < 0);
near(load.torque[2], -0.2 * load.force[0]);
near(coupled.particle(0).velocity[0], -2 * coupled.state(solid).velocity[0]);
assert.throws(() => coupled.attachMarker(2 ** 32, [0, 0, 0]), RangeError);
assert.throws(() => coupled.step(0), RangeError);
near(coupled.time, 0.0001);

const tank = await createCoupledSystem(module, { ...params, gravity: [0, 0, -9.81] });
const wall = tank.addBody({ fixed: true });
assert.ok(tank.attachShape(wall, { shape: "container", size: [0.6, 0.6, 0.6], spacing: 0.1, layers: 2 }) > 0);
const added = tank.seed({ shape: "box", center: [0, 0, -0.15], size: [0.4, 0.4, 0.1], spacing: 0.1 });
assert.equal(added, 50);
let impulse = 0;
for (let i = 0; i < 1000; i++) {
    tank.step(0.0001);
    impulse += tank.fluidLoad(wall).force[2] * 0.0001;
}
let momentum = 0;
for (let i = 0; i < added; i++) {
    const p = tank.particle(i);
    assert.ok(p.position[2] > -0.3 && p.density > 0);
    momentum += params.mass * p.velocity[2];
}
near(momentum + impulse, -9.81 * added * params.mass * tank.time);
near(tank.state(wall).position[2], 0);
assert.ok(impulse < 0);

const shell = await createShell(module);
for (const [i, p] of [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]].entries()) shell.addNode(p, i !== 3);
const ply = { density: 1000, thickness: 0.003, young: 1e6, poisson: 0.25 };
shell.addTriangle([0, 1, 2], ply);
assert.throws(() => shell.addTriangle([1, 2, 3], ply), RangeError);
shell.addTriangle([1, 3, 2], [ply, { density: 1000, thickness: 0.003, ex: 1e6, ey: 5e5,
    gxy: 2e5, poisson: 0.2, angle: Math.PI / 4 }]);
near(shell.node(3).mass, 1);
near(shell.triangle(1).area, 0.5);
shell.setLoad(3, [0, 0, -1]);
shell.step(0.001);
near(shell.node(3).velocity[2], -0.001);
assert.ok(shell.triangle(0).curvature.some(x => Math.abs(x) > 0));

const flex = await createFlexibleSystem(module, params);
for (const p of points.slice(0, 3)) flex.addNode(p);
flex.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
assert.throws(() => flex.attachMarker(0, [1, 1, 1]), RangeError);
flex.attachMarker(0, [0.2, 0.3, 0.5]);
flex.addParticle([0.3, 0.5, 0.1], [0, 0, 0], 1001);
flex.step(1e-4);
const reaction = flex.markerForce(0);
assert.ok(reaction[2] < 0);
near(flex.fluidLoad(1)[2], 0.3 * reaction[2]);
near(flex.particle(0).velocity[2], -reaction[2] * 1e-4);

const boxes = await createSystem(module);
boxes.setSpringDamper();
boxes.addBody({ box: [2, 2, 1], fixed: true });
boxes.addBody({ radius: 0.1, position: [0, 0, 0.59] });
boxes.step(0.001);
near(boxes.state(1).velocity[2], 0.1);
assert.throws(() => boxes.addBody({ box: [1, 1, 1], radius: 1 }), RangeError);
const lookup = await createColormap(module);
for (const name of palettes) assert.notEqual(lookup(name, 0), lookup(name, 1));

{
    const sim = await createShaftCoupledSystem(module);
    const { world, train } = sim;
    world.setSpringDamper();
    world.setJointSolver("psor");
    for (const part of [world, train]) {
        for (const key of ["step", "reset", "checkpoint", "restore"]) assert.equal(key in part, false);
    }
    const rotor = world.addBody();
    world.setInertia(rotor, [1, 1, 2]);
    const shaft = train.addShaft({ inertia: 1, speed: 3 });
    const ground = train.addShaft({ inertia: 1, fixed: true });
    const motor = train.addMotor(shaft, ground, "torque", 0);
    const axis = [0, 0, 1];
    assert.throws(() => sim.coupleRotation(shaft, rotor, [0, 0, 0]), RangeError);
    assert.throws(() => sim.coupleRotation(2 ** 32, rotor, axis), RangeError);
    assert.throws(() => sim.coupleRotation(shaft, 1, axis), RangeError);
    const link = sim.coupleRotation(shaft, rotor, axis);
    assert.throws(() => sim.reaction(link), RangeError);
    assert.throws(() => sim.step(0), RangeError);
    sim.step(0.1);
    near(sim.time, 0.1);
    near(world.time, sim.time);
    near(world.state(rotor).angularVelocity[2], 1);
    near(train.state(shaft).speed, 1);
    near(sim.reaction(link), -20);
    assert.throws(() => sim.gearboxReactions(link), RangeError);
    const replay = await createShaftCoupledSystem(module);
    const saved = sim.checkpoint();
    replay.restore(saved);
    near(replay.reaction(link), -20);
    assert.throws(() => replay.restore(saved.subarray(0, saved.length - 1)), RangeError);
    for (const system of [sim, replay]) {
        system.train.setMotorTarget(motor, 6);
        system.step(0.1);
        near(system.world.state(rotor).angularVelocity[2], 1.2);
        near(system.train.state(shaft).speed, 1.2);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    assert.equal(replay.world.addBody(), 1);
    assert.equal(replay.train.addShaft({ inertia: 1 }), 2);
    assert.equal(replay.train.addClutch(0, 2, 1), 1);
    replay.restore(saved);
    assert.throws(() => replay.world.state(1), RangeError);
    assert.throws(() => replay.train.state(2), RangeError);
    assert.equal(replay.train.addClutch(0, 1, 1), 1);
}
{
    const sim = await createShaftCoupledSystem(module);
    const body = sim.world.addBody();
    const shaft = sim.train.addShaft({ inertia: 1 });
    // Local X points along world Y. The offset gives a moment arm of two.
    sim.world.setOrientation(body, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    sim.world.setVelocity(body, [0, 6, 0]);
    const link = sim.coupleTranslation(shaft, body, [1, 0, 0], [0, 2, 0]);
    sim.step(0.1);
    near(sim.train.state(shaft).speed, 1);
    near(sim.world.state(body).velocity[1], 5);
    near(sim.world.state(body).angularVelocity[2], 2);
    near(sim.reaction(link), 10);
}

for (const angled of [false, true]) {
    const sim = await createShaftCoupledSystem(module);
    const body = sim.world.addBody();
    sim.world.setOrientation(body, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    // With unit inertias the squared row norm is 14 straight and 10 angled.
    // Choose the input torque so the solved multiplier is 1 N m in both cases.
    const torque = angled ? 5 : 7;
    const a = sim.train.addShaft({ inertia: 1, torque });
    const b = sim.train.addShaft({ inertia: 1 });
    const axis = [2, 0, 0], outputAxis = angled ? [0, 3, 0] : undefined;
    assert.throws(() => sim.addGearbox(a, a, body, -2, axis), RangeError);
    assert.throws(() => sim.addGearbox(a, b, body, 0, axis), RangeError);
    assert.throws(() => sim.addGearbox(a, b, body, -2, [0, 0, 0]), RangeError);
    assert.throws(() => sim.addGearbox(a, b, body, -2, axis, [0, 0, 0]), RangeError);
    const link = sim.addGearbox(a, b, body, -2, axis, outputAxis);
    assert.throws(() => sim.gearboxReactions(link), RangeError);
    sim.step(0.1);
    const result = sim.gearboxReactions(link);
    near(sim.reaction(link), 1);
    near(result.input, -2);
    near(result.output, -1);
    near(sim.train.state(a).speed, (torque - 2) * 0.1);
    near(sim.train.state(b).speed, -0.1);
    const local = angled ? [-2, -1, 0] : [3, 0, 0];
    local.forEach((v, i) => near(result.housing[i], v));
    const spin = sim.world.state(body).angularVelocity;
    near(spin[0], -0.1 * local[1]);
    near(spin[1], 0.1 * local[0]);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    assert.deepEqual(replay.gearboxReactions(link), result);
    for (const system of [sim, replay]) system.step(0.1);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

// GetSpindleTorque from the train reactions of each axle differential and its locking clutch, as
// ShaftDriveline::spindle_torques forms it; a restored system has the train but not the driveline handle.
function trainSpindleTorques(system, line) {
    const n = line.carriers.length, first = line.differentials.length - n;
    const torques = [];
    for (let i = first; i < first + n; i++) {
        const [, left, right] = system.train.planetaryTorques(line.differentials[i]);
        const lock = system.train.reaction(line.locks[i]);
        torques.push(-left - lock, -right + lock);
    }
    return torques;
}

{
    const sim = await createShaftCoupledSystem(module);
    const { train, world } = sim;
    const chassis = world.addBody({ fixed: true });
    // Offset all three ID spaces before installing the driveline.
    const spare = train.addShaft({ inertia: 1 });
    sim.coupleRotation(spare, chassis, [1, 0, 0]);
    const wheels = Array.from({ length: 4 }, () => train.addShaft({ inertia: 1 }));
    train.addClutch(spare, wheels[0], 1, 0);
    const saved = sim.checkpoint();
    for (const bad of [null, [1, 2, 3], [1, 2, 3, 3], [1, 2, 3, 5], [1, 2, 3, 2 ** 32]]) {
        assert.throws(() => sim.addHmmwv4WD(chassis, bad), RangeError);
    }
    assert.throws(() => sim.addHmmwv4WD(1, wheels), RangeError);
    assert.deepEqual(sim.checkpoint(), saved);
    const drive = sim.addHmmwv4WD(chassis, wheels);
    assert.deepEqual(drive, { drive: 5, branches: [6, 7], carriers: [8, 9],
        differentials: [1, 3, 5], locks: [2, 4, 6], gears: [1, 2] });
    assert.throws(() => sim.drivelineSpindleTorques(drive), RangeError);
    train.setTorque(drive.drive, 10);
    sim.step(0.01);
    const open = sim.drivelineSpindleTorques(drive);
    assert.deepEqual(trainSpindleTorques(sim, drive), open);
    assert.equal(open.length, 4);
    assert.ok(Math.abs(open[0]) > 0.1);
    near(open[0], open[1]);
    near(open[2], open[3]);
    // IDs that addHmmwv4WD did not return have no driveline handle.
    assert.throws(() => sim.drivelineSpindleTorques({ ...drive, locks: drive.differentials }), RangeError);
    for (const id of drive.locks) train.setModulation(id, 1);
    train.setTorque(wheels[0], 4);
    train.setTorque(wheels[3], -2);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    assert.deepEqual(trainSpindleTorques(replay, drive), open);
    for (const system of [sim, replay]) {
        system.step(0.01);
        const torques = trainSpindleTorques(system, drive);
        if (system === sim) assert.deepEqual(sim.drivelineSpindleTorques(drive), torques);
        for (const axle of [1, 2]) {
            const [, left, right] = system.train.planetaryTorques(drive.differentials[axle]);
            const lock = system.train.reaction(drive.locks[axle]);
            assert.ok(Math.abs(lock) > 0.1);
            near(torques[2 * axle - 2], -left - lock);
            near(torques[2 * axle - 1], -right + lock);
        }
        assert.equal(system.train.addShaft({ inertia: 1 }), 10);
        assert.equal(system.train.addClutch(0, 10, 1), 7);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

for (const tracked of [false, true]) {
    const type = tracked ? "TrackBrake" : "Brake";
    const json = JSON.stringify({ Name: "Test brake", Type: type, Template: type + "Shafts",
        "Maximum Torque": 4, "Shaft Inertia": 1 });
    for (const spec of [json, { inertia: 1, maxTorque: 4, tracked }]) {
        const sim = await createShaftCoupledSystem(module);
        const body = sim.world.addBody();
        const axle = sim.train.addShaft({ inertia: 1, speed: 10 });
        const brake = sim.addBrake(body, axle, spec);
        assert.deepEqual(brake, { shaft: 1, clutch: 0, coupling: 0 });
        near(sim.brakeLimit(brake), 0);
        assert.throws(() => sim.brakeTorque(brake), RangeError);
        sim.train.setModulation(brake.clutch, 0.5);
        near(sim.brakeLimit(brake), 2);
        sim.step(0.1);
        near(sim.brakeTorque(brake), -2);
        near(sim.train.state(axle).speed, 9.8);
        // The unit-inertia brake shaft and body share the reaction impulse.
        near(sim.train.state(brake.shaft).speed, 0.1);
        near(sim.world.state(body).angularVelocity[1], tracked ? 0.1 : -0.1);
        const replay = await createShaftCoupledSystem(module);
        replay.restore(sim.checkpoint());
        near(replay.brakeTorque(brake), -2);
        near(replay.brakeLimit(brake), 2);
        for (const system of [sim, replay]) {
            system.train.setModulation(brake.clutch, 1);
            system.step(0.1);
            near(system.brakeTorque(brake), -4);
        }
        assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    }
}
{
    const sim = await createShaftCoupledSystem(module);
    const body = sim.world.addBody({ fixed: true });
    const axle = sim.train.addShaft({ inertia: 1, speed: -1 });
    const before = sim.checkpoint();
    for (const bad of [null, {}, "{}", "{", { inertia: 0, maxTorque: 1 }, { inertia: 1, maxTorque: 0 },
        { inertia: 1, maxTorque: Infinity }, { inertia: 1, maxTorque: 4, tracked: 1 }]) {
        assert.throws(() => sim.addBrake(body, axle, bad), RangeError);
    }
    assert.throws(() => sim.brakeLimit({ clutch: 0 }), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
    const brake = sim.addBrake(body, axle, { inertia: 1, maxTorque: 4 });
    sim.train.setModulation(brake.clutch, 1);
    sim.step(1);
    // Stopping a slow reverse axle takes less than the available torque.
    near(sim.brakeLimit(brake), 4);
    near(sim.brakeTorque(brake), 1);
    near(sim.train.state(axle).speed, 0);
}

{
    const sim = await createShaftCoupledSystem(module);
    const axles = [-2, -4].map(speed => sim.train.addShaft({ inertia: 1, speed }));
    const before = sim.checkpoint();
    assert.deepEqual(sim.trackBraking(0.75, 0.5), [1, 0.5]);
    assert.deepEqual(sim.trackBraking(-0.25, 0.5), [0.5, 0.75]);
    const simple = { Type: "TrackDriveline", Template: "SimpleTrackDriveline", "Differential Max Bias": 3 };
    assert.equal(sim.simpleTrackBias(JSON.stringify(simple)), 3);
    assert.throws(() => sim.simpleTrackBias("{}"), RangeError);
    assert.deepEqual(sim.simpleTrack(axles, 80, 0.5, 3), { speed: -3, left: 30, right: 20 });
    assert.deepEqual(sim.simpleTrack(axles, 80, -1, 3, true), { speed: -3, left: 60, right: -20 });
    assert.throws(() => sim.simpleTrack(axles, 80, 0, 0), RangeError);
    assert.throws(() => sim.simpleTrack(axles, 80, 0, 1, 1), RangeError);
    assert.throws(() => sim.trackBraking(NaN, 0), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
}

for (const ratio of [0.5, 0.25]) {
    const sim = await createShaftCoupledSystem(module);
    const chassis = sim.world.addBody({ fixed: true });
    const axles = [1, 1].map(inertia => sim.train.addShaft({ inertia }));
    const json = ratio === 0.5 ? undefined : JSON.stringify({
        Name: "Test track", Type: "TrackDriveline", Template: "TrackDrivelineBDS",
        "Driveshaft Inertia": 0.5, "Differential Box Inertia": 0.6, "Conical Gear Ratio": ratio,
    });
    assert.throws(() => sim.addTrackDriveline(chassis, [0, 0]), RangeError);
    assert.throws(() => sim.addTrackDriveline(chassis, [0, 2]), RangeError);
    assert.throws(() => sim.addTrackDriveline(chassis, axles, "{}"), RangeError);
    const line = sim.addTrackDriveline(chassis, axles, json);
    assert.equal(line.drive, 2);
    assert.equal(line.gears.length, 1);
    assert.throws(() => sim.sprocketTorques(line), RangeError);
    sim.train.setModulation(line.locks[0], 1);
    sim.train.setTorque(line.drive, 10);
    sim.train.setTorque(axles[0], 2);
    sim.step(0.01);
    near(sim.train.state(line.carriers[0]).speed, -ratio * sim.train.state(line.drive).speed);
    const lock = sim.train.reaction(line.locks[0]);
    assert.ok(Math.abs(lock) > 0.1);
    const [, left, right] = sim.train.planetaryTorques(line.differentials[0]);
    const sprockets = sim.sprocketTorques(line);
    near(sprockets[0], -left);
    near(sprockets[1], -right);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    assert.deepEqual(replay.sprocketTorques(line), sprockets);
}

// JSON shaft drivelines apply Chrono's axle sign to custom conical gear ratios.
for (const n of [2, 4]) {
    const sim = await createShaftCoupledSystem(module);
    const chassis = sim.world.addBody({ fixed: true });
    const wheels = Array.from({ length: 4 }, () => sim.train.addShaft({ inertia: 1 }));
    const json = JSON.stringify({
        Name: "Custom", Type: "Driveline", Template: `ShaftsDriveline${n}WD`,
        "Shaft Direction": { "Motor Block": [1, 0, 0], Axle: [0, 1, 0] },
        "Shaft Inertia": n === 2 ? { Driveshaft: 0.5, "Differential Box": 0.6 } : {
            Driveshaft: 0.5, "Front Driveshaft": 0.5, "Rear Driveshaft": 0.5,
            "Central Differential Box": 0.6, "Front Differential Box": 0.6, "Rear Differential Box": 0.6,
        },
        "Gear Ratio": n === 2 ? { "Conical Gear": 0.25 } : {
            "Front Conical Gear": 0.25, "Rear Conical Gear": 0.5,
        },
    });
    const ids = wheels.slice(0, n);
    assert.throws(() => sim.addDrivelineJSON(chassis, ids, "{}"), RangeError);
    assert.throws(() => sim.addDrivelineJSON(chassis, wheels.slice(0, 6 - n), json), RangeError);
    assert.throws(() => sim.addDrivelineJSON(chassis, ids.map(() => 0), json), RangeError);
    const line = sim.addDrivelineJSON(chassis, ids, json);
    assert.equal(line.drive, 4);
    assert.equal(line.carriers.length, n / 2);
    sim.train.setTorque(line.drive, 10);
    sim.step(0.01);
    assert.equal(sim.drivelineSpindleTorques(line).length, n);
    line.carriers.forEach((id, i) => {
        const input = sim.train.state(line.branches[i]).speed;
        assert.ok(input > 0);
        assert.ok(Math.abs(sim.train.state(id).speed + input * [0.25, 0.5][i]) < 1e-8);
    });
}

{
    const sim = await createShaftCoupledSystem(module);
    const ids = [-2, -4, -6, -6, -1, -1].map(speed => sim.train.addShaft({ inertia: 1, speed }));
    const four = ids.slice(0, 4);
    const simple = JSON.stringify({
        Name: "Split", Type: "Driveline", Template: "SimpleDriveline",
        "Front Torque Fraction": 0.5, "Front Differential Max Bias": 2, "Rear Differential Max Bias": 2,
        "Front Conical Gear Ratio": 0.25, "Rear Conical Gear Ratio": 0.25,
    });
    const xwd = JSON.stringify({
        Name: "Truck", Type: "Driveline", Template: "SimpleDrivelineXWD", "Differential Max Bias": 2,
    });
    const before = sim.checkpoint();
    assert.deepEqual(sim.simpleDriveline(four, -19, simple), { speed: -1.125, torques: null });
    assert.equal(sim.simpleDriveline(four, -20, simple).torques.length, 4);
    const split = sim.simpleDriveline(four, 60, simple);
    near(split.speed, -1.125);
    [80, 40, 60, 60].forEach((value, i) => near(split.torques[i], value));
    const truck = sim.simpleDriveline(ids, 90, xwd);
    near(truck.speed, -20 / 6);
    [20, 10, 15, 15, 15, 15].forEach((value, i) => near(truck.torques[i], value));
    near(sim.simpleDriveline(ids.slice(-2), 2, xwd).torques[0], 1);
    for (const invalid of [[], [0], [0, 0], [0, 6]]) {
        assert.throws(() => sim.simpleDriveline(invalid, 60, xwd), RangeError);
    }
    assert.throws(() => sim.simpleDriveline(ids, 60, simple), RangeError);
    assert.throws(() => sim.simpleDriveline(ids, NaN, xwd), RangeError);
    assert.throws(() => sim.simpleDriveline(ids, 60, "{}"), RangeError);
    assert.deepEqual(sim.checkpoint(), before);
}

for (const model of ["hmmwv", "mrole"]) {
    for (const n of model === "hmmwv" ? [2, 4] : [2, 4, 6, 8]) {
        const sim = await createShaftCoupledSystem(module);
        const chassis = sim.world.addBody({ fixed: true });
        const wheels = Array.from({ length: n }, (_, i) => sim.train.addShaft({ inertia: 1 + i }));
        assert.throws(() => sim.addDriveline("unknown", chassis, wheels), RangeError);
        assert.throws(() => sim.addDriveline(model, chassis, wheels.slice(1)), RangeError);
        if (n > 4) assert.throws(() => sim.addDriveline("hmmwv", chassis, wheels), RangeError);
        const drive = sim.addDriveline(model, chassis, wheels);
        const axles = n / 2;
        assert.equal(drive.branches.length, axles);
        assert.equal(drive.carriers.length, axles);
        assert.equal(drive.gears.length, axles);
        assert.equal(drive.groups.length, n === 8 ? 2 : 0);
        assert.equal(drive.differentials.length, axles + Number(n > 2) + drive.groups.length);
        assert.equal(drive.locks.length, drive.differentials.length);
        assert.equal(drive.hangOn !== undefined, n === 6);
        if (n === 2) assert.equal(drive.branches[0], drive.drive);
        if (n === 6) sim.train.setModulation(drive.hangOn, 1);
        sim.train.setTorque(drive.drive, 10);
        sim.step(0.01);
        const torques = sim.drivelineSpindleTorques(drive);
        assert.deepEqual(trainSpindleTorques(sim, drive), torques);
        assert.equal(torques.length, n);
        assert.ok(torques.some(t => Math.abs(t) > 0.01));
        // Spindle torque opposes the axle shaft's change in angular momentum.
        wheels.forEach((id, i) => near(torques[i] * 0.01, -(1 + i) * sim.train.state(id).speed));
        const replay = await createShaftCoupledSystem(module);
        replay.restore(sim.checkpoint());
        assert.deepEqual(trainSpindleTorques(replay, drive), torques);
        for (const system of [sim, replay]) {
            for (const lock of drive.locks) system.train.setModulation(lock, 1);
            system.step(0.01);
        }
        assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    }
}

// Packaged examples keep the vehicle files beside the JS module.
async function vehiclePartFile(vehicle, folder, file) {
    try {
        return await readFile(new URL(file, import.meta.url), "utf8");
    } catch (error) {
        if (error.code !== "ENOENT") throw error;
        const path = [vehicle, folder, file].filter(Boolean).join("/");
        return readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
    }
}

{
    const suspension = await vehiclePartFile("Polaris", "", "Polaris_Rear_TrailingArm.json");
    const barJson = await vehiclePartFile("Polaris", "", "Polaris_Antirollbar.json");
    const sim = await createShaftCoupledSystem(module);
    const { world, train } = sim;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const before = sim.checkpoint();
    for (const args of [[9, suspension], [chassis, barJson], [chassis, suspension, [0, 0, NaN]],
                        [chassis, suspension, undefined, [2, Infinity]]]) {
        assert.throws(() => sim.addThreeLinkIRS(...args), RangeError);
    }
    assert.deepEqual(sim.checkpoint(), before);
    const axle = sim.addThreeLinkIRS(chassis, suspension, [0, 0, 0.07], [2, -3]);
    const mounted = sim.checkpoint();
    for (const supports of [[1], [1, 1], [chassis, 2], [1, 99]]) {
        assert.throws(() => world.addAntirollBar(chassis, supports, barJson), RangeError);
    }
    assert.throws(() => world.addAntirollBar(chassis, axle.arms, suspension), RangeError);
    assert.deepEqual(sim.checkpoint(), mounted);
    const bar = world.addAntirollBar(chassis, axle.arms, barJson, [-1.999488, 0, 0.4318]);
    const bodies = [...axle.spindles, ...axle.arms, ...axle.upper, ...axle.lower, ...bar.arms];
    const joints = [...axle.hubs, ...axle.balls.flat(), ...axle.universals.flat(), ...bar.hinges, ...bar.droplinks];
    assert.equal(new Set(bodies).size, 10);
    assert.equal(new Set(joints).size, 16);
    assert.deepEqual([...axle.springs, ...axle.shocks].sort(), [0, 1, 2, 3]);
    assert.deepEqual(axle.shafts.map(id => train.state(id).speed), [-2, 3]);
    near(axle.track, 1.232);
    near(world.state(axle.spindles[0]).position[2], 0.40504);
    near(world.state(bar.arms[0]).position[0], -1.999488);
    world.applyForce(axle.spindles[0], [0, 0, 1000]);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) system.step(0.0001);
    assert.notEqual(world.state(bar.arms[0]).angularVelocity[1], 0);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

{
    const acv = file => vehiclePartFile("articulated_chassis", "", `ACV_${file}.json`);
    const frontJSON = await acv("FrontChassis");
    // A multibyte name checks that the two JSON files are split at a UTF-8 byte offset.
    const rearJSON = (await acv("RearChassis")).replace("ACV Rear", "ACV Arrière");
    const connectorJSON = await acv("Connector");
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const front = world.addChassis(frontJSON, { fixed: true, position: [1, 2, 3],
        rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] });
    const before = world.checkpoint();
    for (const args of [[null, rearJSON, connectorJSON], [front, frontJSON, connectorJSON],
                        [front, rearJSON, "{}"], [front, rearJSON, null],
                        [{ ...front, rear: [0, NaN, 0] }, rearJSON, connectorJSON]]) {
        assert.throws(() => world.addRearChassis(...args), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    const { chassis, joint, actuator } = world.addRearChassis(front, rearJSON, connectorJSON);
    assert.equal(chassis.body, 1);
    assert.equal(chassis.driver, null);
    assert.ok(Number.isInteger(actuator) && actuator !== joint);
    const hitch = world.pointToWorld(front.body, front.rear);
    const mounted = world.pointToWorld(chassis.body, chassis.front);
    [1, 1, 3.1].forEach((v, i) => {
        near(hitch[i], v);
        near(mounted[i], v);
    });
    world.setSteering(actuator, 0.01);
    const target = -0.01 * Math.PI / 6;
    near(world.steeringState(actuator).target, target);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (const scene of [world, copy]) {
        scene.step(0.01);
        const [x, y] = scene.directionToWorld(chassis.body, [1, 0, 0]);
        assert.ok(Math.abs(Math.atan2(-x, y) - target) < 1e-7);
    }
    assert.deepEqual(copy.checkpoint(), world.checkpoint());

    for (const kind of ["Hitch", "Torsion", "FifthWheel"]) {
        const connector = { Name: kind, Type: "ChassisConnector", Template: "ChassisConnector" + kind };
        if (kind === "Torsion") connector["Torsional Stiffness"] = 7085;
        const link = world.addRearChassis(front, rearJSON, JSON.stringify(connector));
        assert.equal(link.actuator, null);
        assert.ok(Number.isInteger(link.joint) && link.joint > joint);
        const point = world.pointToWorld(link.chassis.body, link.chassis.front);
        point.forEach((v, i) => near(v, hitch[i]));
    }
}

{
    const json = await vehiclePartFile("hmmwv", "chassis", "HMMWV_Chassis.json");
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const before = world.checkpoint();
    for (const options of [null, { speed: Infinity }, { fixed: true, speed: 1 }, { fixed: 1 },
        { omitContact: "yes" }, { position: [0, NaN, 0] }, { rotation: [1, 0] }, { rotation: [0, 0, 0, 0] }]) {
        assert.throws(() => world.addChassis(json, options), RangeError);
    }
    assert.throws(() => world.addChassis("{}"), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    const { body, reference, driver, front, rear } = world.addChassis(json, {
        position: [1, 2, 3], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2], speed: 4,
    });
    assert.equal(body, 0);
    assert.equal(front, null);
    near(world.massProperties().mass, 2086.52);
    const checkPoint = (local, expected) => {
        const actual = world.pointToWorld(body, local);
        expected.forEach((value, i) => near(actual[i], value));
    };
    // The requested frame is yawed 90 degrees, with the COM offset in local X and Z.
    checkPoint([0, 0, 0], [1, 2.056, 3.213]);
    checkPoint(reference.position, [1, 2, 3]);
    checkPoint(driver.position, [0.3, 2.87, 4.05]);
    checkPoint(rear, [1, -0.5, 2.75]);
    near(Math.hypot(...reference.rotation), 1);
    near(Math.abs(driver.rotation.reduce((dot, x, i) => dot + x * reference.rotation[i], 0)), 1);
    const fixed = world.addChassis(json, { fixed: true });
    assert.equal(fixed.body, 1);
    world.applyForce(fixed.body, [100, 0, 0]);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (const scene of [world, copy]) scene.step(0.125);
    checkPoint(reference.position, [1, 2.5, 3]);
    near(world.state(fixed.body).velocity[0], 0);
    assert.deepEqual(copy.checkpoint(), world.checkpoint());
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const a = world.addBody({ fixed: true });
    const b = world.addBody({ position: [1.5, 0, 0] });
    const anchor = [0, 0, 0];
    const add = law => world.addTsda(a, b, anchor, anchor, JSON.stringify(law));
    const map = { Deformation: [1, 2], "Map Data": [[0, 0, 0], [1, 20, 40]], Preload: 5 };
    const damper = { "Damping Coefficient": 120, "Degressivity Compression": 2, "Degressivity Expansion": 3 };
    const before = world.checkpoint();
    for (const law of [{ ...map, Deformation: [1, 1] }, { ...map, "Map Data": [[0, 1], [1, 2]] },
                       { ...damper, "Degressivity Compression": -1 }]) {
        assert.throws(() => add(law), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    const ids = [add(map), add(damper)];
    for (const speed of [0.5, -2, 1.5]) {
        world.setVelocity(b, [speed, 0, 0]);
        near(world.springState(ids[0]).force, 5 - 30 * speed);
        near(world.springState(ids[1]).force, -120 * speed / (1 + Math.abs(speed) * (speed < 0 ? 2 : 3)));
    }
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (const scene of [world, copy]) scene.step(0.0001);
    assert.deepEqual(world.checkpoint(), copy.checkpoint());
}

for (const variant of ["bushings", "mapShock"]) {
    const file = `HMMWV_DoubleWishboneFront_${variant}.json`;
    const text = await vehiclePartFile("hmmwv", "suspension", file);
    const sim = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = sim;
    world.setJointSolver("bb");
    const base = world.addBody({ fixed: true });
    const axle = sim.addDoubleWishbone(base, text);
    assert.deepEqual(axle.tierods, [null, null]);
    assert.equal(axle.links.length, 2);
    for (const { body, universal, ball } of axle.links) {
        assert.ok(world.state(body).position.every(Number.isFinite));
        assert.ok(Number.isInteger(universal) && Number.isInteger(ball) && universal !== ball);
    }
    const compliant = variant === "bushings";
    if (compliant) {
        assert.deepEqual(axle.hinges, [[null, null], [null, null]]);
        assert.deepEqual(axle.bushings, [[0, 1], [2, 3]]);
    } else {
        assert.deepEqual(axle.bushings, [[null, null], [null, null]]);
        assert.ok(axle.hinges.flat().every(Number.isInteger));
    }
    assert.equal(world.addBody({ fixed: true }), 11);
    const dt = 0.00001;
    for (let i = 0; i < 20; i++) sim.step(dt);
    if (compliant) {
        for (const id of axle.bushings.flat()) {
            const { wrench } = world.bushingState(id);
            assert.ok(wrench.every(Number.isFinite) && Math.hypot(...wrench) > 0);
        }
    }
    const copy = await createShaftCoupledSystem(module);
    copy.restore(sim.checkpoint());
    for (const scene of [sim, copy]) scene.step(dt);
    assert.deepEqual(sim.checkpoint(), copy.checkpoint());
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const a = world.addBody({ fixed: true }), b = world.addBody({ position: [1, 0, 0] });
    const origin = [0, 0, 0];
    const law = JSON.stringify({
        "Free Length": 1, "Minimum Length": 0.9, "Maximum Length": 1.1, Preload: 5,
        "Spring Curve Data": [[-1, -100], [1, 100]],
        "Damping Curve Data": [[-1, -10], [1, 10]],
    });
    world.setVelocity(b, [0.2, 0, 0]);
    assert.equal(world.addSpring(a, b, 1, 10, 0), 0);
    const before = world.checkpoint();
    for (const args of [[a, a, origin, origin, law], [a, b, origin, [0, NaN, 0], law],
                        [a, b, origin, origin, "{}"], [a, b, origin, origin, law.replace("0.9", "1.2")]]) {
        assert.throws(() => world.addTsda(...args), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    // Local anchors put each element 10 mm into its respective 1000 N stop.
    for (const sign of [-1, 1]) {
        const id = world.addTsda(a, b, origin, [sign * 0.11, 0, 0], law);
        assert.equal(id, sign < 0 ? 1 : 2);
        const state = world.springState(id);
        near(state.length, 1 + sign * 0.11);
        near(state.velocity, 0.2);
        near(state.force, 5 - 2 - sign * (11 + 1000));
    }
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(world.checkpoint());
    for (const system of [world, replay]) system.step(0.001);
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

for (const end of ["Front", "Rear"]) {
    const json = await vehiclePartFile("hmmwv", "suspension", `HMMWV_DoubleWishbone${end}.json`);
    const sim = await createShaftCoupledSystem(module);
    const { world } = sim;
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const front = end === "Front";
    const rack = front ? world.addSteering(chassis,
        await vehiclePartFile("hmmwv", "steering", "HMMWV_RackPinion.json"), [-0.25, 0, 0.054]) : undefined;
    const before = sim.checkpoint();
    for (const args of [[chassis, "{}"], [chassis, json, [Infinity, 0, 0]], [chassis, json, undefined, [1]],
                        [chassis, json, undefined, undefined, 99]]) {
        assert.throws(() => sim.addDoubleWishbone(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    const axle = sim.addDoubleWishbone(chassis, json, [0, 0, 0], [2, -3], rack?.link);
    const sequence = (n, first) => Array.from({ length: n }, (_, i) => first + i);
    const ordered = ids => ids.sort((a, b) => a - b);
    near(axle.track, 1.82);
    assert.deepEqual(ordered([...axle.spindles, ...axle.uprights, ...axle.upper, ...axle.lower]),
        sequence(8, front ? 2 : 1));
    assert.deepEqual(ordered([...axle.hubs, ...axle.tierods, ...axle.hinges.flat(), ...axle.balls.flat()]),
        sequence(12, front ? 2 : 0));
    assert.deepEqual(ordered([...axle.springs, ...axle.shocks]), [0, 1, 2, 3]);
    assert.deepEqual(axle.shafts, [0, 1]);
    assert.deepEqual(axle.couplings, [0, 1]);
    for (const i of [0, 1]) {
        near(world.state(axle.upper[i]).position[1], (i ? -1 : 1) * 0.589);
        near(world.state(axle.lower[i]).position[1], (i ? -1 : 1) * 0.547);
        near(sim.train.state(axle.shafts[i]).speed, i ? 3 : -2);
        const spring = world.springState(axle.springs[i]);
        near(spring.length, front ? Math.hypot(0.007, 0.033, 0.244) : Math.hypot(0.007, 0.041, 0.303));
        assert.ok(spring.force > 0);
        near(world.springState(axle.shocks[i]).force, 0);
    }
    if (rack) world.setSteering(rack.actuator, 0.0005);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) system.step(0.0001);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    assert.ok(Number.isFinite(sim.reaction(axle.couplings[0])));
    assert.notEqual(world.springState(axle.shocks[0]).velocity, 0);
    if (rack) assert.ok(world.steeringState(rack.actuator).displacement < 0);
}

{
    // The package flattens asset paths. The manifest itself resolves exact
    // relative names, including shared wheel and brake specifications.
    const json = await vehiclePartFile("hmmwv", "vehicle", "HMMWV_Vehicle_4WD.json");
    const manifest = JSON.parse(json);
    const names = new Set([manifest.Chassis, ...manifest["Steering Subsystems"],
        ...manifest.Axles, manifest.Driveline].flatMap(section => Object.entries(section)
        .filter(([key]) => key.endsWith("Input File")).map(([, name]) => name)));
    const parts = Object.fromEntries(await Promise.all([...names].map(async name =>
        [name, await vehiclePartFile(...name.split("/"))])));
    const tire = await vehiclePartFile("hmmwv", "tire", "HMMWV_FialaTire.json");
    const sim = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world, train } = sim;
    world.setJointSolver("bb");
    const spare = world.addBody({ fixed: true });
    const shaft = train.addShaft({ inertia: 1 });
    const saved = sim.checkpoint();
    function reject(...args) {
        assert.throws(() => sim.addWheeledVehicle(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), saved);
    }
    reject("{}", parts);
    reject(JSON.stringify({ ...manifest, Driveline: { ...manifest.Driveline, "Suspension Indexes": [0, 0] } }), parts);
    reject(json, null);
    reject(json, Object.create(parts));
    reject(json, { ...parts, ["invalid\0key"]: "{}" });
    for (const name of names) {
        const { [name]: text, ...rest } = parts;
        reject(json, { ...rest, [name.split("/").at(-1)]: text });
        reject(json, { ...parts, [name]: "{}" });
    }
    for (const options of [null, { position: [1, 2] }, { position: [1e18, 1e18, 1e18] },
        { rotation: [0, 0, 0, 0] }, { speed: Infinity }, { spin: [0, 0, , 0] }, { tire: "{}" }, { tire: tire + "\0" }]) {
        reject(json, parts, options);
    }

    // Deliberately nonuniform corner speeds expose any wheel-order swaps.
    const spin = [3, 5, 6, 2];
    const { chassis, steering, front, rear, wheels, brakes, line, wheelbase, driven } =
        sim.addWheeledVehicle(json, parts, { position: [3, -2, 0.476], speed: 1.8,
            rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2], spin, tire });
    near(wheelbase, 3.378);
    assert.deepEqual(driven, [0, 1]);
    assert.equal(chassis.body, spare + 1);
    assert.equal(Math.min(...front.shafts, ...rear.shafts), shaft + 1);
    assert.equal(line.differentials.length, 3);
    assert.equal(line.gears.length, 2);
    assert.equal(new Set(brakes).size, 4);
    [3, -2, 0.476].forEach((x, i) => near(world.pointToWorld(chassis.body, chassis.reference.position)[i], x));
    near(world.state(chassis.body).velocity[1], 1.8);
    near(world.state(steering.arm).position[0], 3 - 0.249);
    for (const [i, rate] of spin.entries()) {
        const axle = i < 2 ? front : rear;
        const wheel = world.wheelState(wheels[i]);
        const side = i % 2;
        near(wheel.position[0], 3 + (side ? 0.91 : -0.91));
        near(wheel.position[1], -2 + (i < 2 ? 1.688965 - 0.040 : -1.688965 + 0.036));
        near(wheel.omega, rate);
        near(train.state(axle.shafts[side]).speed, -rate);
        near(wheel.depth, 0.02);
        near(wheel.force[2], 3477);
        assert.ok(world.springState(axle.springs[side]).force > 0);
        world.setBraking(brakes[i], 0.1);
        near(world.brakeState(brakes[i]).capacity, 400);
    }
    const power = sim.addShaftPowertrain(chassis.body, line.drive,
        await vehiclePartFile("hmmwv", "powertrain", "HMMWV_EngineShafts.json"),
        await vehiclePartFile("hmmwv", "powertrain", "HMMWV_AutomaticTransmissionShafts.json"));
    sim.controlShaftPowertrain(power, 0.25, 1);
    world.setSteering(steering.actuator, 0.0001);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const run of [sim, replay]) {
        run.step(0.0001);
        near(run.train.engineState(power.engine).throttle, 0.25);
        near(run.world.steeringState(steering.actuator).displacement, -0.0001 * Math.PI / 6);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());

    // Prototype names are ordinary part keys only when explicitly supplied.
    const path = manifest.Chassis["Input File"];
    const custom = json.replace(path, "__proto__");
    const bare = await createShaftCoupledSystem(module);
    assert.throws(() => bare.addWheeledVehicle(custom, parts), RangeError);
    const car = bare.addWheeledVehicle(custom, { ...parts, ["__proto__"]: parts[path] });
    assert.equal(car.chassis.body, 0);
    near(bare.world.state(car.chassis.body).position[2], 0.213);
    for (const wheel of car.wheels) {
        near(bare.world.wheelState(wheel).omega, 0);
        assert.throws(() => bare.world.setWheelRoad(wheel), RangeError);
    }
}

for (const full of [false, true]) {
    const sim = await createShaftCoupledSystem(module);
    const install = full ? sim.addHmmwvFull : sim.addHmmwvReduced;
    const { world, train } = sim;
    world.setSpringDamper();
    world.setJointSolver("psor");
    // Existing components shift body, shaft, link, and coupling handles.
    const spare = world.addBody({ fixed: true });
    const a = train.addShaft({ inertia: 1 });
    const b = train.addShaft({ inertia: 1 });
    const link = train.addClutch(a, b, 1, 0);
    const coupling = sim.coupleRotation(a, spare, [1, 0, 0]);
    const before = sim.checkpoint();
    for (const options of [null, { position: [1, 2] }, { position: [0, 0, NaN] },
        { rotation: [0, 0, 0, 0] }, { rotation: [1, 0, 0] }, { rotation: [1, 0, 0, Infinity] },
        { speed: Infinity, spin: [0, 0, 0, 0] }, { spin: [0, 1] }, { spin: [0, 1, , 3] },
        { spin: [1, 2, 3, NaN] }, { position: [1e18, 1e18, 1e18] }]) {
        assert.throws(() => install(options), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    const spin = [2, 3, 4, 5];
    const { chassis, rack, pitman, front, rear, wheels, brakes, line, power } = install({
        position: [3, -2, 1], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2], speed: 1.2, spin,
    });
    // Reference frame yawed 90 degrees. The chassis body is at its COM.
    const body = world.state(chassis);
    [3, -2 + 0.056, 1 + 0.213].forEach((v, i) => near(body.position[i], v));
    [0, 1.2, 0].forEach((v, i) => near(body.velocity[i], v));
    const steering = full ? pitman : rack;
    const bodies = [chassis, steering.link, ...front.spindles, ...front.uprights, ...rear.spindles, ...rear.uprights];
    if (full) bodies.push(pitman.arm, ...front.upper, ...front.lower, ...rear.upper, ...rear.lower);
    const count = full ? 19 : 10;
    assert.deepEqual(bodies.sort((x, y) => x - y), Array.from({ length: count }, (_, i) => spare + 1 + i));
    assert.throws(() => world.state(spare + count + 1), RangeError);
    world.setSteering(steering.actuator, 0.25);
    near(world.steeringState(steering.actuator).input, 0.25);
    assert.throws(() => world.steeringState(full ? pitman.hinge : rack.guide), RangeError);
    for (const axle of [front, rear]) {
        near(axle.track, 1.82);
        if (full) {
            assert.equal(axle.links, null);
            assert.equal(axle.tierods.length, 2);
            for (const id of axle.springs) assert.ok(world.springState(id).force > 0);
        } else {
            assert.deepEqual(axle.rods.map(row => row.length), [5, 5]);
        }
        for (const shock of axle.shocks) assert.ok(world.springState(shock).length > 0);
    }
    assert.deepEqual([wheels.length, brakes.length], [4, 4]);
    for (const [i, rate] of spin.entries()) {
        const axle = i < 2 ? front : rear;
        const wheel = world.wheelState(wheels[i]);
        near(wheel.omega, rate);
        near(train.state(axle.shafts[i % 2]).speed, -rate);
        const center = world.state(axle.spindles[i % 2]).position;
        wheel.position.forEach((v, j) => near(v, center[j]));
        world.setBraking(brakes[i], 0.1 * (i + 1));
    }
    brakes.forEach((id, i) => near(world.brakeState(id).modulation, 0.1 * (i + 1)));
    const shafts = [...front.shafts, ...rear.shafts, line.drive, ...line.branches, ...line.carriers,
        power.motor, power.block, power.input];
    assert.equal(new Set(shafts).size, shafts.length);
    assert.equal(Math.min(...shafts), b + 1);
    for (const id of shafts) assert.ok(Number.isFinite(train.state(id).speed));
    const links = [...line.differentials, ...line.locks];
    assert.equal(new Set(links).size, 6);
    assert.equal(Math.min(...links), link + 1);
    for (const id of line.locks) train.setModulation(id, 0.5);
    const couplings = [...front.couplings, ...rear.couplings, ...line.gears, power.coupling];
    assert.equal(new Set(couplings).size, 7);
    assert.equal(Math.min(...couplings), coupling + 1);
    assert.equal(power.clutch, null);
    assert.equal(train.converterState(power.converter).torques.length, 3);
    sim.controlShaftPowertrain(power, 0.25, 2);
    assert.equal(train.transmissionState(power.transmission).gear, 2);
    assert.equal(world.addBody({ fixed: true }), spare + count + 1);
    assert.equal(train.addShaft({ inertia: 1 }), Math.max(...shafts) + 1);
    assert.equal(train.addClutch(a, b, 1, 0), Math.max(...links) + 1);
}

for (const full of [false, true]) {
    const sim = await createShaftCoupledSystem(module);
    const install = full ? sim.addHmmwvFull : sim.addHmmwvReduced;
    const parked = install();
    const moving = install({ speed: 2.2 });
    near(sim.world.state(parked.chassis).position[2], (full ? 0.466 : 0.44) + 0.213);
    for (const wheel of parked.wheels) near(sim.world.wheelState(wheel).omega, 0);
    for (const wheel of moving.wheels) near(sim.world.wheelState(wheel).omega, 5);
    assert.equal(moving.chassis, parked.chassis + (full ? 19 : 10));
    assert.notEqual(moving.power.engine, parked.power.engine);
}

{
    // Restore a full vehicle with a pending steering command and tire loads.
    const sim = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    sim.world.setJointSolver("bb");
    const { pitman } = sim.addHmmwvFull();
    sim.world.setSteering(pitman.actuator, 0.0001);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) {
        system.step(0.0001);
        near(system.world.steeringState(pitman.actuator).displacement, -0.0001 * Math.PI / 6);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

{
    const spec = await vehiclePartFile("hmmwv", "steering", "HMMWV_PitmanArm.json");
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setJointSolver("bb");
    const chassis = world.addBody({ fixed: true });
    const origin = [1.24498, 0, 0.101322], rotation = [0.98699637, 0, 0.16074256, 0];
    const before = world.checkpoint();
    for (const args of [[chassis, "{}"], [chassis + 1, spec], [chassis, spec, [NaN, 0, 0]],
                        [chassis, spec, origin, [0, 0, 0, 0]]]) {
        assert.throws(() => world.addPitmanArm(...args), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    const { arm, link, hinge, actuator, universal, idler } = world.addPitmanArm(chassis, spec, origin, rotation);
    assert.deepEqual([link, arm].sort(), [1, 2]);
    assert.deepEqual([hinge, actuator, universal, idler].sort(), [0, 1, 2, 3]);
    near(world.state(arm).position[1], 0.249);
    near(world.state(link).position[1], 0);
    assert.throws(() => world.setSteering(hinge, 0), RangeError);
    assert.throws(() => world.setSteering(actuator, 1.1), RangeError);
    assert.throws(() => world.steeringState(idler), RangeError);
    world.setSteering(actuator, 0.01);
    const target = -0.01 * Math.PI / 6;
    // ChLinkMotorRotationAngle corrects half of the angle error with the vector part of a quaternion: tan, not the angle.
    const speed = 2 * Math.tan(target / 2) / 0.01;
    const pending = world.steeringState(actuator);
    near(pending.input, 0.01);
    near(pending.target, target);
    near(pending.displacement, 0);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(world.checkpoint());
    for (const scene of [world, replay]) {
        scene.step(0.01);
        const state = scene.steeringState(actuator);
        assert.ok(Math.abs(state.displacement - target) < 1e-7);
        assert.ok(Math.abs(state.velocity - speed) < 1e-9);
        assert.ok(scene.state(link).position[1] < 0);
    }
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

{
    const spec = await vehiclePartFile("hmmwv", "steering", "HMMWV_RackPinion.json");
    const travel = -0.1 * 50 * Math.PI / 180;
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({ fixed: true });
    const before = world.checkpoint();
    for (const args of [[base, "{}"], [base + 1, spec], [base, spec, [0, NaN, 0]],
                        [base, spec, undefined, [0, 0, 0, 0]]]) {
        assert.throws(() => world.addSteering(...args), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    const rotated = world.addSteering(base, spec, [1, 2, 3], [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
    assert.equal(rotated.link, 1);
    world.setSteering(rotated.actuator, -1);
    const pending = world.steeringState(rotated.actuator);
    near(pending.input, -1);
    near(pending.target, -travel);
    near(pending.displacement, 0);
    const saved = world.checkpoint();
    for (const input of [NaN, -1.01, 1.01]) {
        assert.throws(() => world.setSteering(rotated.actuator, input), RangeError);
    }
    assert.throws(() => world.setSteering(rotated.guide, 0), RangeError);
    assert.throws(() => world.steeringState(rotated.guide), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(saved);
    for (const scene of [world, replay]) {
        scene.step(0.125);
        const state = scene.steeringState(rotated.actuator);
        near(state.displacement, -travel);
        near(state.velocity, -travel / 0.125);
        near(scene.state(rotated.link).position[2], 3 - travel);
    }
    assert.deepEqual(replay.checkpoint(), world.checkpoint());

    const sim = await createShaftCoupledSystem(module);
    sim.world.setJointSolver("bb");
    const chassis = sim.world.addBody({ fixed: true, mass: 1200 });
    const rack = sim.world.addSteering(chassis, spec, [-0.25, 0, 0.054]);
    const front = await vehiclePartFile("hmmwv", "suspension", "HMMWV_DoubleWishboneReducedFront.json");
    const axle = sim.addReducedAxle(chassis, front, [0, 0, 0], [0, 0], rack.link);
    for (let i = 1; i <= 40; i++) {
        sim.world.setSteering(rack.actuator, i * 0.0005);
        sim.step(0.0001);
    }
    assert.ok(Math.abs(sim.world.steeringState(rack.actuator).displacement - 0.02 * travel) < 1e-7);
    // Both rear-mounted tie rods steer the spindles left as the rack moves right.
    for (const spindle of axle.spindles) {
        assert.ok(sim.world.directionToWorld(spindle, [0, 1, 0])[0] < -0.001);
    }
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({ fixed: true });
    const body = world.addBody({ position: [2, 0, 0] });
    const start = [0, 1, 0], end = [2, 1, 0];
    assert.throws(() => world.addDistanceAt(base, body, start, end, 0), RangeError);
    assert.throws(() => world.addDistanceAt(base, body, start, end, 2, "other"), RangeError);
    assert.equal(world.addDistanceAt(base, body, start, end, 2), 0);
    world.setVelocity(body, [2, 0, 0]);
    world.step(0.001);
    // The horizontal rod's impulse at Y=1 produces an equal change in angular speed.
    near(world.state(body).velocity[0], 1);
    near(world.state(body).angularVelocity[2], 1);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(world.checkpoint());
    for (const system of [world, replay]) system.step(0.001);
    assert.deepEqual(replay.checkpoint(), world.checkpoint());

    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.addBody({ fixed: true });
    world.addBody({ position: [2, 0, 0] });
    world.setAngularVelocity(body, [0, 0, 1]);
    assert.equal(world.addSpring(base, body, 1, 10, 2), 0);
    assert.equal(world.addSpringAt(base, body, start, start, 1, 10, 2), 1);
    near(world.springState(0).force, -10);
    assert.deepEqual(world.springState(1), { length: 2, velocity: -1, force: -8 });
    assert.throws(() => world.springState(2), RangeError);
}

for (const end of ["Front", "Rear"]) {
    const json = await vehiclePartFile("hmmwv", "suspension", `HMMWV_DoubleWishboneReduced${end}.json`);
    const sim = await createShaftCoupledSystem(module);
    const chassis = sim.world.addBody({ fixed: true });
    const steering = end === "Front" ? sim.world.addBody({ fixed: true }) : undefined;
    const before = sim.checkpoint();
    for (const args of [[chassis, "{}"], [chassis, json, [NaN, 0, 0]], [chassis, json, undefined, [1]],
                        [chassis, json, undefined, undefined, 99]]) {
        assert.throws(() => sim.addReducedAxle(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    const axle = sim.addReducedAxle(chassis, json, [1, 0, 0], [2, -3], steering);
    near(axle.track, 1.82);
    assert.deepEqual(axle.rods.map(row => row.length), [5, 5]);
    assert.equal(new Set([...axle.hubs, ...axle.rods.flat()]).size, 12);
    assert.deepEqual(axle.shocks, [0, 1]);
    const front = end === "Front";
    const length = front ? Math.hypot(0.007, 0.045, 0.37) : Math.hypot(0.007, 0.046, 0.361);
    const force = front ? 167062 * (0.339 - length) : 369149 * (0.382 - length);
    for (const i of [0, 1]) {
        near(sim.world.state(axle.spindles[i]).position[1], i ? -0.91 : 0.91);
        near(sim.world.state(axle.uprights[i]).position[1], i ? -0.751 : 0.751);
        near(sim.train.state(axle.shafts[i]).speed, i ? 3 : -2);
        const shock = sim.world.springState(axle.shocks[i]);
        near(shock.length, length);
        near(shock.velocity, 0);
        assert.ok(Math.abs(shock.force - force) < 1e-7);
    }
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) system.step(0.0001);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    assert.ok(Number.isFinite(sim.reaction(axle.couplings[0])));
    assert.notEqual(sim.world.springState(axle.shocks[0]).velocity, 0);
}

{
    const rigid = await vehiclePartFile("generic", "suspension", "RigidSuspension.json");
    const pinned = await vehiclePartFile("generic", "suspension", "RigidPinnedAxle.json");
    // A fixed rig has no longitudinal motion. Joint residuals must not
    // turn a spinning tire into a saturated slip load at each step.
    const pads = await vehiclePartFile("generic", "brake", "BrakeShafts.json");
    const tire = await vehiclePartFile("hmmwv", "tire", "HMMWV_FialaTire.json");
    const rimFile = await vehiclePartFile("hmmwv", "wheel", "HMMWV_Wheel.json");
    for (const mode of ["psor", "bb"]) {
        const rig = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        const { world, train } = rig;
        world.setJointSolver(mode);
        const mount = world.addBody({ fixed: true, position: [0, 0, 0.45] });
        const axle = rig.addRigidAxle(mount, pinned, [0, 0, 0], [6, 6]);
        const wheels = axle.spindles.map(id => world.addWheel(id, rimFile, tire));
        for (const shaft of axle.shafts) {
            const brake = rig.addBrake(axle.tube, shaft, pads);
            train.setModulation(brake.clutch, 0.15);
        }
        for (let i = 0; i < 100; i++) rig.step(0.0005);
        for (const wheel of wheels) {
            const { omega, force } = world.wheelState(wheel);
            near(omega, 6 - 0.05 * 600 / (0.4 + 0.000496 + 7.3143));
            near(force[0], 0);
            near(force[1], 0);
        }
        for (let i = 100; i < 180; i++) rig.step(0.0005);
        for (const wheel of wheels) near(world.wheelState(wheel).omega, 0);
    }

    const moving = await createShaftCoupledSystem(module);
    const frame = moving.world.addBody({});
    moving.world.setVelocity(frame, [3, 0, 0]);
    moving.world.setAngularVelocity(frame, [0, 0, 2]);
    const axle = moving.addRigidAxle(frame, rigid, [1, 0, 0], [4, -5]);
    axle.spindles.forEach((id, i) => {
        const hub = moving.world.state(id);
        const y = i === 0 ? 1.1 : -1.1;
        near(hub.position[1], y);
        near(hub.velocity[0], 3 - 2 * y);
        near(hub.velocity[1], 2);
        near(hub.angularVelocity[1], [4, -5][i]);
        near(hub.angularVelocity[2], 2);
        near(moving.train.state(axle.shafts[i]).speed, -hub.angularVelocity[1]);
    });

    const sim = await createShaftCoupledSystem(module);
    const chassis = sim.world.addBody({ fixed: true });
    const front = sim.addRigidAxle(chassis, rigid);
    assert.deepEqual(front, { spindles: [1, 2], hubs: [0, 1], shafts: [0, 1], couplings: [0, 1],
        tube: null, pin: null, track: 2.2 });
    const before = sim.checkpoint();
    for (const args of [[99, rigid], [chassis, "{}"], [chassis, pinned, [NaN, 0, 0]],
                        [chassis, rigid, [0, 0, 0], [1, Infinity]]]) {
        assert.throws(() => sim.addRigidAxle(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    const rear = sim.addRigidAxle(chassis, pinned, [-2, 0, 0]);
    near(rear.track, 2.2);
    near(sim.world.state(rear.tube).position[0], -2);
    assert.deepEqual([...rear.hubs, rear.pin].sort(), [2, 3, 4]);
    assert.deepEqual([...rear.spindles, rear.tube].sort(), [3, 4, 5]);
    assert.deepEqual(rear.shafts, [2, 3]);
    assert.deepEqual(rear.couplings, [2, 3]);
    const wheel = await vehiclePartFile("hmmwv", "wheel", "HMMWV_Wheel.json");
    const rim = sim.world.addWheel(rear.spindles[0], wheel);
    sim.train.setTorque(rear.shafts[0], -10);
    sim.step(0.001);
    const omega = sim.world.wheelState(rim).omega;
    assert.ok(omega > 0);
    near(sim.train.state(rear.shafts[0]).speed, -omega);
    assert.ok(Number.isFinite(sim.reaction(rear.couplings[0])));
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) system.step(0.001);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

{
    const wheel = await vehiclePartFile("hmmwv", "wheel", "HMMWV_Wheel.json");
    const tire = await vehiclePartFile("hmmwv", "tire", "HMMWV_FialaTire.json");
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const spindle = world.addBody({ mass: 4, position: [0, 0, 0.45] });
    world.setInertia(spindle, [1, 2, 1]);
    const before = world.checkpoint();
    for (const args of [[spindle, tire], [spindle, wheel, wheel], [spindle, wheel, null],
                        [spindle, wheel, tire, Infinity], [spindle + 1, wheel]]) {
        assert.throws(() => world.addWheel(...args), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    const id = world.addWheel(spindle, wheel, tire);
    assert.equal(id, 0);
    near(world.massProperties().mass, 4 + 18.8 + 37.6);
    near(world.massProperties().inertia[1][1], 2 + 0.6243 + 6.69);
    assert.throws(() => world.wheelState(id + 1), RangeError);
    assert.throws(() => world.setWheelRoad(id + 1), RangeError);
    assert.throws(() => world.setWheelRoad(id, [0, 0, 0], [0, 0, 0]), RangeError);
    assert.throws(() => world.setWheelRoad(id, [0, 0, NaN]), RangeError);
    assert.throws(() => world.setWheelRoad(id, undefined, undefined, -0.1), RangeError);
    const loaded = world.wheelState(id);
    near(loaded.depth, 0.02);
    near(loaded.force[2], 3477); // HMMWV vertical curve at 20 mm compression.
    world.setWheelRoad(id, [0, 0, -0.1]);
    assert.equal(world.wheelState(id).depth, 0);
    assert.deepEqual(world.wheelState(id).force, [0, 0, 0]);
    // The inclined road's normal (3, 0, 4) is normalized for contact.
    world.setWheelRoad(id, [-0.27, 0, 0.09], [3, 0, 4]);
    const incline = world.wheelState(id);
    near(incline.force[0], 0.6 * 3477);
    near(incline.force[2], 0.8 * 3477);
    world.setWheelRoad(id);
    world.step(0.001);
    near(world.linearMomentum(spindle)[2], 0.001 * loaded.force[2]);

    world.setVelocity(spindle, [5, 0, 0]);
    world.setWheelRoad(id, [0, 0, 0.005], [0, 0, 1], 0.6);
    const sliding = world.wheelState(id);
    assert.ok(sliding.force[0] < 0 && sliding.force[2] > 0);
    assert.ok(sliding.moment[1] > 0);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    assert.deepEqual(copy.wheelState(id), sliding);
    for (const scene of [world, copy]) scene.step(0.001);
    assert.deepEqual(copy.checkpoint(), world.checkpoint());
    assert.ok(world.state(spindle).velocity[0] < 5);

    // A negative offset along local Y becomes positive world X after the yaw.
    const bare = await createSystem(module);
    bare.setSpringDamper();
    bare.setJointSolver("psor");
    const hub = bare.addBody({ position: [1, 2, 3] });
    bare.setOrientation(hub, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    const rim = bare.addWheel(hub, wheel, undefined, -0.25);
    assert.throws(() => bare.setWheelRoad(rim), RangeError);
    near(bare.massProperties().mass, 1 + 18.8);
    bare.setVelocity(hub, [1, 2, 3]);
    bare.setAngularVelocity(hub, [-4, 0, 2]);
    const state = bare.wheelState(rim);
    [1.25, 2, 3].forEach((x, i) => near(state.position[i], x));
    [1, 2.5, 3].forEach((v, i) => near(state.velocity[i], v));
    assert.deepEqual(state.orientation, bare.state(hub).orientation);
    assert.deepEqual(state.angularVelocity, [-4, 0, 2]);
    near(state.omega, 4);
    near(state.depth, 0);
    assert.deepEqual(state.force, [0, 0, 0]);
    assert.deepEqual(state.moment, [0, 0, 0]);

    // A yawed patch covers both spindles. Only one wheel overrides its road.
    const terrain = await createSystem(module);
    terrain.setSpringDamper();
    terrain.setJointSolver("psor");
    const [left, right] = [1, -1].map(y =>
        terrain.addWheel(terrain.addBody({ position: [0, y, 0.45] }), wheel, tire));
    terrain.resetWheelTerrain(-0.2, 0.3);
    assert.deepEqual(terrain.wheelTerrain(0, 0), { height: -0.2, friction: 0.3, normal: [0, 0, 1] });
    near(terrain.wheelState(left).depth, 0);
    terrain.addWheelPlane([0, 0, -0.1], [0, 0, 1]);
    terrain.addWheelPatch([0, 0, 0.005], 4, 1, 0.7, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    near(terrain.wheelTerrain(0, -1).friction, 0.7);
    near(terrain.wheelTerrain(1, 0).height, -0.1);
    near(terrain.wheelState(left).force[2], 4798);
    terrain.setWheelRoad(left, [0, 0, -1]);
    near(terrain.wheelState(left).depth, 0);
    near(terrain.wheelState(right).depth, 0.025);
    terrain.addWheelHeightfield([8, 1, 1], 2, 2, 0.55, 2, new Float64Array([0, 2, 0, 2]));
    const uphill = terrain.wheelTerrain(8, 1);
    near(uphill.height, 2);
    near(uphill.normal[0], -Math.SQRT1_2);
    near(uphill.friction, 0.55);
    const saved = terrain.checkpoint();
    assert.throws(() => terrain.useWheelTerrain(right + 1), RangeError);
    assert.throws(() => terrain.wheelTerrain(NaN, 0), RangeError);
    assert.throws(() => terrain.resetWheelTerrain(1, -1), RangeError);
    assert.throws(() => terrain.addWheelPlane([0, 0, 0], [0, 0, -1]), RangeError);
    assert.throws(() => terrain.addWheelPatch([0, 0, 0], 1, 1, 0.8, [0, 0, 0, 0]), RangeError);
    for (const heights of [null, [0, 1], [0, 1, 2, 3, 4], [0, 1, NaN, 2]]) {
        assert.throws(() => terrain.addWheelHeightfield([0, 0, 0], 1, 1, 0.5, 2, heights), RangeError);
    }
    assert.deepEqual(terrain.checkpoint(), saved);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(saved);
    assert.deepEqual(replay.wheelTerrain(8, 1), uphill);
    for (const scene of [terrain, replay]) {
        near(scene.wheelState(left).depth, 0);
        scene.useWheelTerrain(left);
        near(scene.wheelState(left).depth, 0.025);
        scene.step(0.001);
        scene.resetWheelTerrain();
        near(scene.wheelTerrain(8, 1).height, 0);
        near(scene.wheelTerrain(0, 1).friction, 0.8);
    }
    assert.deepEqual(replay.checkpoint(), terrain.checkpoint());
}

for (const tracked of [false, true]) {
    const spec = tracked
        ? await vehiclePartFile("M113", "brake", "M113_TrackBrakeSimple.json")
        : await vehiclePartFile("hmmwv", "brake", "HMMWV_BrakeSimple_Front.json");
    const maxTorque = tracked ? 10000 : 4000;
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const a = world.addBody({}), b = world.addBody({});
    const hub = world.addRevolute(a, b, [0, 0, 0], [0, 0, 1]);
    assert.equal(hub, 0);
    assert.throws(() => world.addSimpleBrake(hub, "{}"), RangeError);
    assert.throws(() => world.addSimpleBrake(hub + 1, spec), RangeError);
    assert.throws(() => world.addSimpleBrake(hub, spec, 1), RangeError);
    if (tracked) assert.throws(() => world.addSimpleBrake(hub, spec, true), RangeError);
    const brake = tracked ? world.addSimpleBrake(hub, spec) : world.addSimpleBrake(hub, spec, true);
    assert.equal(brake, 1);
    assert.throws(() => world.addSimpleBrake(brake, spec), RangeError);
    assert.throws(() => world.brakeState(hub), RangeError);
    assert.throws(() => world.setBraking(hub, 1), RangeError);
    for (const value of [-1, 1.1, NaN, Infinity]) {
        assert.throws(() => world.setBraking(brake, value), RangeError);
    }
    assert.deepEqual(world.brakeState(brake), { modulation: 0, capacity: 0, locked: false });
    world.setBraking(brake, 0.5);
    // Both bodies spin forward. Torque on B depends on the difference B - A.
    for (const speed of [30, 10, 20]) {
        world.setAngularVelocity(a, [0, 0, 20]);
        world.setAngularVelocity(b, [0, 0, speed]);
        world.step(0.0001);
        const torque = speed > 20 ? -maxTorque / 2 : maxTorque / 2;
        near(world.driveReaction(brake), torque);
        near(world.state(a).angularVelocity[2], 20 - torque * 0.0001);
        near(world.state(b).angularVelocity[2], speed + torque * 0.0001);
    }
    world.setBraking(brake, 0.99);
    assert.equal(world.brakeState(brake).locked, false);
    world.setBraking(brake, 1);
    const applied = { modulation: 1, capacity: maxTorque, locked: !tracked };
    assert.deepEqual(world.brakeState(brake), applied);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    assert.deepEqual(copy.brakeState(brake), applied);
    for (const scene of [world, copy]) {
        scene.step(0.0001);
        if (!tracked) near(scene.state(a).angularVelocity[2], scene.state(b).angularVelocity[2]);
        scene.setBraking(brake, 0);
        assert.equal(scene.brakeState(brake).locked, false);
    }
    assert.deepEqual(copy.checkpoint(), world.checkpoint());
    if (!tracked) {
        const wheel = copy.addBody({});
        const nextHub = copy.addRevolute(a, wheel, [0, 0, 0], [0, 0, 1]);
        assert.equal(nextHub, 2);
        const unlocked = copy.addSimpleBrake(nextHub, spec);
        copy.setBraking(unlocked, 1);
        assert.equal(copy.brakeState(unlocked).locked, false);
    }
}

for (const manual of [false, true]) {
    const engine = await vehiclePartFile("hmmwv", "powertrain", "HMMWV_EngineShafts.json");
    const transmission = manual
        ? await vehiclePartFile("sedan", "powertrain", "Sedan_ManualTransmissionShafts.json")
        : await vehiclePartFile("hmmwv", "powertrain", "HMMWV_AutomaticTransmissionShafts.json");
    const sim = await createShaftCoupledSystem(module);
    const chassis = sim.world.addBody({ fixed: true });
    const drive = sim.train.addShaft({ inertia: 1 });
    const before = sim.checkpoint();
    for (const args of [[chassis, drive, "{}", transmission], [chassis, drive, engine, "{}"],
                        [chassis, drive, engine, null], [chassis, drive + 1, engine, transmission],
                        [chassis + 1, drive, engine, transmission]]) {
        assert.throws(() => sim.addShaftPowertrain(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    const power = sim.addShaftPowertrain(chassis, drive, engine, transmission);
    assert.equal(new Set([drive, power.block, power.motor, power.input]).size, 4);
    const gear = sim.train.transmissionState(power.transmission);
    assert.equal(gear.automatic, !manual);
    const control = (...args) => sim.controlShaftPowertrain(power, ...args);
    const selected = () => sim.train.transmissionState(power.transmission);
    control(0.2, 2);
    assert.equal(selected().gear, 2);
    assert.equal(selected().automatic, false);
    const checkpoint = sim.checkpoint();
    for (const args of [[0.7, 9], [0.5, -2], [0.3, 1.5], [2, 1], [0.7, 1, -1]]) {
        assert.throws(() => control(...args), RangeError);
        assert.deepEqual(sim.checkpoint(), checkpoint);
    }
    if (manual) {
        assert.equal(power.converter, null);
        // A manual gearbox keeps its gear without a shift command.
        control(0.2, "auto");
        assert.equal(selected().gear, 2);
        assert.equal(selected().automatic, false);
        control(0.2, 0);
        sim.step(0.001);
        near(sim.train.reaction(power.clutch), 0);
        near(sim.train.state(power.input).speed, 0);
        control(0.5, 1);
    } else {
        assert.equal(power.clutch, null);
        assert.equal(sim.train.converterState(power.converter).torques.length, 3);
        // A torque converter ignores the clutch pedal.
        control(0.2, 2, 0.5);
        assert.deepEqual(sim.checkpoint(), checkpoint);
        control(0.2, "auto");
        assert.equal(selected().gear, 2);
        assert.equal(selected().automatic, true);
        control(0.2, -1);
        assert.equal(selected().gear, -1);
        control(0.5, "auto");
        assert.equal(selected().gear, 1);
    }
    near(selected().ratio, manual ? 0.265 : 0.2);
    near(sim.train.engineState(power.engine).throttle, 0.5);
    for (let i = 0; i < 5; i++) sim.step(0.001);
    near(sim.train.state(power.block).speed, 0);
    assert.ok(sim.train.state(power.motor).speed > 0);
    assert.ok(sim.train.state(power.input).speed > 0);
    assert.ok(sim.train.state(drive).speed > 0);
    assert.ok(Number.isFinite(sim.reaction(power.coupling)));
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const system of [sim, replay]) {
        system.controlShaftPowertrain(power, 0.3, manual ? 1 : "auto", manual ? 1 : 0);
        system.step(0.001);
        if (manual) near(system.train.reaction(power.clutch), 0);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

// Powertrain synchronization exchanges the last outputs, including after a shift.
{
    const engine = JSON.stringify({
        Name: "Map", Type: "Engine", Template: "EngineSimpleMap",
        "Maximal Engine Speed RPM": 3000, "Map Full Throttle": [[0, 120], [3000, 60]],
        "Map Zero Throttle": [[0, -20], [3000, -20]],
    });
    const transmission = JSON.stringify({
        Name: "Two gears", Type: "Transmission", Template: "AutomaticTransmissionSimpleMap",
        "Gear Box": {
            "Reverse Gear Ratio": -0.25, "Forward Gear Ratios": [0.5, 1],
            "Shift Points Map RPM": [[0, 1500], [500, 2500]],
        },
    });
    const power = await createPowertrain(module, engine, transmission);
    const speed = 1000 * Math.PI / 30;
    const first = power.synchronize(speed, 1);
    assert.equal(first.gear, 1);
    near(first.ratio, 0.5);
    near(first.motorSpeed, 2 * speed);
    near(first.motorTorque, 120);
    near(first.shaftTorque, 0);
    for (const args of [[NaN, 0], [0, Infinity], [0, -0.1], [0, 1.1], [0, 1, "drive"],
                        [Number.MAX_VALUE, 0, "reverse"]]) {
        assert.throws(() => power.synchronize(...args), RangeError);
    }
    const shifted = power.synchronize(speed, 0.5);
    assert.equal(shifted.gear, 2);
    near(shifted.ratio, 1);
    near(shifted.motorSpeed, speed);
    near(shifted.motorTorque, 30);
    near(shifted.shaftTorque, 120);
    const reverse = power.synchronize(-10, 0, "reverse");
    near(reverse.ratio, -0.25);
    near(reverse.motorSpeed, -40);
    near(reverse.shaftTorque, -120);
    const neutral = power.synchronize(10, 1, "neutral");
    near(neutral.ratio, 1e20);
    near(neutral.shaftTorque, 0);
    power.reset();
    assert.deepEqual(power.synchronize(speed, 1), first);

    const simple = JSON.stringify({
        Name: "Simple", Type: "Engine", Template: "EngineSimple",
        "Maximum Engine Torque": 100, "Maximum Engine Power": 1000, "Maximum Engine Speed": 300,
    });
    const cvt = JSON.stringify({
        Name: "CVT", Type: "Transmission", Template: "AutomaticTransmissionSimpleCVT",
        "Gear Box": {
            Efficiency: 0.9, "Minimum Gear Ratio": 0.25, "Maximum Gear Ratio": 0.75,
            "Driveshaft Speed Begin": 10, "Driveshaft Speed End": 100,
        },
    });
    const variable = await createPowertrain(module, simple, cvt);
    const start = variable.synchronize(5, 0.5);
    near(start.motorSpeed, 20);
    near(start.motorTorque, 50);
    near(start.shaftTorque, 0);
    const middle = variable.synchronize(-55, 1, "reverse");
    near(middle.ratio, 0.5);
    near(middle.motorSpeed, 110);
    near(middle.motorTorque, 50);
    near(middle.shaftTorque, -90);
    near(variable.synchronize(100, 0, "neutral").shaftTorque, 0);
    variable.reset();
    assert.deepEqual(variable.synchronize(5, 0.5), start);
    await assert.rejects(createPowertrain(module, "{}", transmission), RangeError);
    await assert.rejects(createPowertrain(module, engine, engine), RangeError);
    await assert.rejects(createPowertrain(module, simple, null), RangeError);
}

const train = await createShaftSystem(module);
train.addShaft({ inertia: 1, torque: 5 });
train.addShaft({ inertia: 1 });
train.addShaft({ inertia: 1, fixed: true });
const gear = train.addGear(0, 1, -2);
const clutch = train.addClutch(1, 2, 0.2, 0);
train.step(0.1);
near(train.state(0).speed, 0.1);
near(train.state(1).speed, -0.2);
near(train.reaction(clutch), 0);
train.setModulation(clutch, 1);
train.setTorque(0, 0);
train.step(0.1);
near(Math.abs(train.reaction(clutch)), 0.2);
assert.throws(() => train.setModulation(gear, 0), RangeError);
assert.throws(() => train.planetaryTorques(gear), RangeError);
assert.throws(() => train.freewheelState(clutch), RangeError);
assert.throws(() => train.motorState(gear), RangeError);
assert.throws(() => train.setMotorTarget(clutch, 1), RangeError);
assert.throws(() => train.torsionState(gear), RangeError);

{
    const shafts = await createShaftSystem(module);
    const a = shafts.addShaft({ inertia: 2, angle: 2, speed: 1 });
    const b = shafts.addShaft({ inertia: 2, angle: 0.5, speed: -1 });
    assert.throws(() => shafts.addTorsion(a, a, 1), RangeError);
    for (const args of [[-1], [NaN], [2, -1], [0, Infinity], [1, 2, NaN]]) {
        assert.throws(() => shafts.addTorsion(a, b, ...args), RangeError);
    }
    const spring = shafts.addTorsion(a, b, 8, 2, 0.5);
    assert.deepEqual(shafts.torsionState(spring), { twist: 1, rate: 2, torque: -12, energy: 4, lossPower: 8 });
    // Reduced inertia is one. Backward Euler gives rate = (2 - 8 dt)/(1 + 2 dt + 8 dt²).
    shafts.step(0.5);
    const state = shafts.torsionState(spring);
    near(state.rate, -0.5);
    near(state.twist, 0.75);
    near(state.torque, -5);
    near(state.energy, 2.25);
    near(state.lossPower, 0.5);
    near(shafts.reaction(spring), state.torque);
    near(shafts.state(a).speed, -0.25);
    near(shafts.state(b).speed, 0.25);
    const copy = await createShaftSystem(module);
    copy.restore(shafts.checkpoint());
    assert.deepEqual(copy.torsionState(spring), state);
    for (const system of [shafts, copy]) {
        const idle = system.addTorsion(a, b, 0);
        system.step(0.25);
        near(system.reaction(idle), 0);
        near(system.torsionState(idle).energy, 0);
    }
    assert.deepEqual(copy.checkpoint(), shafts.checkpoint());
}

for (const [mode, target, limit, effort] of [
    ["speed", 3, undefined, 8],
    ["position", 9, undefined, 96],
    ["speed", 3, 2, 2],
    ["position", -9, 2, -2],
    ["torque", 7, 2, 2],
    ["torque", -3, undefined, -3],
    ["speed", 1, 0, 0],
]) {
    const shafts = await createShaftSystem(module);
    const a = shafts.addShaft({ inertia: 1 });
    const b = shafts.addShaft({ inertia: 2 });
    assert.throws(() => shafts.addMotor(a, a, mode, target), RangeError);
    assert.throws(() => shafts.addMotor(a, b, "invalid", target), RangeError);
    assert.throws(() => shafts.addMotor(a, b, mode, NaN), RangeError);
    assert.throws(() => shafts.addMotor(a, b, mode, target, -1), RangeError);
    const id = shafts.addMotor(a, b, mode, target, limit);
    assert.deepEqual(shafts.motorState(id), { mode, target, maxTorque: limit ?? Infinity });
    assert.throws(() => shafts.setMotorTarget(id, Infinity), RangeError);
    shafts.step(0.25);
    near(shafts.reaction(id), effort);
    near(shafts.state(a).speed, effort / 4);
    near(shafts.state(b).speed, -effort / 8);
    if (mode === "position" && limit === undefined) near(shafts.state(a).angle - shafts.state(b).angle, 9);
    shafts.setMotorTarget(id, -target);
    const copy = await createShaftSystem(module);
    copy.restore(shafts.checkpoint());
    assert.deepEqual(copy.motorState(id), { mode, target: -target, maxTorque: limit ?? Infinity });
    for (const system of [shafts, copy]) system.step(0.25);
    assert.deepEqual(copy.checkpoint(), shafts.checkpoint());
    if (mode === "position" && limit === undefined) near(copy.state(a).angle - copy.state(b).angle, -9);
    if (mode === "speed" && limit === undefined) near(copy.state(a).speed - copy.state(b).speed, -3);
}

{
    const gearbox = await createShaftSystem(module);
    const input = gearbox.addShaft({ inertia: 1, speed: 12 });
    const output = gearbox.addShaft({ inertia: 1, speed: 6 });
    const block = gearbox.addShaft({ inertia: 1, fixed: true });
    const options = { forward: [0.5, 1], reverse: -0.5, downshift: 3, upshift: 10 };
    assert.throws(() => gearbox.addAutomatic(input, output, input, options), RangeError);
    for (const invalid of [{ forward: [] }, { forward: [0] }, { forward: [-1] }, { forward: [NaN] },
        { reverse: 0 }, { reverse: 1 }, { downshift: -1 }, { upshift: 3 }, { upshift: Infinity },
        { latency: -1 }, { latency: NaN }]) {
        assert.throws(() => gearbox.addAutomatic(input, output, block, { ...options, ...invalid }), RangeError);
    }
    const id = gearbox.addAutomatic(input, output, block, options);
    assert.equal(id, 0);
    for (const bad of [-2, 3, 1.5, 2 ** 32 + 1]) {
        assert.throws(() => gearbox.selectGear(id, bad), RangeError);
    }
    assert.throws(() => gearbox.selectGear(id, 1, 1), RangeError);
    assert.throws(() => gearbox.transmissionState(1), RangeError);
    assert.deepEqual(gearbox.transmissionState(id),
        { gear: 1, ratio: 0.5, automatic: true, elapsed: 0, outputTorque: 0 });
    // Checkpoint halfway through the default 0.5 s shift delay.
    gearbox.step(0.25);
    near(gearbox.transmissionState(id).elapsed, 0.25);
    const replay = await createShaftSystem(module);
    replay.restore(gearbox.checkpoint());
    for (const system of [gearbox, replay]) {
        system.step(0.25);
        assert.equal(system.transmissionState(id).gear, 1);
        system.step(0.25);
        const shifted = system.transmissionState(id);
        assert.equal(shifted.gear, 2);
        near(shifted.ratio, 1);
        near(shifted.outputTorque, 12);
        near(system.state(output).speed, 9);
    }
    assert.deepEqual(replay.checkpoint(), gearbox.checkpoint());
    replay.setTorque(input, -56);
    replay.step(0.25);
    near(replay.state(input).speed, 2);
    replay.setTorque(input, 0);
    replay.step(0.25);
    assert.equal(replay.transmissionState(id).gear, 1);
    near(replay.state(output).speed, 0.5 * replay.state(input).speed);
    gearbox.selectGear(id, 0);
    gearbox.setTorque(input, 4);
    gearbox.step(0.25);
    assert.equal(gearbox.transmissionState(id).automatic, false);
    near(gearbox.transmissionState(id).outputTorque, 0);
    near(gearbox.state(input).speed, 10);
    near(gearbox.state(output).speed, 9);
    gearbox.selectGear(id, -1);
    gearbox.step(0.25);
    near(gearbox.state(output).speed, -0.5 * gearbox.state(input).speed);
    gearbox.selectGear(id, 1, true);
    assert.equal(gearbox.transmissionState(id).automatic, true);
}

{
    const motor = await createShaftSystem(module);
    const crank = motor.addShaft({ inertia: 2, speed: 8 });
    const block = motor.addShaft({ inertia: 4, speed: 3 });
    const curve = [[-10, -4], [0, 20], [10, 40]];
    const losses = [[-10, 4], [10, -4]];
    assert.throws(() => motor.addEngine(crank, crank, curve), RangeError);
    assert.throws(() => motor.addEngine(crank, 2, curve), RangeError);
    assert.throws(() => motor.addEngine(crank, block, []), RangeError);
    for (const bad of [null, [[0]], [[0, 1], [0, 2]], [[2, 0], [1, 0]], [[NaN, 1]], [[1, Infinity]]]) {
        assert.throws(() => motor.addEngine(crank, block, bad), RangeError);
        assert.throws(() => motor.addEngine(crank, block, curve, bad), RangeError);
    }
    for (const bad of [-0.1, 1.1, NaN]) {
        assert.throws(() => motor.addEngine(crank, block, curve, losses, bad), RangeError);
    }
    const id = motor.addEngine(crank, block, curve, losses, 0.5);
    assert.equal(id, 0);
    assert.throws(() => motor.engineState(1), RangeError);
    assert.throws(() => motor.setThrottle(1, 0), RangeError);
    assert.throws(() => motor.setThrottle(id, -1), RangeError);
    assert.deepEqual(motor.engineState(id),
        { speed: 5, drive: 15, loss: -2, torque: 13, backward: false, throttle: 0.5 });
    motor.step(0.1);
    near(motor.state(crank).speed, 8.65);
    near(motor.state(block).speed, 2.675);
    motor.setThrottle(id, 0);
    near(motor.engineState(id).torque, -0.4 * (8.65 - 2.675));
    const restored = await createShaftSystem(module);
    restored.restore(motor.checkpoint());
    assert.deepEqual(restored.engineState(id), motor.engineState(id));
    for (const engine of [motor, restored]) {
        engine.setThrottle(id, 1);
        engine.step(0.02);
    }
    assert.deepEqual(restored.checkpoint(), motor.checkpoint());
    const backwards = restored.addEngine(block, crank, [[-10, -10], [0, 0]]);
    const state = restored.engineState(backwards);
    assert.equal(state.backward, true);
    assert.equal(state.throttle, 1);
    near(state.loss, 0);
    near(state.torque, state.speed);
}

{
    const transmission = await createShaftSystem(module);
    const a = transmission.addShaft({ inertia: 1, speed: 10 });
    const b = transmission.addShaft({ inertia: 2, speed: 5 });
    const c = transmission.addShaft({ inertia: 1, fixed: true });
    const capacity = [[0, 4], [1, 6]];
    const ratio = [[0, 2], [0.75, 1.25], [1, 1]];
    const add = (k, t) => transmission.addTorqueConverter(a, b, c, k, t);
    for (const invalid of [[], [[0]], [[0, 1], [0, 2]], [[1, 1], [0, 1]],
        [[-1, 2]], [[1.1, 2]], [[NaN, 1]], [[0, -1]], [[0, Infinity]]]) {
        assert.throws(() => add(invalid, ratio), RangeError);
        assert.throws(() => add(capacity, invalid), RangeError);
    }
    assert.throws(() => add([[0, 0]], ratio), RangeError);
    assert.throws(() => transmission.addTorqueConverter(a, b, b, capacity, ratio), RangeError);
    assert.throws(() => transmission.addTorqueConverter(a, b, 3, capacity, ratio), RangeError);
    const open = transmission.addClutch(a, b, 1, 0);
    const id = add(capacity, ratio);
    assert.equal(open, 0);
    assert.equal(id, 0);
    assert.throws(() => transmission.converterState(1), RangeError);
    assert.deepEqual(transmission.converterState(id),
        { speedRatio: 0.5, torques: [-4, 6, -2], reverseFlow: false, wrongDirection: false });
    transmission.step(0.1);
    near(transmission.state(a).speed, 9.6);
    near(transmission.state(b).speed, 5.3);
    near(transmission.converterState(id).speedRatio, 5.3 / 9.6);
    const copy = await createShaftSystem(module);
    copy.restore(transmission.checkpoint());
    assert.deepEqual(copy.converterState(id), transmission.converterState(id));
    for (const system of [transmission, copy]) system.step(0.1);
    assert.deepEqual(copy.checkpoint(), transmission.checkpoint());
    assert.equal(copy.addTorqueConverter(a, b, c, [[0, 1]], [[0, 0]]), 1);
}

for (const speed of [10, -10]) {
    const transmission = await createShaftSystem(module);
    const a = transmission.addShaft({ inertia: 1, speed });
    const b = transmission.addShaft({ inertia: 1, speed: 15 });
    const c = transmission.addShaft({ inertia: 1, fixed: true });
    const id = transmission.addTorqueConverter(a, b, c, [[0, 4], [1, 6]], [[0, 2]]);
    const state = transmission.converterState(id);
    near(state.speedRatio, 15 / speed);
    assert.equal(state.reverseFlow, speed > 0);
    assert.equal(state.wrongDirection, speed < 0);
    assert.deepEqual(state.torques, speed > 0 ? [4, -4, 0] : [0, 0, 0]);
}

{
    const wheel = await createShaftSystem(module);
    const a = wheel.addShaft({ inertia: 1, torque: -4 });
    const b = wheel.addShaft({ inertia: 1, fixed: true });
    for (const bad of [null, [], { forward: 1 }, { pitch: -0.1 }, { pitch: Infinity }, { phase: NaN },
        { teeth: 0 }, { teeth: 1.5 }, { teeth: 2 ** 53 }, { teeth: 4, pitch: 0 }]) {
        assert.throws(() => wheel.addFreewheel(a, b, bad), RangeError);
    }
    assert.throws(() => wheel.addFreewheel(a, a), RangeError);
    const jam = wheel.addFreewheel(a, b, { pitch: 0 });
    wheel.step(0.1);
    near(wheel.state(a).speed, 0);
    near(wheel.reaction(jam), 4);
    wheel.setTorque(a, 4);
    wheel.step(0.1);
    near(wheel.state(a).speed, 0.4);
    near(wheel.reaction(jam), 0);
    near(wheel.freewheelState(jam).gap, 0);
}

{
    // Without options ChShaftsFreewheel is a ratchet of 24 teeth (ChShaftsFreewheel.cpp:46-47, jamming_mode false).
    const states = [];
    for (const options of [undefined, { teeth: 24 }, { pitch: 0 }]) {
        const wheel = await createShaftSystem(module);
        const a = wheel.addShaft({ inertia: 1, speed: 6 });
        const b = wheel.addShaft({ inertia: 1, fixed: true });
        const link = options === undefined ? wheel.addFreewheel(a, b) : wheel.addFreewheel(a, b, options);
        wheel.step(0.1);
        wheel.setTorque(a, -70);
        wheel.step(0.1);
        states.push([wheel.state(a).speed, wheel.freewheelState(link).gap]);
    }
    assert.deepEqual(states[0], states[1]);
    assert.notDeepEqual(states[1], states[2]);
}

for (const sign of [1, -1]) {
    const wheel = await createShaftSystem(module);
    const a = wheel.addShaft({ inertia: 1, speed: 6 * sign });
    const b = wheel.addShaft({ inertia: 1, fixed: true });
    const pitch = Math.PI / 8, phase = 0.05 * sign;
    const spacing = sign > 0 ? { teeth: 16 } : { pitch };
    const link = wheel.addFreewheel(a, b, { forward: sign > 0, ...spacing, phase });
    wheel.step(0.1);
    wheel.setTorque(a, -70 * sign);
    wheel.step(0.1);
    // The shaft has reversed from 0.6 to 0.5 rad in the free direction.
    // Save while there is still backlash to the last tooth.
    const tooth = phase + sign * pitch;
    const state = wheel.freewheelState(link);
    near(state.record, sign * 0.6);
    near(state.gap, sign * 0.5 - tooth);
    const copy = await createShaftSystem(module);
    copy.restore(wheel.checkpoint());
    assert.deepEqual(copy.freewheelState(link), state);
    for (const system of [wheel, copy]) {
        system.step(0.1);
        near(system.state(a).angle, tooth);
        near(system.freewheelState(link).gap, 0);
        assert.ok(system.reaction(link) * sign > 0);
        system.step(0.1);
        near(system.state(a).speed, 0);
        near(system.freewheelState(link).record, sign * 0.6);
    }
    assert.deepEqual(copy.checkpoint(), wheel.checkpoint());
}

for (const ratios of [-2, new Float64Array([3, -2, -1])]) {
    const gearbox = await createShaftSystem(module);
    const a = gearbox.addShaft({ inertia: 1, torque: 14 });
    const b = gearbox.addShaft({ inertia: 1 });
    const c = gearbox.addShaft({ inertia: 1 });
    for (const ids of [[a, a, c], [a, b, a], [a, b, b], [a, b, 3], [a, b, -1], [a, b, 2.5]]) {
        assert.throws(() => gearbox.addPlanetary(...ids, ratios), RangeError);
    }
    for (const invalid of [NaN, Infinity, [1, 2], [1, NaN, 3], [0, 0, 0], [0, 1, 0]]) {
        assert.throws(() => gearbox.addPlanetary(a, b, c, invalid), RangeError);
    }
    const link = gearbox.addPlanetary(a, b, c, ratios);
    assert.equal(link, 0);
    assert.throws(() => gearbox.planetaryTorques(link), RangeError);
    assert.throws(() => gearbox.planetaryTorques(link + 1), RangeError);
    gearbox.step(0.1);
    // Project the 14 N m input onto the plane 3a - 2b - c = 0 with unit inertias.
    const torques = gearbox.planetaryTorques(link);
    [-9, 6, 3].forEach((t, i) => near(torques[i], t));
    [0.5, 0.6, 0.3].forEach((speed, i) => near(gearbox.state(i).speed, speed));
    const replay = await createShaftSystem(module);
    replay.restore(gearbox.checkpoint());
    assert.deepEqual(replay.planetaryTorques(link), torques);
    for (const system of [gearbox, replay]) {
        system.setTorque(a, 0);
        system.setTorque(c, -7);
        system.step(0.05);
    }
    assert.deepEqual(replay.checkpoint(), gearbox.checkpoint());
    // A zero ordinary ratio still couples A and C. B's weight is zero.
    assert.equal(replay.addPlanetary(a, b, c, 0), 1);
}

const dae = `<COLLADA><asset><unit meter="0.1"/></asset><library_geometries>
<geometry id="tri"><mesh>
<source id="src"><float_array id="arr" count="9">0 0 0 10 0 0 0 0 -10</float_array>
<technique_common><accessor source="#arr" count="3" stride="3"/></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#src"/></vertices>
<triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
</mesh></geometry></library_geometries></COLLADA>`;
const colladaTriangle = await parseCollada(module, dae);
near(colladaTriangle.area, 0.5);
near(colladaTriangle.positions[7], 1);
await assert.rejects(parseCollada(module, dae.replace("0 1 2", "0 1 3")), RangeError);
await assert.rejects(parseCollada(module, "<!DOCTYPE COLLADA>" + dae), RangeError);
await assert.rejects(parseCollada(module, new Uint8Array([255])), RangeError);
const stlTriangle = await parseStl(module, `solid tri
facet normal 0 0 1
outer loop
vertex 0 0 0
vertex 1 0 0
vertex 0 1 0
endloop
endfacet
endsolid tri`);
await assert.rejects(parseStl(module, new Uint8Array(83)), RangeError);
const triangle = await parseObj(module, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3");
near(triangle.area, 0.5);
assert.deepEqual(Array.from(triangle.indices), [0, 1, 2]);
assert.equal(triangle.closed, false);
assert.deepEqual(stlTriangle, triangle);
await assert.rejects(parseObj(module, "f 1 2 3"), RangeError);
const path = await parsePath(module, "2 3\n0 0 0\n2 0 0");
near(path.sample(0.25).position[0], 0.5);
near(path.closestPoint([1, 1, 0]).position[0], 1);

const road = await createVehicle(module, { speed: 6 });
road.addPatch([0, 1, 0], 10, 1, 0.4);
near(road.road(0, 1).friction, 0.4);
assert.deepEqual(road.state().friction, [0.4, 0.8, 0.4, 0.8]);
assert.throws(() => road.step(0.01), RangeError);
road.playback("0 0 0.1 0\n1 0 0.2 0");
road.step(0.01);
near(road.state().inputs.throttle, 0.1);
road.follow("2 3\n0 0 0\n150 0 0", { targetSpeed: 8 });
for (let j = 0; j < 500; j++) road.step(0.01);
assert.ok(road.state().speed > 7.5 && road.state().position[0] > 35);
road.setTargetSpeed(3);
road.step(0.01, { brake: 1 });
near(road.state().inputs.brake, 1);
const previous = road.state();
assert.throws(() => road.step(0.01, { throttle: 2 }), RangeError);
assert.deepEqual(road.state(), previous);

const scene = await createSystem(module);
scene.setSpringDamper();
scene.setJointSolver("psor");
const mount = scene.addBody({ radius: 0.5 });
const target = scene.addBody({ position: [5, 0, 0], box: [2, 2, 2] });
scene.setAngularVelocity(mount, [0, 0, Math.PI * 2]);
near(scene.rpm(mount)[2], 60);
const scan = scene.scan({ width: 3, fov: Math.PI / 2, mount });
assert.equal(scan.hit(0), null);
near(scan.hit(1).range, 4);
assert.equal(scan.hit(1).body, target);
assert.deepEqual(scan.hit(1).point, [4, 0, 0]);
assert.equal(scan.returnsPerBeam, 1);
assert.throws(() => scan.hit(1, 0, 1), RangeError);
assert.throws(() => scene.scan({ width: 2 ** 32 }), RangeError);
{
    // A narrow foreground slab intercepts the centre ray. The eight outer
    // samples hit the larger box behind it, producing the strongest echo.
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const foreground = world.addBody({ position: [2.5, 0, 0], box: [1, 0.02, 0.02] });
    const background = world.addBody({ position: [5, 0, 0], box: [2, 2, 2] });
    assert.deepEqual(world.scan({ beam: {} }).hit(0), world.scan().hit(0));
    const beam = { sampleRadius: 2, horizontal: 0.06, vertical: 0.06 };
    const mean = world.scan({ beam }).hit(0);
    assert.equal(mean.body, null);
    assert.ok(mean.range > 3.7 && mean.range < 3.9);
    assert.deepEqual(mean.point, [mean.range, 0, 0]);
    const capture = mode => world.scan({ width: 3, fov: Math.PI / 2,
        beam: { ...beam, shape: "elliptical", mode } });
    const dual = capture("dual");
    assert.equal(dual.returnsPerBeam, 2);
    assert.equal(dual.data.length, 36);
    assert.equal(dual.hit(0), null);
    assert.equal(dual.hit(2, 0, 1), null);
    assert.equal(dual.hit(1).body, background);
    assert.equal(dual.hit(1, 0, 1).body, foreground);
    near(dual.hit(1, 0, 1).range, 2);
    assert.deepEqual(dual.hit(1), capture("strongest").hit(1));
    near(dual.hit(1, 0, 1).range, capture("first").hit(1).range);
    const last = capture("last").hit(1);
    assert.ok(last.range > 4);
    assert.deepEqual(last.point, [last.range, 0, 0]);
    assert.throws(() => dual.hit(1, 0, 2), RangeError);
    // Misses are skipped but the source index counts every raw echo.
    const cloud = dual.pointCloud();
    assert.equal(cloud.count, 2);
    assert.ok(cloud.data instanceof Float64Array);
    assert.equal(cloud.data.length, 10);
    for (const echo of [0, 1]) {
        const hit = dual.hit(1, 0, echo);
        assert.deepEqual(cloud.point(echo), { source: 2 + echo, column: 1, row: 0,
            echo, position: hit.point, intensity: hit.intensity });
    }
    assert.equal(cloud.toCsv(), [0, 1].map(i => {
        const hit = dual.hit(1, 0, i);
        return [...hit.point, hit.intensity].join(",") + "\n";
    }).join(""));
    assert.throws(() => cloud.point(2), RangeError);
    const strongest = dual.pointCloud({ threshold: dual.hit(1).intensity });
    assert.equal(strongest.count, 1);
    assert.deepEqual(strongest.point(0), cloud.point(0));
    const threshold = dual.hit(1).intensity;
    const clipped = dual.clip({ threshold, defaultRange: 10 });
    assert.deepEqual([clipped.width, clipped.height, clipped.returnsPerBeam], [3, 1, 2]);
    assert.deepEqual(clipped.hit(1), dual.hit(1));
    assert.deepEqual(clipped.hit(1, 0, 1), { range: 10, intensity: 0, body: null, point: [10, 0, 0] });
    near(clipped.hit(0).point[0], 10 * Math.SQRT1_2);
    near(clipped.hit(0).point[1], -10 * Math.SQRT1_2);
    assert.deepEqual(clipped.pointCloud().data, strongest.data);
    assert.equal(clipped.clip({ threshold }).hit(1, 0, 1), null);
    assert.deepEqual(dual.clip().data, dual.data);
    assert.equal(dual.hit(1, 0, 1).body, foreground);
    for (const bad of [null, { threshold: NaN }, { threshold: -1 },
        { defaultRange: -1 }, { defaultRange: Infinity }]) {
        assert.throws(() => dual.clip(bad), RangeError);
    }
    const empty = dual.pointCloud({ threshold: 2 });
    assert.equal(empty.count, 0);
    assert.equal(empty.toCsv(), "");
    assert.throws(() => empty.point(0), RangeError);

    // Two identical beams share the same noise stream as consecutive frames.
    const noise = { range: 0.02, horizontal: 0.001, vertical: 0.002, intensity: 0.01 };
    const single = world.scan();
    const first = single.pointCloud({ noise, seed: 123 });
    const second = single.pointCloud({ noise, seed: first.nextSeed });
    const both = world.scan({ height: 2 }).pointCloud({ noise, seed: 123 });
    assert.deepEqual(first.data, single.pointCloud({ noise, seed: 123 }).data);
    assert.notDeepEqual(first.data, second.data);
    assert.deepEqual(both.data.subarray(0, 5), first.data);
    assert.deepEqual(both.data.subarray(6), second.data.subarray(1));
    assert.equal(both.point(1).row, 1);
    assert.equal(both.nextSeed, second.nextSeed);
    assert.deepEqual(first.toCsv().trim().split(",").map(Number), Array.from(first.data.subarray(1)));
    for (const bad of [null, { threshold: -1 }, { threshold: Infinity }, { seed: 1.5 }, { seed: -1 },
        { seed: 2 ** 32 }, { noise: null }, { noise: { range: NaN } }, { noise: { horizontal: -1 } },
        { noise: { vertical: Infinity } }, { noise: { intensity: -0.1 } }]) {
        assert.throws(() => single.pointCloud(bad), RangeError);
    }
    for (const bad of [null, false, [], { sampleRadius: 0 }, { sampleRadius: 1.5 },
        { sampleRadius: 1024 }, { horizontal: -1 }, { vertical: Math.PI + 0.01 },
        { horizontal: NaN }, { shape: "round" }, { mode: "both" }]) {
        assert.throws(() => world.scan({ beam: bad }), RangeError);
    }
    assert.throws(() => world.scan({ width: 2 ** 21, beam: { mode: "dual" } }), RangeError);
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    assert.equal(world.scan().pointCloud().count, 0);
    assert.deepEqual(dual.pointCloud().data, cloud.data);
}
{
    // The lower left pixel looks along (1, 2/3, -2/3). Its distance to
    // the x = 4 face includes both lateral and vertical displacement.
    scene.addBody({ position: [4.5, 8 / 3, -8 / 3], box: [1, 1, 1] });
    const optics = { width: 3, height: 3, mount, maxDepth: 20 };
    const frame = scene.depthCamera(optics);
    assert.equal(frame.width, 3);
    assert.equal(frame.height, 3);
    assert.ok(frame.data instanceof Float64Array);
    assert.equal(frame.data.length, 9);
    near(frame.depth(0), 4 * Math.sqrt(17) / 3);
    near(frame.depth(1, 1), 4);
    near(frame.depth(0, 2), 20);
    assert.throws(() => frame.depth(3), RangeError);
    assert.throws(() => frame.depth(0, -1), RangeError);
    near(scene.depthCamera({ mount, maxDepth: 3 }).depth(0), 3);
    // A miss saturates at the 1000 m default of ChDepthCamera.
    near(scene.depthCamera({ position: [8, 0, 0], rotation: [1, 0, 0, 0] }).depth(0), 1000);
    near(scene.depthCamera({ mount, position: [1, 0, 0], lens: "fov" }).depth(0), 3);
    near(scene.depthCamera({ ...optics, lens: "fov" }).depth(0), 20);
    const radial = scene.depthCamera({ ...optics, lens: "radial", radial: [0.1, 0, 0] });
    assert.ok(radial.depth(0) > 4 && radial.depth(0) < frame.depth(0));
    near(scene.depthCamera({ position: [8, 0, 0], rotation: [0, 0, 0, 1] }).depth(0), 2);
    near(frame.data[0], 4 * Math.sqrt(17) / 3);
    const labels = [[1, 2], [3, 4], [65535, 0]];
    const mask = scene.segmentationCamera({ ...optics, labels });
    assert.deepEqual([mask.width, mask.height, mask.data.length], [3, 3, 18]);
    assert.deepEqual(mask.label(0), [65535, 0]);
    assert.deepEqual(mask.label(0, 2), [0, 0]);
    assert.deepEqual(mask.label(1, 1), labels[target]);
    assert.throws(() => mask.label(-1), RangeError);
    assert.throws(() => mask.label(0, 3), RangeError);
    const normals = scene.normalCamera(optics);
    const surfaces = scene.surfaceCamera({ ...optics, labels });
    assert.equal(normals.data.length, 27);
    assert.equal(surfaces.data.length, 54);
    near(normals.normal(0)[0], -1);
    assert.deepEqual(normals.normal(0, 2), [0, 0, 0]);
    for (let row = 0; row < frame.height; row++) {
        for (let col = 0; col < frame.width; col++) {
            near(surfaces.depth(col, row), frame.depth(col, row));
            assert.deepEqual(surfaces.normal(col, row), normals.normal(col, row));
            assert.deepEqual(surfaces.label(col, row), mask.label(col, row));
        }
    }
    assert.throws(() => scene.surfaceCamera(optics), RangeError);
    assert.throws(() => surfaces.normal(1, 3), RangeError);
    assert.throws(() => normals.normal(-1), RangeError);
    // One RGB triple per body, including the ignored camera mount.
    const colors = [[255, 0, 0], new Uint8Array([250, 128, 1]), [10, 90, 150]];
    const background = new Uint8ClampedArray([9, 8, 7]);
    const lit = { ...optics, colors, background, direction: new Float64Array([-2, 0, 0]) };
    const rgba = scene.colorCamera(lit);
    assert.ok(rgba instanceof Uint8Array);
    assert.equal(rgba.length, 36);
    for (let i = 0; i < 9; ++i) {
        const [category] = mask.label(i % 3, Math.floor(i / 3));
        const rgb = category === 65535 ? colors[2] : category === 3 ? colors[target] : background;
        assert.deepEqual([...rgba.subarray(4 * i, 4 * i + 4)], [...rgb, 255]);
    }
    assert.deepEqual([...scene.colorCamera({ ...lit, lens: "fov" }).subarray(0, 4)], [...background, 255]);
    const curved = scene.colorCamera({ ...lit, lens: "radial", radial: [0.1, 0, 0] });
    assert.deepEqual([...curved.subarray(0, 4)], [...colors[2], 255]);
    assert.deepEqual([...scene.colorCamera({ mount, colors, maxDepth: 3 })], [0, 0, 0, 255]);
    assert.deepEqual([...scene.colorCamera({ mount, colors })], [50, 26, 0, 255]);
    assert.deepEqual([...scene.colorCamera({ mount, colors, direction: [-3, 0, 4] })], [170, 87, 1, 255]);
    assert.deepEqual([...scene.colorCamera({ colors, position: [8, 0, 0], rotation: [0, 0, 0, 1],
        direction: [1, 0, 0], ambient: 0 })], [...colors[target], 255]);
    for (const bad of [{ colors: undefined }, { colors: [] }, { colors: colors.slice(1) },
        { background: [0, 1] }, { background: [0, 0, 256] }, { ambient: -1 }, { ambient: 1.1 },
        { ambient: NaN }, { direction: [0, 0, 0] }, { direction: [0, Infinity, 0] }, { direction: [1] }]) {
        assert.throws(() => scene.colorCamera({ ...lit, ...bad }), RangeError);
    }
    for (const bad of [null, [0, 0], [0, -1, 0], [256, 0, 0], [0, 1.5, 0], [0, 0, NaN]]) {
        assert.throws(() => scene.colorCamera({ ...lit, colors: [bad, colors[1], colors[2]] }), RangeError);
    }
    assert.deepEqual([...rgba.subarray(0, 4)], [10, 90, 150, 255]);
    for (const invalid of [undefined, [], labels.slice(1)]) {
        assert.throws(() => scene.segmentationCamera({ labels: invalid }), RangeError);
    }
    for (const pair of [[0], [0, -1], [65536, 0], [0.1, 0]]) {
        assert.throws(() => scene.segmentationCamera({ labels: [pair, labels[1], labels[2]] }), RangeError);
    }
    scene.addBody({ position: [2, 0, 0], radius: 0.25 });
    labels.push([3, 5]);
    assert.throws(() => scene.colorCamera(lit), RangeError);
    colors.push([130, 90, 50]);
    assert.deepEqual([...scene.colorCamera({ mount, colors, ambient: 1 })], [130, 90, 50, 255]);
    assert.deepEqual(scene.segmentationCamera({ labels, mount }).label(0), [3, 5]);
    near(scene.depthCamera({ mount }).depth(0), 1.75);
    const sphere = scene.surfaceCamera({ mount, labels, position: [0, 0.15, 0] });
    [1.8, -0.8, 0.6, 0, 3, 5].forEach((value, i) => near(sphere.data[i], value));
    assert.deepEqual(mask.label(1, 1), [3, 4]);
    for (const invalid of [{ width: 2 ** 32 }, { height: 1.5 }, { fov: NaN }, { near: -1 },
        { maxDepth: 0 }, { lens: "unknown" }, { radial: [0, 0] }, { position: [Infinity, 0, 0] },
        { rotation: [0, 0, 0, 0] }, { mount: -1 }]) {
        assert.throws(() => scene.depthCamera(invalid), RangeError);
        assert.throws(() => scene.colorCamera({ colors, ...invalid }), RangeError);
    }
}
{
    const sim = await createShaftCoupledSystem(module);
    for (const world of [sim.world, await createCoupledSystem(module, params)]) {
        assert.deepEqual([...world.colorCamera({ colors: [] })], [0, 0, 0, 255]);
        world.addBody({ position: [2, 0, 0], cylinder: [0.25, 1] });
        const rgba = world.colorCamera({ colors: [[4, 5, 6]], direction: [-1, 0, 0] });
        assert.deepEqual([...rgba], [4, 5, 6, 255]);
    }
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const support = world.addBody({ radius: 0.5 });
    const wall = world.addBody({ position: [5, 0, 0], box: [2, 16, 16], fixed: true });
    world.setVelocity(support, [1, 0, 0]);
    world.setAngularVelocity(support, [0, 0, 2]);
    const offset = { mount: support, position: [1, 0, 0] };
    const radar = world.radar({ ...offset, width: 3, height: 3, fov: Math.PI / 2,
        verticalFov: Math.PI / 2, backscatter: new Float64Array([0, 2]) });
    assert.deepEqual([radar.width, radar.height, radar.data.length], [3, 3, 81]);
    const center = radar.hit(1, 1);
    assert.equal(center.body, wall);
    near(center.range, 3);
    near(center.rcs, 2);
    near(center.radialSpeed, -1);
    [-1, -2, 0].forEach((v, i) => near(center.velocity[i], v));
    const corner = radar.hit(2);
    near(corner.azimuth, Math.PI / 6);
    near(corner.elevation, -Math.PI / 6);
    near(corner.range, 4);
    near(corner.rcs, 1.5);
    near(corner.radialSpeed, -0.75 - Math.sqrt(3) / 2);
    assert.equal(world.radar({ ...offset, far: 3 }).hit(0), null);
    near(world.radar({ mount: support }).hit(0).range, 4);
    const receding = world.radar({ position: [1, 0, 0], velocity: [-2, 0, 0] }).hit(0);
    near(receding.radialSpeed, 2);
    near(receding.rcs, 1);
    assert.throws(() => radar.hit(3), RangeError);
    // The original frame remains usable after other scans reuse the Wasm buffer.
    // ChFilterRadarProcess works in single precision, so values match to f32.
    const near32 = (x, expected) => assert.ok(Math.abs(x - expected) <= 4e-7 * Math.max(1, Math.abs(expected)),
        x + " != " + expected);
    const cloud = radar.process({ epsilon: 3 });
    assert.equal(cloud.invalid, 0);
    assert.deepEqual(cloud.points.map(p => p.ray).sort(), [0, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert.equal(cloud.points[0].ray, 0);
    assert.equal(cloud.clusters.length, 1);
    const cluster = cloud.clusters[0];
    assert.equal(cluster.count, 9);
    [3, 0, 0].forEach((v, i) => near32(cluster.centroid[i], v));
    [-1, -2, 0].forEach((v, i) => near32(cluster.velocity[i], v));
    near32(cluster.amplitude, 8 + 4 * Math.sqrt(3));
    const third = cloud.points.find(p => p.ray === 2);
    [3, Math.sqrt(3), -2].forEach((v, i) => near32(third.position[i], v));
    // A return without a neighbor is not a core point and leaves the output.
    const line = { ...offset, width: 3, fov: Math.PI / 2 };
    const clipped = world.radar({ ...line, far: 3.1 }).process();
    assert.deepEqual([clipped.points.length, clipped.invalid], [0, 1]);
    // Two identical rows create three separated pairs, each listed seed first.
    const pairs = world.radar({ ...line, height: 2 }).process();
    assert.deepEqual(pairs.points.map(p => p.cluster), [1, 1, 2, 2, 3, 3]);
    assert.deepEqual(pairs.points.map(p => p.ray), [0, 3, 1, 4, 2, 5]);
    assert.deepEqual(pairs.clusters.map(c => c.count), [2, 2, 2]);
    // Only the middle ray has two other neighbors within 1.8 metres.
    const sparse = world.radar(line).process({ epsilon: 1.8, minNeighbors: 2 });
    assert.equal(sparse.invalid, 2);
    assert.deepEqual(sparse.points.map(p => [p.ray, p.cluster]), [[1, 1]]);
    assert.deepEqual(world.radar({ ...line, backscatter: [1, 0] }).process(),
        { invalid: 0, points: [], clusters: [] });
    assert.deepEqual(radar.process({ epsilon: 3 }), cloud);
    for (const invalid of [{ epsilon: 0 }, { epsilon: Infinity }, { minNeighbors: 0 },
        { minNeighbors: 1.5 }, { minNeighbors: 2 ** 21 + 1 }]) {
        assert.throws(() => radar.process(invalid), RangeError);
    }
    for (const invalid of [{ ...offset, velocity: [0, 0, 0] }, { velocity: [1, NaN, 0] },
        { backscatter: [1] }, { backscatter: [0, -1] }, { backscatter: [0, Infinity] },
        { height: 0 }, { verticalFov: 4 }, { near: 5, far: 5 }]) {
        assert.throws(() => world.radar(invalid), RangeError);
    }
}
{
    // A 10 Hz gyroscope with a 0.05 s lag on a body spinning at 2 rad/s about Z.
    const dynamics = await createDynamicsManager(module);
    const id = dynamics.addSensor({ kind: "gyroscope", rate: 10, lag: 0.05 });
    const body = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0],
        angularVelocity: [0, 0, 2], acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
    dynamics.update(0.01, [0, 0, -9.81], [body]);
    assert.equal(dynamics.buffer(id, 0.01).values, null);
    const reading = dynamics.buffer(id, 0.07);
    assert.equal(reading.launched, 1);
    near(reading.values[2], 2);
    assert.throws(() => dynamics.update(0.1, [0, 0, 0], []), RangeError);
    assert.throws(() => dynamics.addSensor({ kind: "compass", rate: 10 }), RangeError);
}
{
    const config = { young: 1000, poisson: 0.25, elasticYield: 0.01 };
    const point = await createVonMises(module, config);
    const zero = point.state();
    near(zero.yieldStress, 8); // 2 G times the engineering yield limit.
    assert.equal(zero.tangent.length, 36);
    near(zero.tangent[0], 1200);
    near(zero.tangent[1], 400);
    near(zero.tangent[3 * 6 + 3], 400);
    const hydro = point.trial([0.1, 0.1, 0.1, 0, 0, 0]);
    near(hydro.equivalentStress, 0);
    near(hydro.stress[0], 200);
    near(hydro.dissipated, 0);
    const shear = point.trial([0, 0, 0, 0.005, 0, 0]);
    near(shear.stress[3], 2);
    near(shear.equivalentStress, 2 * Math.sqrt(3));
    near(shear.elasticEnergy, 0.005);

    // Check a column of the plastic tangent without committing either probe.
    const strain = new Float64Array([0.02, 0, 0, 0, 0, 0]);
    const trial = point.trial(strain);
    const h = 1e-7;
    const plus = point.trial([0.02, 0, 0, 0, h, 0]);
    const minus = point.trial([0.02, 0, 0, 0, -h, 0]);
    const slope = (plus.stress[4] - minus.stress[4]) / (2 * h);
    assert.ok(Math.abs(slope - trial.tangent[4 * 6 + 4]) < 1e-6);
    assert.deepEqual(point.state(), zero);
    assert.deepEqual(point.update(strain), trial);
    assert.deepEqual(point.state(), trial);
    near(trial.equivalentStress, 8);
    near(trial.plastic[0], 0.02 / 3);
    near(trial.plastic[1], -0.01 / 3);
    near(trial.elastic[0] + trial.plastic[0], strain[0]);
    near(trial.elasticEnergy, 0.16);
    near(trial.dissipated, 8 * 0.02 / 3);
    for (const invalid of [[], [0, 0, 0, NaN, 0, 0], [1e308, 0, 0, 0, 0, 0]]) {
        assert.throws(() => point.update(invalid), RangeError);
    }
    assert.deepEqual(point.state(), trial);
    const unloaded = point.update(trial.plastic);
    near(unloaded.equivalentStress, 0);
    near(unloaded.elasticEnergy, 0);
    near(unloaded.dissipated, trial.dissipated);
    assert.deepEqual(unloaded.plastic, trial.plastic);
    point.reset();
    assert.deepEqual(point.state(), zero);
    for (const bad of [{ young: 0 }, { poisson: -1 }, { poisson: 0.5 }, { elasticYield: 0 }, { elasticYield: Infinity }]) {
        await assert.rejects(createVonMises(module, { ...config, ...bad }), RangeError);
    }
}

{
    const elastic = { young: 1000, poisson: 0.25 };
    const cone = { intercept: 4, alpha: 0.1 };
    const make = options => createDruckerPrager(module, { ...elastic, ...options });
    const point = await make(cone);
    const initial = point.state();
    near(initial.yieldFunction, -4);
    // Compression increases shear strength. At mean stress -20 the
    // admissible radius is 4 - 3 * 0.1 * (-20) = 10 Pa.
    const confined = point.trial([-0.01, -0.01, -0.01, 0.02, 0, 0]);
    near(confined.meanStress, -20);
    near(confined.radius, 8);
    near(confined.yieldFunction, -2);
    near(confined.dissipated, 0);
    const apex = point.trial([0.01, 0.01, 0.01, 0, 0, 0]);
    near(apex.meanStress, cone.intercept / (3 * cone.alpha));
    near(apex.radius, 0);
    near(apex.yieldFunction, 0);
    const shear = new Float64Array([0, 0, 0, 0.02, 0, 0]);
    const trial = point.trial(shear);
    assert.deepEqual(point.state(), initial);
    assert.deepEqual(point.update(shear), trial);
    near(trial.radius, 4);
    near(trial.meanStress, 0);
    near(trial.yieldFunction, 0);
    near(trial.plastic[3], 0.01);
    near(trial.dissipated, 0.04);
    assert.equal(trial.tangent.length, 36);
    // Nonassociated flow has a nonsymmetric stress derivative.
    near(trial.tangent[3], 0);
    near(trial.tangent[18], -200);
    assert.throws(() => point.update([0, 0, 0, NaN, 0, 0]), RangeError);
    assert.deepEqual(point.state(), trial);
    point.reset();
    assert.deepEqual(point.state(), initial);

    // Check both Mohr-Coulomb fits against the equivalent explicit cone.
    const cohesion = 4, phi = Math.PI / 6;
    for (const inner of [true, false]) {
        const denominator = Math.sqrt(3) * (3 + (inner ? -1 : 1) * Math.sin(phi));
        const alpha = 2 * Math.sin(phi) / denominator;
        const intercept = 6 * cohesion * Math.cos(phi) / denominator;
        const direct = await make({ intercept, alpha, dilatancy: 0.05 });
        const fitted = await make({ cohesion, phi, dilatancy: 0.05, ...(inner ? {} : { inner }) });
        const response = fitted.update([0, 0, 0, 0.05, 0, 0]);
        const expected = direct.update(response.strain);
        near(response.meanStress, expected.meanStress);
        near(response.radius, expected.radius);
        near(response.yieldFunction, 0);
        assert.ok(response.meanStress < 0);
    }
    for (const bad of [
        {}, { intercept: 1 }, { alpha: 0.1 }, { intercept: 0, alpha: 0 }, { ...cone, intercept: -1 },
        { ...cone, dilatancy: -0.1 }, { ...cone, dilatancy: 0.11 }, { ...cone, young: 0 },
        { ...cone, poisson: 0.5 }, { ...cone, cohesion }, { ...cone, phi }, { ...cone, inner: true },
        { cohesion, phi, inner: 1 }, { cohesion, phi: -0.1 }, { cohesion, phi: Math.PI / 2 },
        { cohesion: -1, phi }, { cohesion, phi, dilatancy: 1 }, { cohesion: 0, phi: 0 },
    ]) await assert.rejects(make(bad), RangeError);
}

const soil = await createSoilNode(module);
const pressure = soil.step(0.01, { sinkage: 0.05, slipSpeed: 1, patchArea: 1, patchPerimeter: 4 });
assert.ok(pressure.pressure > 0 && pressure.plasticSinkage > 0 && pressure.shear > 0);
{
    // A single target exceeds the C++ filter's 10,000-hit sampling threshold.
    const scene = await createSystem(module);
    scene.setSpringDamper();
    scene.setJointSolver("psor");
    scene.addBody({ fixed: true, position: [10, 0, 0], box: [2, 100, 100] });
    const dense = scene.radar({ width: 512, height: 128, fov: 1, verticalFov: 0.25 });
    const cloud = dense.process({ epsilon: 0.1, minNeighbors: 8 });
    // The bin of 65536 hits keeps a shuffled tenth, which splits into groups.
    assert.equal(cloud.points.length + cloud.invalid, 6553);
    assert.ok(cloud.clusters.length > 1);
    assert.equal(cloud.clusters.reduce((n, c) => n + c.count, 0), cloud.points.length);
    cloud.clusters.forEach(c => assert.ok(Math.abs(c.centroid[0] - 9) < 1e-5));
}

const instrumented = await createVehicle(module, { yaw: Math.PI / 2, speed: 4 });
instrumented.addHeightfield([20, 20, 0], 2, 2, 0.55, 2, [0, 2, 0, 2]);
near(instrumented.road(20, 20).height, 1);
near(instrumented.road(20, 20).normal[0], -Math.SQRT1_2);
instrumented.addObstacle({ radius: 1, position: [0, 10, 0] });
near(instrumented.scan().hit(0).range, 9);
const vehicleRadar = instrumented.radar({ backscatter: [0.25] });
const echo = vehicleRadar.hit(0);
near(echo.range, 9);
near(echo.rcs, 0.25);
near(echo.velocity[0], -4);
near(echo.radialSpeed, -4);
assert.throws(() => instrumented.radar({ velocity: [0, 0, 0] }), RangeError);
assert.throws(() => instrumented.radar({ mount: 0 }), RangeError);
near(instrumented.depthCamera().depth(0), 9);
assert.throws(() => instrumented.depthCamera({ mount: 0 }), RangeError);
instrumented.step(0.1, {});
// A single return has no neighbor, so the filter reports it as invalid.
const savedEcho = vehicleRadar.process();
assert.deepEqual([savedEcho.invalid, savedEcho.points.length], [1, 0]);
const travel = instrumented.state().position[1];
assert.ok(travel > 0.3);
near(instrumented.scan().hit(0).range, 9 - travel);
const vehicleBeam = instrumented.scan({ beam: { sampleRadius: 2, mode: "first" } });
near(vehicleBeam.hit(0).range, 9 - travel);
near(vehicleBeam.pointCloud().point(0).position[0], 9 - travel);
near(vehicleBeam.clip({ threshold: 2, defaultRange: 15 }).hit(0).range, 15);
near(instrumented.depthCamera({ position: [1, 0, 0] }).depth(0), 8 - travel);
assert.deepEqual(instrumented.segmentationCamera({ labels: [[42, 50]] }).label(0), [42, 50]);
assert.throws(() => instrumented.segmentationCamera({ labels: [[42, 50]], mount: 0 }), RangeError);
const front = instrumented.surfaceCamera({ labels: [[42, 50]] });
near(front.depth(0), 9 - travel);
near(front.normal(0)[1], -1);
assert.deepEqual(front.normal(0), instrumented.normalCamera().normal(0));
assert.deepEqual(front.label(0), [42, 50]);
assert.throws(() => instrumented.normalCamera({ mount: 0 }), RangeError);
assert.throws(() => instrumented.surfaceCamera({ labels: [[42, 50]], mount: 0 }), RangeError);
const litObstacle = { colors: [[55, 123, 240]], direction: [0, -1, 0] };
assert.deepEqual([...instrumented.colorCamera(litObstacle)], [55, 123, 240, 255]);
assert.throws(() => instrumented.colorCamera({ ...litObstacle, mount: 0 }), RangeError);
assert.ok(instrumented.gps([-89, 43, 260])[1] > 43);

{
    const scene = await createSystem(module, [0, 0, 0]);
    scene.setSpringDamper();
    scene.setJointSolver("psor");
    scene.setJointSolver("bb");
    const id = scene.addBody({ box: [1, 1, 1], position: [0, 0, 0.99] });
    scene.addBody({ box: [3, 3, 1], fixed: true });
    scene.setOrientation(id, [2, 0, 0, 1]);
    near(scene.state(id).orientation[3], 1 / Math.sqrt(5));
    scene.addGuide(id, [0, 0, 1]);
    scene.setVelocity(id, [1, 0, 0]);
    scene.step(0.001);
    near(scene.state(id).velocity[0], 0);
    assert.ok(scene.state(id).velocity[2] > 0);
    assert.throws(() => scene.setOrientation(id, [0, 0, 0, 0]));
    scene.setJointSolver("psor");
}

{
    const config = { radius: 1, mass: 2, stiffness: 200, gravity: [0, 0, 0],
        min: [-5, -5, 0], max: [5, 5, 5],
        particles: [{ position: [0, 0, 0.75], velocity: [3, 4, 0], angularVelocity: [0, 0, 2] }],
        friction: { coefficient: 0.4, stiffness: 200, damping: 4 } };
    const sim = await createDem(module, config);
    await sim.step(0.01);
    assert.equal(sim.snapshot().length, 6);
    const spin = sim.angularVelocity(0);
    near(spin[0], -0.075);
    near(spin[1], 0.05625);
    near(spin[2], 2);
    const saved = sim.checkpoint();
    await assert.rejects(sim.step(1e155, 2));
    assert.deepEqual(sim.checkpoint(), saved);
    const replay = await resumeDem(module, saved);
    assert.deepEqual(replay.angularVelocity(0), spin);
    assert.throws(() => sim.angularVelocity(1), RangeError);
    await assert.rejects(createDem(module, { ...config, friction: { ...config.friction, damping: -1 } }));
    await assert.rejects(createDem(module, { ...config, particles: [{ position: [0, 0, 1], angularVelocity: [NaN, 0, 0] }] }));
}

{
    // Low tangential stiffness keeps this sliding contact below the Coulomb cap.
    const config = { radius: 1, mass: 2, stiffness: 200, gravity: [0, 0, 0],
        min: [-5, -5, 0], max: [5, 5, 5],
        particles: [{ position: [0, 0, 0.75], velocity: [1, 0, 0] }] };
    const friction = { coefficient: 0.8, stiffness: 40, damping: 0 };
    const create = options => createDem(module, { ...config, friction: { ...friction, ...options } });
    for (const invalid of [{ mode: null }, { mode: "other" }, { mode: "multi", stiffness: 0 },
        { mode: "multi", coefficient: -1 }, { mode: "multi", damping: -1 },
        { mode: "multi", stiffness: NaN }, { mode: "multi", damping: undefined }]) {
        await assert.rejects(create(invalid), RangeError);
    }
    // A scene above the transfer limit is refused before a request for a GPU
    // device. The largest scene reaches that request, which fails in Node.
    // The shear history holds 18 slots of 16 bytes for each grain.
    const largest = Math.floor(2 ** 24 / (18 * 16));
    const device = count => createDem(module, { ...config, backend: "webgpu",
        particles: Array(count).fill(config.particles[0]), friction: { ...friction, mode: "multi" } });
    await assert.rejects(device(largest + 1), /one transfer exceeds 16 MiB/);
    await assert.rejects(device(largest), /WebGPU unavailable/);
    const single = await create({ mode: "single" });
    const legacy = await create({});
    const multi = await create({ mode: "multi" });
    await multi.step(0.01);
    const saved = multi.checkpoint();
    const replay = await resumeDem(module, saved);
    await assert.rejects(multi.step(1e100, 2), RangeError);
    assert.deepEqual(multi.checkpoint(), saved);
    await Promise.all([single.step(0.01, 2), legacy.step(0.01, 2), multi.step(0.01), replay.step(0.01)]);
    assert.deepEqual(single.checkpoint(), legacy.checkpoint());
    // The second impulse also resists the displacement saved by the first step.
    assert.ok(multi.particle(0).velocity[0] < single.particle(0).velocity[0]);
    assert.ok(multi.angularVelocity(0)[1] > single.angularVelocity(0)[1]);
    assert.deepEqual(replay.checkpoint(), multi.checkpoint());
    assert.deepEqual(replay.snapshot(), multi.snapshot());
    assert.deepEqual(replay.angularVelocity(0), multi.angularVelocity(0));
}

{
    const material = { young: 2e6, poisson: 0.25, restitution: 0.8 };
    const config = { radius: 0.1, mass: 1, gravity: [0, 0, 0], material,
        min: [-1, -1, 0], max: [1, 1, 2],
        particles: [{ position: [0, 0, 0.099], velocity: [0.1, 0, 0] }] };
    const create = options => createDem(module, { ...config, ...options });
    for (const invalid of [
        { stiffness: 1 }, { damping: 0 }, { material: undefined, wallMaterial: material, stiffness: 100 },
        { material: null }, { material: { ...material, young: 0 } }, { wallMaterial: {} },
        { material: { ...material, poisson: 0.5 } }, { wallMaterial: { ...material, restitution: 2 } },
        { friction: {} }, { friction: { coefficient: -1 } }, { friction: { coefficient: NaN } },
        { friction: { coefficient: 0.3, stiffness: 1 } }, { friction: { coefficient: 0.3, damping: 0 } },
        { friction: { coefficient: 0.3, mode: "single" } },
    ]) await assert.rejects(create(invalid), RangeError);

    const free = await create({});
    const same = await create({ wallMaterial: material });
    const softer = await create({ wallMaterial: { ...material, young: 1e6 } });
    const rough = await create({ friction: { coefficient: 0.4 } });
    const multi = await create({ friction: { coefficient: 0.4, mode: "multi" } });
    await Promise.all([free, same, softer, rough, multi].map(sim => sim.step(0.0001)));
    assert.deepEqual(free.checkpoint(), same.checkpoint());
    assert.deepEqual(rough.checkpoint(), multi.checkpoint());
    assert.ok(free.particle(0).velocity[2] > softer.particle(0).velocity[2]);
    assert.equal(free.particle(0).velocity[0], 0.1);
    assert.ok(rough.particle(0).velocity[0] < 0.1);
    assert.ok(rough.angularVelocity(0)[1] > 0);
    const replay = await resumeDem(module, rough.checkpoint());
    await Promise.all([rough.step(0.0001, 5), replay.step(0.0001, 5)]);
    assert.deepEqual(replay.snapshot(), rough.snapshot());
    assert.deepEqual(replay.angularVelocity(0), rough.angularVelocity(0));
    assert.deepEqual(replay.checkpoint(), rough.checkpoint());
}

{
    // Isolate a rolling wall contact from a pair of touching spheres.
    // Rolling resistance needs a friction mode; a coefficient without
    // tangential stiffness or damping adds no sliding force.
    const config = { radius: 1, mass: 2, stiffness: 200, gravity: [0, 0, 0],
        friction: { coefficient: 1, stiffness: 0, damping: 0 },
        min: [-5, -5, 0], max: [5, 5, 5],
        particles: [
            { position: [-3, 0, 0.75], angularVelocity: [0, 2, 0] },
            { position: [0, 0, 3], angularVelocity: [0, 2, 0] },
            { position: [1.75, 0, 3] },
        ] };
    const create = rollingResistance => createDem(module, { ...config, rollingResistance });
    for (const invalid of [null, 0.2, [], { pair: -1 }, { wall: -1 }, { pair: NaN }, { wall: Infinity },
        { pair: "0" }, { wall: null }]) {
        await assert.rejects(create(invalid), RangeError);
    }
    const free = await create({});
    const wall = await create({ wall: 0.1 });
    const pair = await create({ pair: 0.2 });
    const both = await create({ wall: 0.1, pair: 0.2 });
    await Promise.all([free, wall, pair, both].map(sim => sim.step(0.001)));
    assert.equal(free.angularVelocity(0)[1], 2);
    assert.equal(free.angularVelocity(1)[1], 2);
    assert.ok(wall.angularVelocity(0)[1] < 2);
    assert.equal(wall.angularVelocity(1)[1], 2);
    assert.equal(pair.angularVelocity(0)[1], 2);
    assert.ok(pair.angularVelocity(1)[1] < 2);
    assert.deepEqual(both.angularVelocity(0), wall.angularVelocity(0));
    assert.deepEqual(both.angularVelocity(1), pair.angularVelocity(1));
    assert.deepEqual(both.snapshot(), free.snapshot());
    const replay = await resumeDem(module, both.checkpoint());
    await Promise.all([both.step(0.001, 4), replay.step(0.001, 4)]);
    for (const i of [0, 1, 2]) assert.deepEqual(replay.angularVelocity(i), both.angularVelocity(i));
    assert.deepEqual(replay.checkpoint(), both.checkpoint());
}

{
    const sim = await createDem(module, { radius: 0.125, mass: 1, stiffness: 1000,
        gravity: [0, 0, 0], min: [-1, -1, 0], max: [1, 1, 2],
        particles: [{ position: [0, 0, 0.1] }] });
    await sim.step(0.001);
    assert.ok(sim.particle(0).velocity[2] > 0);
    near(sim.wallForces()[14], -sim.particle(0).velocity[2] / 0.001);
    const before = sim.snapshot();
    await assert.rejects(sim.step(1e155, 2));
    assert.deepEqual(sim.snapshot(), before);
    near(sim.time, 0.001);
    await sim.step(0.001, 2);
    near(sim.time, 0.003);
    sim.dispose();
    await assert.rejects(sim.step(0.001));
}

{
    const car = await createVehicle(module, { speed: 8 });
    const logger = await createSeatLogger(module);
    assert.equal(car.suspension(), null);
    car.addHeightfield([8, 1, 0], 2, 1, 0.8, 5, [0, 0.015, 0.03, 0.015, 0, 0, 0.015, 0.03, 0.015, 0]);
    car.enableSuspension();
    car.addObstacle({ position: [30, 0, 0], box: [1, 10, 10] });
    let maxRoll = 0, maxOffsetSpeed = 0;
    for (let i = 0; i < 1500; i++) {
        car.step(0.001, {});
        const { speed, acceleration } = car.state();
        logger.add(speed, acceleration);
        const { pitch, roll, pitchRate, rollRate } = car.suspension();
        maxRoll = Math.max(maxRoll, Math.abs(roll));
        if (i % 10 === 0) {
            // One metre of vertical separation gives a relative velocity
            // difference of (-omega_y, omega_x, 0) in chassis axes.
            const base = car.radar().hit(0).velocity;
            const roof = car.radar({ position: [0, 0, 1] }).hit(0).velocity;
            const { yawRate } = car.state();
            near(roof[0] - base[0], pitchRate * Math.cos(roll) - yawRate * Math.cos(pitch) * Math.sin(roll));
            near(roof[1] - base[1], rollRate + yawRate * Math.sin(pitch));
            near(roof[2], base[2]);
            maxOffsetSpeed = Math.max(maxOffsetSpeed, Math.hypot(roof[0] - base[0], roof[1] - base[1]));
        }
    }
    assert.ok(maxOffsetSpeed > 0.01);
    assert.ok(maxRoll > 0.001);
    near(logger.metrics().duration, 1.5);
    assert.ok(logger.metrics().weightedRms[2] > 0.1);
    car.enableSuspension(false);
    assert.equal(car.suspension(), null);
    logger.reset();
    logger.add(0, [0, 0, 0]);
    near(logger.metrics().duration, 0.001);
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const a = world.addBody({ position: [-1, 0, 0], fixed: true });
    const b = world.addBody({ position: [1, 0, 0] });
    const properties = world.massProperties();
    near(properties.mass, 2);
    assert.deepEqual(properties.center, [0, 0, 0]);
    assert.deepEqual(properties.moments, [2, 4, 4]);
    near(properties.inertia[1][1], 4);
    world.applyImpulseAt(b, [0, 1, 0], [2, 0, 0]);
    near(world.kineticEnergy(b), 1);
    near(world.linearMomentum(b)[1], 1);
    near(world.angularMomentum(b)[2], 1);
    near(world.velocityAt(b, [2, 0, 0])[1], 2);
    near(world.pointToLocal(b, [2, 0, 0])[0], 1);
    world.addWeld(a, b);
    world.step(0.001);
    near(world.kineticEnergy(b), 0);
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const pivot = world.addBody({ fixed: true });
    const rotor = world.addBody({});
    const z = [0, 0, 1], origin = [0, 0, 0];
    assert.throws(() => world.addRevolute(pivot, rotor, origin, origin));
    world.addRevolute(pivot, rotor, origin, z);
    world.addTorsion(pivot, rotor, z, 10, 1, 2);
    world.applyForceAt(rotor, [0, 1, 0], [1, 0, 0]);
    world.step(0.01);
    near(world.state(rotor).angularVelocity[2], 0.03);
    near(world.directionToWorld(rotor, [1, 0, 0])[1], Math.sin(0.0003));
    near(world.directionToLocal(rotor, [1, 0, 0])[1], -Math.sin(0.0003));
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.addBody({ fixed: true });
    world.addBody({});
    world.addSpherical(0, 1, origin);
    world.addSpringAt(0, 1, [1, 0, 0], [0, 1, 0], 0, 1, 0);
    world.step(0.01);
    near(world.state(1).angularVelocity[2], -0.01);
    near(world.state(1).velocity[0], 0);
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.addBody({ box: [4, 4, 1], fixed: true });
    const ball = world.addBody({ position: [0, 0, 0.99], radius: 0.5 });
    world.setVelocity(ball, [1, 0, 0]);
    assert.throws(() => world.setFriction(0.5, 0));
    world.setFriction(0.5);
    world.step(0.001);
    assert.ok(world.state(ball).velocity[0] < 1);
    assert.ok(world.state(ball).angularVelocity[1] > 0);
}

{
    const pid = await createPid(module, 2, 1, 0.5);
    near(pid.update(2, 1), 6);
    assert.deepEqual(pid.terms(), [4, 1, 1]);
    near(pid.update(20, 1), 6);
    pid.setGains(1, 0, 0);
    pid.reset();
    near(pid.update(-2, 1), -2);
}

{
    const train = await createShaftSystem(module);
    const load = train.gearLoad(4, 2, 1000, Math.PI / 9, Math.PI / 18, 1e6);
    near(load.tangential, 500);
    near(load.ratio, -2);
    const a = train.addShaft({ inertia: 100, fixed: true });
    const b = train.addShaft({ inertia: 314, torque: 1000, angle: 1 });
    const gear = train.addCompliantGear(a, b, load.ratio, load.torsionalStiffness, 0.01 * load.torsionalStiffness);
    for (let i = 0; i < 80; i++) train.step(0.05);
    near(train.state(b).angle, 1 + load.slip);
    assert.ok(Math.abs(train.reaction(gear) - 1000) < 1e-8);
    const resumed = await createShaftSystem(module);
    resumed.restore(train.checkpoint());
    assert.deepEqual(resumed.state(b), train.state(b));
    near(resumed.reaction(gear), train.reaction(gear));
    for (const sim of [train, resumed]) {
        sim.setTorque(b, 0);
        sim.step(0.005);
    }
    assert.deepEqual(train.checkpoint(), resumed.checkpoint());

}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({fixed: true}), slide = world.addBody({mass: 2});
    const x = [1, 0, 0], origin = [0, 0, 0];
    world.addPrismatic(base, slide, origin, x);
    const motor = world.addLinearMotor(base, slide, origin, x, 1, 4);
    assert.throws(() => world.driveReaction(motor));
    world.step(0.1);
    near(world.state(slide).velocity[0], 0.2);
    near(world.driveReaction(motor), 4);
    world.setMotorSpeed(motor, -1);
    world.step(0.1);
    near(world.state(slide).velocity[0], 0);
    near(world.driveReaction(motor), -4);
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    assert.throws(() => world.setMotorSpeed(motor, 1));
}

for (const lead of [0.02, -0.02]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({ fixed: true }), screw = world.addBody();
    const origin = [0, 0, 0], axis = [0, 0, 1];
    assert.throws(() => world.addScrew(base, screw, origin, origin, lead), RangeError);
    assert.throws(() => world.addScrew(base, base, origin, axis, lead), RangeError);
    assert.throws(() => world.addScrew(base, screw, origin, axis, 0), RangeError);
    assert.throws(() => world.addScrew(base, screw, origin, axis, NaN), RangeError);
    world.addScrew(base, screw, origin, axis, lead);
    world.addRotationMotor(base, screw, axis, 2 * Math.PI);
    // Save after 1.25 turns, so orientation alone cannot identify axial travel.
    for (let step = 0; step < 80; step++) world.step(1 / 64);
    near(world.state(screw).position[2], 1.25 * lead);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (let step = 80; step < 128; step++) {
        world.step(1 / 64);
        copy.step(1 / 64);
    }
    near(copy.state(screw).position[2], 2 * lead);
    near(copy.state(screw).velocity[2], lead);
    assert.deepEqual(copy.state(screw), world.state(screw));
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({fixed: true}), a = world.addBody({}), b = world.addBody({});
    const z = [0, 0, 1];
    const motor = world.addRotationMotor(base, a, z, 2);
    const gear = world.addGear(a, b, z, z, -0.5);
    assert.throws(() => world.setMotorSpeed(gear, 1));
    world.step(0.1);
    near(world.state(b).angularVelocity[2], -1);
    assert.ok(Math.abs(world.driveReaction(gear) + 10) < 1e-7);
    assert.ok(Math.abs(world.driveReaction(motor) - 25) < 1e-7);
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const origin = [0, 0, 0], shaft = [0, 0, 1], direction = [1, 0, 0];
    const radius = 0.25, position = [0, -radius, 0];
    const base = world.addBody({ fixed: true });
    const pinion = world.addBody();
    const rack = world.addBody({ position });
    world.addRevolute(base, pinion, origin, shaft);
    world.addPrismatic(base, rack, position, direction);
    for (const invalid of [0, -radius, NaN]) {
        assert.throws(() => world.addRackPinion(pinion, rack, shaft, direction, invalid), RangeError);
    }
    assert.throws(() => world.addRackPinion(pinion, base, shaft, direction, radius), RangeError);
    assert.throws(() => world.addRackPinion(pinion, rack, origin, direction, radius), RangeError);
    assert.throws(() => world.addRackPinion(pinion, rack, shaft, origin, radius), RangeError);
    assert.throws(() => world.addRackPinion(pinion, rack, shaft, shaft, radius), RangeError);
    const motor = world.addRotationMotor(base, pinion, shaft, 4);
    const drive = world.addRackPinion(pinion, rack, shaft, direction, radius);
    assert.throws(() => world.setMotorSpeed(drive, 2), RangeError);
    world.step(0.1);
    near(world.state(rack).velocity[0], radius * 4);
    near(world.state(rack).position[0], 0.1);
    assert.ok(Math.abs(world.driveReaction(drive) - 10) < 1e-7);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (const system of [world, copy]) {
        assert.throws(() => system.setMotorSpeed(drive, 2), RangeError);
        system.setMotorSpeed(motor, -2);
        system.step(0.1);
        // The motor and gear velocity constraints each allow a 1e-10 residual.
        assert.ok(Math.abs(system.state(rack).velocity[0] + 2 * radius) < 2e-10);
        near(system.state(rack).position[0], 0.05);
    }
    assert.deepEqual(copy.state(rack), world.state(rack));
    assert.deepEqual(copy.state(pinion), world.state(pinion));
}

for (const helix of [-0.3, 0, 0.3]) {
    // A free rack reveals both transverse components of the contact impulse.
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const pinion = world.addBody({ fixed: true });
    const radius = 0.25, pressure = 0.4;
    const rack = world.addBody({ position: [0, -radius, 0] });
    const args = [pinion, rack, [0, 0, 1], [1, 0, 0], radius];
    for (const angles of [[-0.1], [Math.PI / 2], [NaN], [0, -Math.PI / 2], [0, Math.PI / 2], [0, Infinity]]) {
        assert.throws(() => world.addRackPinion(...args, ...angles), RangeError);
    }
    const drive = world.addRackPinion(...args, pressure, helix);
    const push = (system, sign) => {
        system.setVelocity(rack, [1, 0, 0]);
        system.step(0.01);
        const [x, y, z] = system.state(rack).velocity;
        assert.ok(system.driveReaction(drive) < 0);
        // The shaft crossed with rack travel defines the +Y pressure normal.
        near(y / (x - 1), sign * Math.tan(pressure) / Math.cos(helix));
        near(z / (x - 1), Math.tan(helix));
    };
    push(world, 1);
    // The negative reaction changes the pressure-angle sign on the next step.
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    push(world, -1);
    push(copy, -1);
    assert.deepEqual(copy.state(rack), world.state(rack));
}

{
    const world = await createSystem(module, [0, -9.81, 0]);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({ fixed: true });
    const id = world.addBody({ box: [1, 2, 3], position: [1, 0, 0] });
    world.addRevolute(base, id, [0, 0, 0], [0, 0, 1]);
    world.step(0.01);
    world.applyTorque(id, [0, 0, 10]);
    const saved = world.checkpoint();
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.restore(saved);
    const bad = saved.slice();
    bad[48] ^= 1;
    assert.throws(() => replay.restore(bad));
    assert.deepEqual(replay.checkpoint(), saved);
    for (let i = 0; i < 100; i++) {
        world.step(0.001);
        replay.step(0.001);
    }
    assert.deepEqual(world.checkpoint(), replay.checkpoint());
    assert.equal(replay.addBody({}), 2);
    replay.restore(saved);
    assert.throws(() => replay.state(2));
    assert.deepEqual(replay.checkpoint(), saved);

    const pid = await createPid(module, 1, 3, 2);
    pid.update(-2, 0.5);
    pid.update(1, 1);
    const history = pid.checkpoint();
    assert.throws(() => pid.restore(saved));
    assert.throws(() => replay.restore(history));
    const output = pid.update(4, 2);
    pid.reset();
    pid.restore(history);
    near(pid.update(4, 2), output);
    assert.equal(coupled.restore, undefined);
}

{
    const grains = await createDem(module, { radius: 0.05, mass: 0.1, stiffness: 10000, damping: 20,
        min: [-1, -1, 0], max: [1, 1, 2],
        particles: [{ position: [0, 0, 0.05] }, { position: [0, 0, 0.148] }] });
    await grains.step(0.0001, 50);
    const saved = grains.checkpoint();
    await assert.rejects(resumeDem(module, saved.slice(1)));
    const replay = await resumeDem(module, saved);
    assert.deepEqual(replay.wallForces(), grains.wallForces());
    assert.equal(replay.time, grains.time);
    await Promise.all([grains.step(0.0001, 100), replay.step(0.0001, 100)]);
    assert.deepEqual(replay.snapshot(), grains.snapshot());
    assert.deepEqual(replay.checkpoint(), grains.checkpoint());
    grains.dispose();
    assert.throws(() => grains.checkpoint());
}

{
    // Pull a 12 x 6 x 6 lattice apart along the central plane. The horizon
    // includes face and body diagonals. Only bonds across the cut may fail.
    const nodes = [];
    for (let x = 0; x < 12; ++x) {
        for (let y = 0; y < 6; ++y) for (let z = 0; z < 6; ++z) {
            nodes.push({ position: [x * 0.01, y * 0.01, z * 0.01],
                velocity: [x < 6 ? -2 : 2, 0, 0], volume: 1e-6 });
        }
    }
    const block = await createPeridynamics(module, {
        nodes, young: 1e6, density: 1000, horizon: 0.018, damping: 0, maxStretch: 0.015,
    });
    let broken = 0;
    for (let step = 0; step < 100; ++step) broken += block.step(0.00002);
    const state = block.state();
    assert.equal(state.bonds.length, 4136);
    assert.equal(broken, 36 + 120 + 100);
    assert.ok(state.bonds.every(b => b.broken === (b.a < 216 && b.b >= 216)));
    for (const axis of [0, 1, 2]) {
        near(state.nodes.reduce((sum, n) => sum + 0.001 * n.velocity[axis], 0), 0);
    }
}

{
    // A regular tetrahedron dilates about its centroid. Each of the six
    // bonds has stiffness 3 E V / L². The four-node breathing mode has
    // squared frequency 4 k / m and a uniform drift must be unaffected.
    const vertices = [[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]];
    const drift = [0.2, -0.5, 0.3], h = 0.1, damping = 0.02;
    const model = await createPeridynamics(module, {
        nodes: vertices.map(position => ({
            position, velocity: position.map((x, j) => drift[j] + x), volume: 1,
        })),
        young: 100, density: 2, horizon: 3, damping, implicit: { tolerance: 1e-13 },
    });
    const omega2 = 12 * 100 / (8 * 2);
    let amplitude = 0, speed = 1;
    for (let step = 1; step <= 30; ++step) {
        speed = (speed - h * omega2 * amplitude) / (1 + h * (h + damping) * omega2);
        amplitude += h * speed;
        assert.equal(model.step(h), 0);
        const { nodes } = model.state();
        vertices.forEach((vertex, i) => vertex.forEach((x, j) => {
            near(nodes[i].position[j], drift[j] * h * step + x * (1 + amplitude));
            near(nodes[i].velocity[j], drift[j] + x * speed);
        }));
    }
}

{
    const fill = options => fillPeridynamics(module, { spacing: 0.5, ...options });
    const box = { type: "box", lengths: [1.5, 1.5, 1.5] };
    const cube = await fill(box);
    assert.equal(cube.nodes.length, 27);
    assert.equal(cube.nodes.filter(node => node.boundary).length, 26);
    assert.deepEqual(cube.nodes[13], { position: [0, 0, 0], volume: 0.125, boundary: false });
    near(cube.horizon, 0.8);
    near(cube.contact.radius, 0.15);
    const jitter = { ...box, randomness: 0.75, seed: 0xffffffff };
    const sample = await fill(jitter);
    assert.deepEqual(sample, await fill(jitter));
    assert.notDeepEqual(sample, await fill({ ...jitter, seed: 42 }));

    const ball = await fill({ type: "sphere", radius: 1 });
    assert.equal(ball.nodes.length, 32);
    assert.equal(ball.nodes.filter(node => node.boundary).length, 24);
    near(ball.nodes.reduce((sum, node) => sum + node.volume, 0), 4 * Math.PI / 3);
    const cylinder = await fill({ type: "cylinder", radius: 1, height: 2 });
    assert.equal(cylinder.nodes.length, 65);
    assert.ok(cylinder.nodes.every(node => !node.boundary));
    near(cylinder.nodes.reduce((sum, node) => sum + node.volume, 0), 2 * Math.PI);
    const cloud = await fill({ type: "points", points: [[0, 0, 0], [0.5, 0, 0]], volume: 4,
        position: [1, 2, 3], rotation: [0.5, 0.5, 0.5, 0.5], horizonFactor: 2, collisionFactor: 0.25 });
    assert.deepEqual(cloud, { horizon: 1, contact: { radius: 0.125 }, nodes: [
        { position: [1, 2, 3], volume: 2, boundary: false },
        { position: [1, 2.5, 3], volume: 2, boundary: false },
    ] });
    for (const shape of [cube, ball, cylinder, cloud]) {
        const model = await createPeridynamics(module, { ...shape, young: 10, density: 2 });
        assert.equal(model.step(0.01), 0);
        assert.deepEqual(model.state().nodes.map(n => n.boundary), shape.nodes.map(n => n.boundary));
        near(model.energy().total, 0);
    }
    for (const invalid of [
        { type: "tube" }, { spacing: 0 }, { lengths: [0.1, 1, 1] }, { lengths: [100, 100, 100] },
        { randomness: -0.1 }, { randomness: 1.1 }, { seed: 2 ** 32 }, { seed: 1.5 },
        { type: "sphere", radius: 0 }, { type: "sphere", radius: 1, randomness: 0.5 },
        { type: "cylinder", radius: 1, height: 0 }, { type: "cylinder", radius: -1, height: 2 },
        { type: "points", points: [], volume: 1 }, { type: "points", points: new Array(100001), volume: 1 },
        { type: "points", points: [[0, 0, 0]], volume: 0 }, { rotation: [0, 0, 0, 0] },
        { position: [NaN, 0, 0] }, { horizonFactor: -1 }, { collisionFactor: 0 },
    ]) await assert.rejects(fill({ ...box, ...invalid }), RangeError);
}

{
    const anchor = { position: [0, 0, 0], volume: 1, fixed: true };
    const tip = { position: [1, 0, 0], volume: 1, velocity: [1, 0, 0] };
    const create = options => createPeridynamics(module, {
        nodes: [anchor, tip], young: 10, density: 2, horizon: 1.5, ...options,
    });
    const solid = await create({ damping: 0, maxStretch: 0.05 });
    const initial = solid.state();
    assert.deepEqual(initial.bonds, [{ a: 0, b: 1, rest: 1, broken: false }]);
    assert.equal(solid.step(0.1), 0);
    // At 10% stretch the intact bond carries 6 N and stores 0.3 J.
    const stretched = solid.state();
    near(stretched.nodes[0].force[0], 6);
    near(stretched.nodes[1].force[0], -6);
    near(stretched.elasticEnergy, 0.3);
    assert.equal(stretched.pendingFractures, 1);
    assert.ok(stretched.nodes.every(node => !node.boundary));
    assert.throws(() => solid.step(0.1, [0, 0, 0]), RangeError);
    assert.throws(() => solid.step(0.1, [0, 0, 0, 0, NaN, 0]), RangeError);
    assert.throws(() => solid.step(1e200), RangeError);
    assert.deepEqual(solid.state(), stretched);
    // The bond applies its final impulse at the start of the breaking step.
    assert.equal(solid.step(0.1), 1);
    const broken = solid.state();
    near(broken.time, 0.2);
    near(broken.nodes[1].velocity[0], 0.7);
    near(broken.nodes[1].position[0], 1.17);
    assert.deepEqual(broken.nodes[0].position, [0, 0, 0]);
    assert.ok(broken.bonds[0].broken && !stretched.bonds[0].broken);
    assert.ok(broken.nodes.every(node => node.boundary && node.force.every(f => f === 0)));
    assert.equal(broken.pendingFractures, 0);
    near(broken.elasticEnergy, 0);
    assert.equal(solid.step(0.1), 0);
    near(solid.state().nodes[1].velocity[0], 0.7);

    // Outside the horizon, only external force and gravity accelerate the tip.
    const free = await create({ horizon: 0.5, gravity: [0, 0, -2] });
    assert.equal(free.state().bonds.length, 0);
    free.step(0.5, new Float64Array([1, 2, 3, 0, 4, 0]));
    assert.deepEqual(free.state().nodes[1].position, [1.5, 0.5, -0.5]);
    free.step(0.5);
    assert.deepEqual(free.state().nodes[1].velocity, [1, 1, -2]);
    const damped = await create();
    near(damped.state().nodes[0].force[0], 0.06);
    assert.equal("pendingBreaks" in initial, false);
    assert.throws(() => damped.linearState(), RangeError);
    assert.throws(() => damped.liquidState(), RangeError);

    const liquidPair = options => createPeridynamics(module, {
        nodes: [anchor, { ...tip, position: [0.5, 0, 0], volume: 2 }],
        density: 2, horizon: 1, liquid: {}, ...options,
    });
    const water = await liquidPair();
    const properties = water.liquidState();
    // Include the self contribution and weight the neighbor by its mass.
    const selfWeight = 315 / (64 * Math.PI);
    const weight = selfWeight * (1 - 0.5 ** 2) ** 3;
    for (const [i, mass] of [2, 4].entries()) {
        const density = mass * selfWeight + (6 - mass) * weight;
        near(properties[i].density, density);
        near(properties[i].pressure, 100 * (density - 2));
        near(properties[i].volume, mass / density);
    }
    assert.deepEqual(water.state().bonds, []);
    assert.throws(() => water.linearState(), RangeError);
    const defaults = await liquidPair({ liquid: { pressureStiffness: 100, viscosity: 0.01 } });
    assert.deepEqual(defaults.state(), water.state());
    const viscous = await liquidPair({ liquid: { pressureStiffness: 0, viscosity: 2 } });
    const drag = properties[0].volume * properties[1].volume * 45 / Math.PI;
    near(viscous.state().nodes[0].force[0], drag);
    near(viscous.state().nodes[1].force[0], -drag);
    // With pressure and viscosity disabled, a moving sample crosses
    // the horizon twice and its density follows the current neighbors.
    const crossing = await liquidPair({ nodes: [anchor, { ...tip, position: [-1.5, 0, 0] }],
        liquid: { viscosity: 0, pressureStiffness: 0 } });
    const isolated = crossing.liquidState();
    const together = 2 * (selfWeight + weight);
    for (const expected of [together, together, 2 * selfWeight]) {
        assert.equal(crossing.step(1), 0);
        for (const sample of crossing.liquidState()) {
            near(sample.density, expected);
            near(sample.volume, 2 / expected);
            near(sample.pressure, 0);
        }
        assert.deepEqual(crossing.state().bonds, []);
    }
    assert.deepEqual(crossing.liquidState(), isolated);
    for (const liquid of [false, null, [], { viscosity: -1 }, { viscosity: NaN },
        { pressureStiffness: -1 }, { pressureStiffness: Infinity }]) {
        await assert.rejects(liquidPair({ liquid }), RangeError);
    }
    for (const invalid of [{ springs: {} }, { young: 10 }, { damping: 0 }, { maxStretch: 0 },
        { implicit: {} }, { linearElastic: { poisson: 0.25 } }, { normalization: "reference" }]) {
        await assert.rejects(liquidPair(invalid), RangeError);
    }

    const springPair = options => createPeridynamics(module, {
        nodes: [anchor, tip], density: 2, horizon: 1.5, springs: {}, ...options,
    });
    const spring = await springPair({ nodes: [anchor, { ...tip, volume: 2 }] });
    near(spring.state().nodes[0].force[0], 10);
    spring.step(0.1);
    const sprung = spring.state();
    // Initial damper force slows the 4 kg tip to 0.75 m/s. Spring and
    // damper each supply 7.5 N, independent of node volume.
    near(sprung.nodes[1].velocity[0], 0.75);
    near(sprung.nodes[0].force[0], 15);
    near(sprung.nodes[1].force[0], -15);
    near(spring.energy().elastic, 50 * 0.075 ** 2);
    assert.throws(() => spring.linearState(), RangeError);
    const transverse = await springPair({ nodes: [anchor, { ...tip, velocity: [0, 2, 0] }] });
    near(transverse.state().nodes[0].force[0], 0);
    const fragile = await springPair({ springs: { stiffness: 16, damping: 0, maxStretch: 0.125 } });
    assert.equal(fragile.step(0.125), 0);
    near(fragile.state().nodes[0].force[0], 2);
    near(fragile.energy().elastic, 0.125);
    assert.equal(fragile.step(0.125), 0);
    const failed = fragile.state();
    assert.equal(failed.pendingFractures, 1);
    assert.equal(failed.bonds[0].broken, false);
    near(failed.nodes[1].force[0], 0);
    near(failed.elasticEnergy, 0);
    assert.equal(fragile.step(0.125), 1);
    assert.equal(fragile.state().bonds[0].broken, true);
    near(fragile.state().nodes[1].velocity[0], 0.875);
    for (const springs of [null, true, [], { stiffness: 0 }, { stiffness: Infinity }, { damping: -1 },
        { damping: NaN }, { maxStretch: -1 }, { maxStretch: null }, { maxStretch: Infinity }]) {
        await assert.rejects(springPair({ springs }), RangeError);
    }
    for (const invalid of [{ young: 10 }, { damping: 0 }, { maxStretch: 0 }, { implicit: {} },
        { linearElastic: { poisson: 0.25 } }, { normalization: "reference" }]) {
        await assert.rejects(springPair(invalid), RangeError);
    }

    // E=12 and nu=1/8 give K=G=16/3. A single bond has zero
    // deviatoric extension, so its stiffness is 9 K (Va + Vb) / 2.
    const linear = options => create({ young: 12, linearElastic: { poisson: 0.125 }, ...options });
    const pair = await linear({ nodes: [anchor, { ...tip, volume: 2 }] });
    const reference = pair.linearState();
    assert.deepEqual(reference.map(n => n.weightedVolume), [3, 1.5]);
    assert.equal(pair.step(0.1), 0);
    const deformed = pair.linearState();
    near(pair.state().nodes[0].force[0], 7.2);
    near(pair.state().nodes[1].force[0], -7.2);
    for (const node of deformed) near(node.dilatation, 0.3);
    near(deformed[0].elasticEnergy, 0.12);
    near(deformed[1].elasticEnergy, 0.24);
    near(pair.energy().elastic, 0.36);
    near(reference[0].dilatation, 0);
    // Equal compression and extension cancel dilatation at the center.
    // Its deviatoric force state still contributes 15 G e / 2 per bond.
    const shear = await linear({ damping: 0, nodes: [{ ...tip, position: [-1, 0, 0] }, anchor, tip] });
    shear.step(0.1);
    near(shear.linearState()[1].dilatation, 0);
    near(shear.state().nodes[1].force[0], 8.8);
    near(shear.energy().elastic, 0.44);
    for (const linearElastic of [null, false, {}, { poisson: -1 }, { poisson: 0.5 }, { poisson: NaN }]) {
        await assert.rejects(create({ linearElastic }), RangeError);
    }
    for (const invalid of [{ implicit: {} }, { normalization: "reference" }, { damping: 0.001 },
        { maxStretch: 0 }, { maxStretch: 1e30 }]) await assert.rejects(linear(invalid), RangeError);

    // Implicit Euler with k=60 and m=2 gives v₁=1/(1+dt² k/m).
    const implicit = await create({ damping: 0, maxStretch: 0.05, implicit: { breakStretch: 0.125 } });
    assert.equal(implicit.step(0.1), 0);
    const opening = implicit.state();
    near(opening.nodes[1].velocity[0], 10 / 13);
    near(opening.nodes[1].position[0], 1 + 1 / 13);
    assert.equal(opening.pendingFractures, 1);
    assert.equal(opening.pendingBreaks, 0);
    assert.equal(opening.bonds[0].fractured, false);
    // A cracked bond loses tensile resistance before the full break.
    assert.equal(implicit.step(0.1), 0);
    const cracked = implicit.state();
    near(cracked.nodes[1].velocity[0], 10 / 13);
    assert.ok(cracked.bonds[0].fractured && !cracked.bonds[0].broken);
    assert.equal(cracked.pendingBreaks, 1);
    assert.equal(implicit.step(0.1), 1);
    const separated = implicit.state();
    assert.ok(separated.bonds[0].broken && separated.nodes.every(node => node.boundary));
    near(separated.nodes[1].velocity[0], 10 / 13);
    assert.equal(implicit.step(0.1), 0);

    // A fractured bond still pushes back after the faces close.
    const closing = await create({ damping: 0, maxStretch: 0.05, implicit: { breakStretch: 0.5 } });
    closing.step(0.1);
    closing.step(0.1, [0, 0, 0, -60, 0, 0]);
    const compressed = closing.state();
    assert.ok(compressed.bonds[0].fractured && !compressed.bonds[0].broken);
    assert.ok(compressed.nodes[1].position[0] < 1 && compressed.nodes[1].force[0] > 0);
    const immediate = await create({ damping: 0, maxStretch: 0.05, implicit: {} });
    immediate.step(0.1);
    assert.equal(immediate.step(0.1), 1);
    near(immediate.state().nodes[1].velocity[0], 10 / 13);

    const limited = await create({ damping: 0, implicit: { maxIterations: 1, tolerance: 1e-14 },
        nodes: [anchor, { position: [1, 0, 0], volume: 1 }, { ...tip, position: [2, 0, 0] }] });
    const before = limited.state();
    assert.throws(() => limited.step(0.1), /did not converge/);
    assert.deepEqual(limited.state(), before);
    assert.deepEqual(solid.impacts(), []);
    const support = { ...anchor, boundary: true };
    const incoming = { ...tip, velocity: [-1, 0.125, 0], boundary: true };
    const contact = { radius: 0.5, restitution: 0.5 };
    const sphere = { type: "sphere", position: [0, 0, 0], radius: 0.5, mass: 2 };
    const falling = await create({ gravity: [0, 0, -10], contact,
        nodes: [{ position: [0, 0, 2], volume: 1, velocity: [3, 0, 0] }],
        obstacles: [{ ...sphere, mass: 4, position: [0, 0, 5], velocity: [0, 2, 0], spin: [0, 0, 3] }] });
    const initialEnergy = falling.energy();
    near(initialEnergy.translation, 9 + 8);
    near(initialEnergy.rotation, 0.5 * (0.4 * 4 * 0.5 ** 2) * 3 ** 2);
    near(initialEnergy.potential, 40 + 200);
    near(initialEnergy.elastic, 0);
    near(initialEnergy.total, 258.8);
    falling.step(0.1);
    const advancedEnergy = falling.energy();
    near(advancedEnergy.translation, 20);
    near(advancedEnergy.potential, 234);
    near(advancedEnergy.total, 255.8);
    const overflow = await create({ nodes: [{ ...tip, velocity: [Number.MAX_VALUE, 0, 0] }] });
    assert.throws(() => overflow.energy(), RangeError);
    near(overflow.state().time, 0);

    // Breaking one of two bonds to the fixed center changes its intact
    // family volume from 3 to 2. Reference normalization keeps it at 3.
    for (const [normalization, stiffness] of [[undefined, 60], ["intact", 60], ["reference", 50]]) {
        const chain = await create({ normalization, damping: 0, maxStretch: 0.1,
            nodes: [{ ...tip, position: [-1, 0, 0], velocity: [-2, 0, 0] }, anchor,
                { ...tip, velocity: [0.25, 0, 0] }] });
        assert.equal(chain.step(0.1), 0);
        near(chain.state().nodes[2].force[0], -50 * 0.025);
        assert.equal(chain.step(0.1), 1);
        const state = chain.state();
        const extension = state.nodes[2].position[0] - 1;
        near(state.nodes[2].force[0], -stiffness * extension);
        const energy = chain.energy();
        near(energy.elastic, 0.5 * stiffness * extension ** 2);
        near(energy.elastic, state.elasticEnergy);
        near(energy.total, energy.translation + energy.elastic);
    }
    for (const normalization of [null, 1, "fixed"]) {
        await assert.rejects(create({ normalization }), RangeError);
    }
    // Cyclic rotation maps the box's long Z dimension onto world X.
    const box = { type: "box", position: [0, 4, 0], lengths: [0.25, 0.5, 1], rotation: [0.5, 0.5, 0.5, 0.5] };
    assert.deepEqual(solid.obstacles(), []);
    for (const mode of [undefined, {}]) {
        const collide = options => create({ nodes: [support, incoming], horizon: 0.5,
            contact, implicit: mode, ...options });
        const impact = await collide();
        assert.ok(impact.state().nodes.every(node => node.boundary));
        assert.deepEqual(impact.impacts(), []);
        impact.step(0.1);
        const hits = impact.impacts();
        assert.equal(hits.length, 1);
        const [hit] = hits;
        assert.equal(hit.a, 0);
        assert.equal(hit.b, 1);
        assert.deepEqual(hit.normal, [1, 0, 0]);
        near(hit.penetration, 0);
        // The 2 kg tip rebounds at half speed and sticks tangentially.
        [1.5, -0.125, 0].forEach((dv, i) => near(hit.impulse[i] / 2, dv));
        const after = impact.state().nodes[1];
        near(after.velocity[0], 0.5);
        near(after.velocity[1], 0);
        impact.step(0.1);
        assert.deepEqual(impact.impacts(), []);
        near(hit.impulse[0] / 2, 1.5);

        const moving = { ...incoming, velocity: [-1, 0, 0] };
        const mixed = await collide({ nodes: [moving, { ...moving, position: [1, 4, 0] }],
            obstacles: [sphere, box] });
        const original = mixed.obstacles();
        assert.deepEqual(original, [{ ...sphere, velocity: [0, 0, 0], spin: [0, 0, 0] }, box]);
        mixed.step(0.1);
        const strikes = mixed.impacts().sort((a, b) => a.a - b.a);
        assert.deepEqual(strikes.map(({ a, b }) => [a, b]), [[0, 2], [1, 3]]);
        const [ball, wall] = mixed.obstacles();
        assert.deepEqual(wall, box);
        // Equal masses, restitution 1/2. Momentum transfers to the sphere.
        near(ball.velocity[0], -0.75);
        near(ball.position[0], -0.075);
        near(strikes[0].impulse[0] / ball.mass, ball.velocity[0]);
        near(mixed.state().nodes[0].velocity[0], -0.25);
        near(mixed.state().nodes[1].velocity[0], 0.5);
        near(original[0].position[0], 0);

        const inside = await collide({ nodes: [{ ...moving, boundary: false }],
            obstacles: [{ ...sphere, velocity: [0.5, 0, 0], spin: [1, 2, 3] }] });
        inside.step(0.1);
        assert.deepEqual(inside.impacts(), []);
        assert.deepEqual(inside.obstacles()[0].spin, [1, 2, 3]);
        near(inside.obstacles()[0].position[0], 0.05);

        for (const options of [{ nodes: [anchor, incoming] }, { horizon: 1.5 },
            { nodes: [support, { ...incoming, fixed: true, velocity: [0, 0, 0] }] },
            { contact: { radius: 0.49 } }]) {
            const skipped = await collide(options);
            skipped.step(0.1);
            assert.deepEqual(skipped.impacts(), []);
        }
        // Newly exposed surfaces collide after the tensile break.
        const crackedSolid = await create({ damping: 0, maxStretch: 0.05, implicit: mode,
            contact: { radius: 0.5 } });
        crackedSolid.step(0.1);
        assert.equal(crackedSolid.step(0.1, [0, 0, 0, -50, 0, 0]), 1);
        const overlap = 1 - crackedSolid.state().nodes[1].position[0];
        assert.ok(overlap > 0);
        crackedSolid.step(0.1);
        near(crackedSolid.impacts()[0].penetration, overlap);
        assert.ok(crackedSolid.state().nodes[1].velocity[0] > 0);
    }
    // Cross-check the native fragment_contact fixture. One bond row
    // precedes the normal and friction rows in this coupled solve.
    const coupled = await create({
        young: 4, density: 1, damping: 0, horizon: 1,
        nodes: [support, { ...support, position: [1, 0, 0], fixed: false },
            { ...incoming, position: [2.25, 0, 0], velocity: [-2, 0, 0] }],
        implicit: { tolerance: 1e-12 }, contact: { radius: 0.625, friction: 0, restitution: 0, recovery: 0 },
    });
    coupled.step(0.125);
    const sharedSpeed = -2 / (2 + 24 * 0.125 ** 2);
    const [collision] = coupled.impacts();
    assert.deepEqual([collision.a, collision.b], [1, 2]);
    near(collision.impulse[0], 2 + sharedSpeed);
    for (const node of coupled.state().nodes.slice(1)) near(node.velocity[0], sharedSpeed);

    await assert.rejects(create({ nodes: [support, tip] }), RangeError);
    await assert.rejects(create({ obstacles: [sphere] }), RangeError);
    for (const obstacles of [null, {}, new Array(257).fill(sphere), [null], [{ ...sphere, type: "mesh" }],
        [{ ...sphere, radius: -1 }], [{ ...sphere, mass: 0 }], [{ ...sphere, spin: [0, NaN, 0] }],
        [{ ...box, lengths: [1, 0, 1] }], [{ ...box, rotation: [0, 0, 0, 0] }]]) {
        await assert.rejects(create({ contact, obstacles }), RangeError);
    }
    await assert.rejects(create({ nodes: [anchor, { ...tip, boundary: 1 }], contact }), RangeError);
    for (const invalid of [null, true, {}, { radius: 0 }, { radius: Infinity },
        { ...contact, restitution: 1.1 }, { ...contact, friction: -1 }, { ...contact, bounceThreshold: -1 },
        { ...contact, recovery: 1.1 }, { ...contact, maxRecoverySpeed: NaN }]) {
        await assert.rejects(create({ contact: invalid }), RangeError);
    }
    for (const invalid of [true, null, [], { breakStretch: 0.01 }, { breakStretch: Infinity },
        { maxIterations: 0 }, { maxIterations: 2.5 }, { maxIterations: 100001 }, { tolerance: 0 }, { tolerance: NaN }]) {
        await assert.rejects(create({ maxStretch: 0.05, implicit: invalid }), RangeError);
    }
    for (const bad of [
        { nodes: [] }, { nodes: new Array(100001) }, { nodes: [anchor, anchor] },
        { nodes: [anchor, { ...tip, volume: 0 }] },
        { nodes: [anchor, { ...tip, fixed: 1 }] }, { gravity: [0, 0, Infinity] },
        { young: 0 }, { density: -1 }, { horizon: 0 }, { damping: -1 }, { maxStretch: -1 },
    ]) await assert.rejects(create(bad), RangeError);
}

{
    const anchor = { position: [0, 0, 0], fixed: true };
    const tip = { position: [1, 0, 0], load: [1, 0, 0] };
    const bar = { a: 0, b: 1, area: 2, density: 1, young: 50, damping: 0.1 };
    const create = options => createTrussNetwork(module, {
        nodes: [anchor, tip], bars: [bar], gravity: [1, 0, 0], ...options,
    });
    const truss = await create({ hhtAlpha: -0.2 });
    // Each node carries half the bar's 2 kg, and gravity gives a bar no weight,
    // as in ChMesh. The persistent tip force supplies 1 N. A 4 N additional
    // load balances the 5 N axial force.
    truss.initialize();
    assert.deepEqual(truss.state().acceleration, new Float64Array([1, 0, 0]));
    const load = [4, 0, 0];
    truss.initialize({ displacement: [0.05, 0, 0], load });
    truss.step(0.01, load);
    assert.equal(truss.stepRamp(0.02, load), 1);
    near(truss.state().time, 0.03);
    near(truss.state().displacement[0], 0.05);
    const accepted = truss.bar(0);
    near(accepted.length, 1.05);
    near(accepted.restLength, 1);
    near(accepted.mass, 2);
    near(accepted.strain, 0.05);
    near(accepted.stress, 2.5);
    near(accepted.force, 5);
    assert.throws(() => truss.bar(1), RangeError);
    assert.throws(() => truss.step(0.01, [1]), RangeError);
    assert.throws(() => truss.initialize({ displacement: [-1, 0, 0] }), RangeError);
    assert.deepEqual(truss.bar(0), accepted);
    truss.step(0.01);
    assert.ok(truss.state().displacement[0] < 0.05);

    // Rotate the bar to +Y. At its rest length only axial damping contributes.
    truss.initialize({ displacement: [-1, 1, 0], velocity: [0, 0.25, 0] });
    near(truss.bar(0).force, 2.5);
    near(truss.bar(0).stress, 0);
    assert.deepEqual(truss.state().acceleration, new Float64Array([1, -2.5, 0]));

    // Free coordinates skip the middle support and follow node order.
    const two = await create({ nodes: [tip, anchor, { position: [0, 1, 0] }],
        bars: [bar, { ...bar, a: 1, b: 2 }], gravity: [0, 0, 0] });
    two.initialize({ load: [1, 2, 3, 4, 5, 6] });
    assert.deepEqual(two.state().acceleration, new Float64Array([2, 2, 3, 4, 5, 6]));
    for (const invalid of [
        { nodes: [anchor, anchor] }, { nodes: Array(86).fill(tip) }, { nodes: Array(4097).fill(anchor) },
        { bars: Array(4097).fill(bar) }, { bars: [{ ...bar, b: 2 }] }, { bars: [{ ...bar, area: 0 }] },
        { gravity: [0, NaN, 0] }, { hhtAlpha: 0.1 }, { maxIterations: 101 },
    ]) await assert.rejects(create(invalid), RangeError);
}

{
    const nodes = points.map((position, i) => ({ position, fixed: i !== 3 }));
    const solid = { ids: [0, 1, 2, 3], density: 24, young: 600, poisson: 0 };
    const bar = { a: 0, b: 3, area: 1, density: 2, young: 100 };
    const create = options => createSpatialNetwork(module, { nodes, tetrahedra: [solid], ...options });
    // Axial stiffness and lumped tip mass are 100 N/m and 1 kg for each
    // element. Exercise all three combinations with the same equilibrium.
    for (const [options, count] of [[{}, 1], [{ bars: [bar], tetrahedra: [] }, 1], [{ bars: [bar] }, 2]]) {
        const sim = await create(options);
        const load = [0, 0, count];
        sim.initialize({ load });
        near(sim.state().acceleration[2], 1);
        sim.initialize({ load, displacement: [0, 0, 0.01] });
        sim.step(0.01, load);
        near(sim.state().displacement[2], 0.01);
        if (options.bars) near(sim.bar(0).force, 1);
        else assert.throws(() => sim.bar(0), RangeError);
        if (options.tetrahedra) assert.throws(() => sim.solid(0), RangeError);
        else {
            const element = sim.solid(0);
            near(element.stress[2], 6);
            near(element.forces[3][2], -1);
            assert.deepEqual(element.dampingForces, Array(4).fill([0, 0, 0]));
            near(element.totalForces[3][2], -1);
            const before = sim.state();
            // A flat element has no rotation. An inverted one is valid, as in ChElementTetraCorot_4.
            assert.throws(() => sim.initialize({ displacement: [0, 0, -1] }), RangeError);
            assert.deepEqual(sim.state(), before);
        }
    }

    // A 1% stretch along local Z rotates to world X. Opposite internal
    // forces act on the origin and apex, with transverse nodes unloaded.
    const free = await create({ nodes: points.map(position => ({ position })) });
    free.initialize({ displacement: [0, 0, 0, -1, 0, -1, 0, 0, 0, 1.01, 0, -1] });
    const { strain, stress, forces, strainEnergyDensity } = free.solid(0);
    near(strainEnergyDensity, 0.03);
    assert.equal(strain.length, 6);
    assert.equal(stress.length, 6);
    for (let i = 0; i < 6; i++) {
        near(strain[i], i === 2 ? 0.01 : 0);
        near(stress[i], i === 2 ? 6 : 0);
    }
    assert.equal(forces.length, 4);
    for (const [i, force] of forces.entries()) {
        assert.equal(force.length, 3);
        near(force[0], [1, 0, 0, -1][i]);
        near(force[1], 0);
        near(force[2], 0);
    }
    // Symmetric shear gives engineering strain 0.02 and shear stress 6 Pa.
    free.initialize({ displacement: [0, 0, 0, 0, 0.01, 0, 0.01, 0, 0, 0, 0, 0] });
    near(free.solid(0).strainEnergyDensity, 0.06);

    // Each free tip has m = 1 kg and k = 100 N/m. Give the second element
    // Rayleigh damping c = 2m + 0.03k = 5 N s/m, leaving the first undamped.
    const damped = await create({
        nodes: [...nodes, ...nodes.map(({ position: [x, y, z], fixed }) => ({ position: [x + 2, y, z], fixed }))],
        tetrahedra: [solid, { ...solid, ids: [4, 5, 6, 7], alpha: 2, beta: 0.03 }],
    });
    damped.initialize({ displacement: [0, 0, 0.01, 0, 0, 0.01], velocity: [0, 0, 1, 0, 0, 1] });
    const first = damped.solid(0), second = damped.solid(1);
    near(first.dampingForces[3][2], 0);
    near(first.totalForces[3][2], -1);
    near(second.forces[3][2], -1);
    near(second.dampingForces[3][2], -5);
    near(second.dampingForces[0][2], 3);
    near(second.totalForces[3][2], -6);
    near(second.strainEnergyDensity, first.strainEnergyDensity);
    near(damped.state().acceleration[5], -6);
    damped.step(0.01);
    const current = damped.state();
    near(current.acceleration[5], -100 * current.displacement[5] - 5 * current.velocity[5]);
    near(damped.solid(1).totalForces[3][2], current.acceleration[5]);
    assert.ok(current.velocity[5] < current.velocity[2]);

    // A bar and a damped plastic solid share the apex. At dt=0.2, a
    // Newmark step from rest to z=0.02 gives v=0.2 and a=2. The applied
    // force balances inertia (4), bar (2), solid (8/6) and damping (1).
    const yielding = { ...solid, elasticYield: 0.01, alpha: 2, beta: 0.03 };
    const mixed = await create({
        nodes: [...nodes, ...nodes.map(({ position: [x, y, z], fixed }) => ({ position: [x + 2, y, z], fixed }))],
        tetrahedra: [{ ...solid, ids: [4, 5, 6, 7] }, yielding], bars: [bar],
    });
    mixed.step(0.2, [0, 0, 25 / 3, 0, 0, 4]);
    const yielded = mixed.solid(1);
    assert.equal(mixed.solid(0).material, undefined);
    near(mixed.solid(0).stress[2], 12);
    near(mixed.bar(0).force, 2);
    near(yielded.strain[2], 0.02);
    near(yielded.stress[2], 8);
    near(yielded.forces[3][2], -8 / 6);
    near(yielded.dampingForces[3][2], -1);
    near(yielded.material.plastic[2], 0.02 / 3);
    near(yielded.material.equivalentStress, 6);
    near(yielded.strainEnergyDensity, yielded.material.elasticEnergy);
    const reference = await createVonMises(module, yielding);
    const expected = reference.update(yielded.strain);
    near(yielded.material.dissipated, expected.dissipated);
    near(yielded.strainEnergyDensity, expected.elasticEnergy);
    assert.equal(yielded.material.tangent.length, 36);

    // Unload to z=0.01 without further flow. The permanent strain persists
    // across accepted steps but reinitialization starts a fresh history.
    mixed.step(0.2, [0, 0, -85 / 6, 0, 0, 0]);
    const unloaded = mixed.solid(1);
    near(unloaded.strain[2], 0.01);
    near(unloaded.material.plastic[2], yielded.material.plastic[2]);
    near(unloaded.material.dissipated, yielded.material.dissipated);
    near(unloaded.material.equivalentStress, 0);
    mixed.initialize();
    const reset = mixed.solid(1).material;
    near(reset.dissipated, 0);
    near(reset.plastic[2], 0);
    near(reset.equivalentStress, 0);
    near(yielded.material.dissipated, 0.04);
    for (const elasticYield of [0, -1, NaN, Infinity, null]) {
        await assert.rejects(create({ tetrahedra: [{ ...solid, elasticYield }] }), RangeError);
    }

    // A single network can use all three laws. Distinguish the cone slope
    // from the outer Rayleigh alpha by prescribing a nonzero apex velocity.
    const cone = { intercept: 5, alpha: 0.1, dilatancy: 0.04 };
    const materials = await create({
        nodes: [0, 2, 4].flatMap(dx => nodes.map(({ position: [x, y, z], fixed }) =>
            ({ position: [x + dx, y, z], fixed }))),
        tetrahedra: [
            solid,
            { ...solid, ids: [4, 5, 6, 7], alpha: 2, beta: 0.03, druckerPrager: cone },
            { ...yielding, ids: [8, 9, 10, 11] },
        ],
    });
    materials.initialize({ displacement: [0, 0, 0.02, 0, 0, 0.02, 0, 0, 0.02],
        velocity: [0, 0, 0, 0, 0, 0.2, 0, 0, 0] });
    near(materials.solid(0).stress[2], 12);
    assert.equal(materials.solid(0).material, undefined);
    near(materials.solid(2).stress[2], 8);
    const dp = materials.solid(1);
    const point = await createDruckerPrager(module, { ...solid, ...cone });
    const response = point.update(dp.strain);
    near(dp.strain[2], 0.02);
    near(dp.stress[2], response.stress[2]);
    near(dp.forces[3][2], -response.stress[2] / 6);
    near(dp.dampingForces[3][2], -1);
    near(dp.material.plastic[2], response.plastic[2]);
    near(dp.strainEnergyDensity, response.elasticEnergy);
    near(dp.material.dissipated, response.dissipated);
    assert.ok(dp.material.dissipated > 0);
    assert.equal(dp.material.tangent.length, 36);
    materials.step(0.001);
    const advanced = materials.solid(1);
    near(advanced.material.dissipated, point.update(advanced.strain).dissipated);
    materials.initialize();
    near(materials.solid(1).material.dissipated, 0);
    const defaultFlow = await create({ tetrahedra: [{ ...solid, druckerPrager: { intercept: 5, alpha: 0.1 } }] });
    assert.equal(defaultFlow.solid(0).material.dissipated, 0);
    await assert.rejects(create({ tetrahedra: [{ ...yielding, druckerPrager: cone }] }), RangeError);
    for (const druckerPrager of [null, {}, { intercept: 0, alpha: 0 }, { ...cone, alpha: NaN },
        { ...cone, dilatancy: 0.2 }, { ...cone, intercept: -1 }, { cohesion: 2, phi: 0.2 }]) {
        await assert.rejects(create({ tetrahedra: [{ ...solid, druckerPrager }] }), RangeError);
    }
    for (const bad of [
        { tetrahedra: [] }, { tetrahedra: [null] }, { tetrahedra: [{ ...solid, ids: [0, 1, 2, 4] }] },
        { tetrahedra: [{ ...solid, alpha: -1 }] }, { tetrahedra: [{ ...solid, beta: -0.1 }] },
        { tetrahedra: [{ ...solid, alpha: NaN }] }, { tetrahedra: [{ ...solid, beta: Infinity }] },
        { tetrahedra: [{ ...solid, poisson: 0.5 }] }, { bars: [bar], tetrahedra: Array(4096).fill(solid) },
    ]) await assert.rejects(create(bad), RangeError);
}

{
    const grounded = [{ a: 0, stiffness: 4, cubic: 8, damping: 1 }];
    const create = options => createSpringNetwork(module, { masses: [1], springs: grounded, ...options });
    const sim = await create();
    const rest = sim.state();
    // From rest, a unit Newmark step gives x=a/4, v=a/2. The exact
    // endpoint (x,v,a)=(0.5,1,2) satisfies a + v + 4x + 8x³ = 6.
    sim.step(1, [6]);
    const end = sim.state();
    assert.equal(end.time, 1);
    assert.ok(end.iterations > 1 && end.iterations <= 20 && end.residual <= 1e-10);
    near(end.displacement[0], 0.5);
    near(end.velocity[0], 1);
    near(end.acceleration[0], 2);
    assert.throws(() => sim.initialize({ displacement: [1e200] }), /numerical failure/);
    assert.throws(() => sim.initialize({ velocity: [NaN] }), RangeError);
    assert.throws(() => sim.step(1, new Array(1)), RangeError);
    assert.throws(() => sim.step(0), RangeError);
    assert.throws(() => sim.step(1, []), RangeError);
    assert.deepEqual(sim.state(), end);
    sim.initialize();
    assert.deepEqual(sim.state(), rest);

    const pair = await create({ masses: new Float64Array([2, 1]),
        springs: [{ a: 0, b: 1, stiffness: 8, cubic: 4, damping: 2 }] });
    pair.initialize({ displacement: [1, 0], velocity: [1, -1], load: [2, -2] });
    assert.deepEqual(pair.state().acceleration, new Float64Array([-7, 14]));
    pair.step(0.01);
    const { velocity } = pair.state();
    near(2 * velocity[0] + velocity[1], 1);

    const hht = await create({ springs: [{ a: 0, b: null, stiffness: 4 }], hhtAlpha: -1 / 3 });
    hht.step(0.5, [1]);
    near(hht.state().acceleration[0], 18 / 35);
    const limited = await create({ maxIterations: 1 });
    limited.step(0.1);
    const before = limited.state();
    assert.throws(() => limited.step(1, [6]), /did not converge/);
    assert.deepEqual(limited.state(), before);
    limited.step(0.001, [6]);
    near(limited.state().time, 0.101);
    assert.equal(limited.state().iterations, 1);
    assert.deepEqual(sim.state(), rest);
    for (const bad of [
        { masses: [] }, { masses: [0] }, { masses: [NaN] }, { masses: Array(257).fill(1) },
        { springs: [{ a: 1 }] }, { springs: [{ a: 0, b: 0 }] }, { springs: [{ a: 0, b: -1 }] },
        { springs: [{ a: 0, cubic: -1 }] }, { springs: [{ a: 0, damping: Infinity }] },
        { springs: Array(4097).fill(grounded[0]) }, { tolerance: 0 }, { maxIterations: 101 },
        { maxIterations: 1.5 }, { hhtAlpha: 0.1 }, { hhtAlpha: -0.34 },
    ]) await assert.rejects(create(bad), RangeError);
}

{
    const spring = await createSpringNetwork(module, {
        masses: [1], springs: [{ a: 0, cubic: 1 }], maxIterations: 1, tolerance: 1e-4,
    });
    const before = spring.state();
    assert.throws(() => spring.stepRamp(1, [1], 9), RangeError);
    assert.throws(() => spring.stepRamp(1, [1], 1), /did not converge/);
    assert.deepEqual(spring.state(), before);
    assert.ok(spring.stepRamp(1, [1]) > 2);
    assert.equal(spring.state().time, 1);
    assert.ok(spring.state().residual <= 1e-4);
}

{
    const nodes = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
        .map((position, i) => ({ position, fixed: i !== 3 }));
    const tetrahedra = [{ ids: [0, 1, 2, 3], young: 1000, poisson: 0.25, density: 10 }];
    const model = await createDynamics(module, { nodes, tetrahedra, modes: 3 });
    // One free corner. Consistent diagonal mass is density * volume / 10.
    // Two transverse modes see shear modulus 400, the axial mode sees 1200.
    assert.equal(model.dofs, 3);
    for (const [i, modulus] of [400, 400, 1200].entries()) {
        near(model.modes[i].frequency, Math.sqrt(modulus) / (2 * Math.PI));
    }
    assert.throws(() => model.step());
    assert.throws(() => model.state());
    const load = [1, -2, 3];
    const run = retain => {
        model.initialize({ dt: 0.001, alpha: 0.2, beta: 0.001, load, retain });
        near(model.state().acceleration[0], 6);
        for (let i = 0; i < 80; i++) model.step(load);
        return model.state();
    };
    const full = run(0), projected = run(3);
    for (const field of ["displacement", "velocity", "acceleration"]) {
        projected[field].forEach((value, i) => near(value, full[field][i]));
    }
    assert.throws(() => model.initialize({ dt: -1 }));
    assert.throws(() => model.step([1, NaN, 2]));
    assert.deepEqual(model.state(), projected);

    // The two retained transverse modes span the XY plane. Test HHT with a
    // load pulse so both the current and previous forces enter equilibrium.
    for (const retain of [0, 2]) {
        const dt = 0.05, rest = [0, 0, 0], pulse = [1, 0, 0];
        const start = { dt, retain, load: rest };
        model.initialize(start);
        model.step(pulse);
        const newmark = model.state();
        near(newmark.acceleration[0], 6 / (1 + 400 * dt * dt / 4));
        model.initialize({ ...start, hhtAlpha: 0 });
        model.step(pulse);
        assert.deepEqual(model.state(), newmark);

        model.initialize({ ...start, hhtAlpha: -1 / 3 });
        model.step(pulse);
        const peak = model.state();
        // At alpha = -1/3, beta = 4/9 and gamma = 5/6.
        const a = (2 / 3) * 6 / (1 + (2 / 3) * 400 * dt * dt * (4 / 9));
        near(peak.time, dt);
        near(peak.acceleration[0], a);
        near(peak.velocity[0], (5 / 6) * dt * a);
        near(peak.displacement[0], (4 / 9) * dt * dt * a);
        for (const hhtAlpha of [-1 / 3 - 1e-12, 1e-12, NaN, Infinity, "-0.2", null]) {
            assert.throws(() => model.initialize({ ...start, hhtAlpha }), RangeError);
        }
        assert.throws(() => model.initialize({ ...start, hhtAlpha: -0.2, dt: 0 }), RangeError);
        assert.throws(() => model.step([Number.MAX_VALUE, 0, 0]), RangeError);
        assert.deepEqual(model.state(), peak);
        model.step(rest);
        const next = model.state();
        near(next.time, 2 * dt);
        near(next.acceleration[0] + 400 * (2 * next.displacement[0] + peak.displacement[0]) / 3, 6 / 3);
    }
    await assert.rejects(createDynamics(module, { nodes, tetrahedra, modes: 4 }));
}

{
    const ids = [0, 1, 2, 3, 4, 5];
    const part = x => ({
        nodes: [{ position: [x, 0, 0], fixed: true }, { position: [0, 0, 0] }],
        beams: [{ a: 0, b: 1, up: [0, 1, 0], ea: 100, gj: 10, eiy: 5, eiz: 5,
            massPerLength: 3, polarInertiaPerLength: 0.1 }],
        boundary: ids, connect: ids,
    });
    const model = await createAssembly(module, { parts: [part(-1), part(1)], modes: 6 });
    assert.equal(model.dofs, 6);
    const force = [1, 0, 0, 0, 0, 0];
    const load = model.projectLoad([force, force]);
    near(load[0], 2);
    const equilibrium = model.harmonic(0, { load });
    near(equilibrium.real[0], 0.01);
    near(equilibrium.imaginary[0], 0);
    const resonance = 10 / (2 * Math.PI);
    assert.throws(() => model.harmonic(resonance, { load }));
    const response = model.harmonic(resonance, { load, alpha: 1 });
    near(response.imaginary[0], -0.1);
    model.initialize({ dt: 0.01, load, displacement: equilibrium.real });
    model.step(load);
    const [first, second] = model.expand(model.state().displacement);
    near(first[0], 0.01);
    assert.deepEqual(first, second);
    assert.throws(() => model.expand(force.slice(1)));
    assert.throws(() => model.projectLoad([force]));
    // Free axial vibration at 10 rad/s. Newmark conserves mechanical energy
    // and HHT dissipates it for this coarse step without Rayleigh damping.
    const axialEnergy = hhtAlpha => {
        const rest = new Float64Array(6);
        model.initialize({ dt: 0.2, displacement: equilibrium.real, load: rest, hhtAlpha });
        for (let i = 0; i < 20; i++) model.step(rest);
        const { time, displacement, velocity } = model.state();
        near(time, 4);
        const [left, right] = model.expand(displacement);
        assert.deepEqual(left, right);
        return velocity[0] ** 2 + 100 * displacement[0] ** 2;
    };
    near(axialEnergy(0), 0.01);
    const damped = axialEnergy(-0.2);
    assert.ok(damped > 0 && damped < 0.005);
    const last = model.state();
    assert.throws(() => model.initialize({ dt: 0.2, hhtAlpha: -0.4 }), RangeError);
    assert.deepEqual(model.state(), last);
    await assert.rejects(createAssembly(module, { parts: [{...part(1), connect: [0, 1, 2, 3, 4, 4]}] }));
    await assert.rejects(createAssembly(module, { parts: [{...part(1), boundary: [0, 1, 2, 3, 4, 6]}] }));
}

{
    const input = "*Node\n10,0,0,0\n20,1,0,0\n30,0,1,0\n40,0,0,1\n" +
        "*Element,type=C3D4\n90,10,20,30,40\n*Nset,nset=base,generate\n10,30,10\n";
    const grid = await parseMesh(module, "abaqus", input);
    assert.deepEqual(grid.sets.get("BASE"), [0, 1, 2]);
    assert.deepEqual(grid.tetrahedra, [[0, 1, 2, 3]]);
    // The free apex has axial stiffness E/6 = 10 and consistent mass rho/60 = 2.
    // At omega = 2, the dynamic stiffness is 2 + 2i.
    const tip = grid.points.map((_, i) => [0, 0, i === 3 ? 4 : 0]);
    const harmonic = options => grid.solveHarmonic({
        young: 60, poisson: 0, density: 120, frequency: 1 / Math.PI, alpha: 0.25, beta: 0.05,
        fixed: grid.sets.get("BASE"), loads: tip, ...options,
    });
    const response = harmonic();
    for (const part of [response.real, response.imaginary]) {
        assert.equal(part.length, 4);
        assert.deepEqual(part.slice(0, 3), Array(3).fill([0, 0, 0]));
        near(part[3][0], 0);
        near(part[3][1], 0);
    }
    near(response.real[3][2], 1);
    near(response.imaginary[3][2], -1);
    const complex = harmonic({ imaginaryLoads: tip });
    near(complex.real[3][2], 2);
    near(complex.imaginary[3][2], 0);
    assert.throws(() => harmonic({ maxEntries: 1 }), /StorageLimit/);
    for (const bad of [
        { fixed: [] }, { fixed: [4] }, { loads: tip.slice(1) }, { imaginaryLoads: [] },
        { imaginaryLoads: [...tip.slice(0, 3), [1, NaN, 2]] }, { density: 0 }, { poisson: 0.5 },
        { frequency: -1 }, { alpha: -1 }, { beta: Infinity }, { maxEntries: 1000001 },
    ]) assert.throws(() => harmonic(bad), RangeError);
    near(harmonic({ frequency: 0 }).real[3][2], 0.4);
    const faces = grid.boundary();
    assert.equal(faces.length, 4);
    const base = faces.filter(face => !face.includes(3));
    const prescribed = new Map([[0, 0], [1, 0], [2, 0], [3, 3]]);
    const field = grid.solveField({ coefficient: 2, prescribed });
    near(field.energy, 1.5);
    near(field.reactions[3], 1);
    near(grid.gradients(field.values)[0][2], 3);
    assert.match(grid.fieldVtk(field.values, "V", "E"), /VECTORS E double\s+-?0 -?0 -3/);
    assert.throws(() => grid.solveField({ coefficient: 1 }));
    const sources = grid.surfaceFlux(base, 6);
    near(sources.reduce((x, y) => x + y), 3);
    const previous = new Float64Array(4).fill(12);
    const step = { coefficient: 1, capacity: 2, previous, sources };
    assert.throws(() => grid.solveField({ ...step, dt: 0 }));
    const heated = grid.solveField({ ...step, dt: 1 });
    near(heated.values.reduce((x, y) => x + y) / 4, 21);
    near(previous[0], 12);
    near(grid.solveField({ coefficient: 1, prescribed }).energy, 0.75);
    near(field.energy, 1.5);
    near(field.values[3], 3);
    const loads = grid.pressureLoad(base, 6);
    near(loads[0][2], 1);
    assert.throws(() => grid.pressureLoad([[0, 1, 4]], 1));
    assert.throws(() => grid.vtk({ scalar: { name: "bad name", values: [0, 0, 0, 0] } }));
    assert.match(grid.vtk({ displacement: loads }), /VECTORS displacement double/);
    assert.match(grid.vtk(), /CELL_TYPES 1\s+10/);
    await assert.rejects(parseMesh(module, "abaqus", input.replace("40,0,0,1", "40,0,0,0")), /degenerate/);
    const plate = await parseMesh(module, "medit",
        "MeshVersionFormatted 2 Dimension 2 Vertices 4 0 0 1 1 0 1 1 1 2 0 1 2 Quadrilaterals 1 1 2 3 4 7 End");
    assert.deepEqual(plate.sets.get("quadrilateral:7"), [0, 1, 2, 3]);
    const force = plate.pressureLoad(plate.triangles, 12);
    near(force.reduce((sum, f) => sum + f[2], 0), -12);
    await assert.rejects(parseMesh(module, "tetgen", "4 3 0 0\n1 0 0 0\n1 0 0 0", "0 4 0"), /line 3/);
}

{
    const input = `*NODE
1,0,0,0
2,1,0,0
3,0,1,0
4,0,0,1
5,0.5,0,-0.02
6,0.5,0.5,0
7,0,0.5,0
8,0,0,0.5
9,0.5,0,0.5
10,0,0.5,0.5
*ELEMENT,TYPE=C3D10
1,1,2,3,4,5,6,7,8,9,10`;
    const curved = await parseMesh(module, "abaqus10", input);
    const straight = await parseMesh(module, "abaqus10-straight", input);
    near(curved.points[4][2], -0.02);
    near(straight.points[4][2], 0);
    assert.deepEqual(curved.tetrahedra, straight.tetrahedra);
    assert.equal(curved.boundary().length, 4);
    assert.equal(curved.boundary()[0].length, 6);
    assert.match(curved.vtk(), /CELL_TYPES 1\s+24/);
    const material = { density: 1, young: 1000, poisson: 0 };
    const fixed = [0, 1, 2, 4, 5, 6];
    const loads = curved.points.map((_, i) => i === 3 ? [1, -2, 3] : [0, 0, 0]);
    const steady = curved.solveStatic({ ...material, fixed, loads, tolerance: 1e-12 });
    const atRest = curved.solveHarmonic({ ...material, fixed, loads, frequency: 0 });
    assert.equal(atRest.real.length, 10);
    for (let i = 0; i < 10; i++) {
        for (let j = 0; j < 3; j++) {
            near(atRest.real[i][j], steady[i][j]);
            near(atRest.imaginary[i][j], 0);
        }
    }
    const nodes = curved.points.map(position => ({ position }));
    const tetrahedra = [{ ids: curved.tetrahedra[0], ...material }];
    const model = await createDynamics(module, { nodes, tetrahedra });
    const u = curved.points.flatMap(([x]) => [x * 0.01, 0, 0]);
    for (const bary of [[0.25, 0.25, 0.25, 0.25], [0, 0, 1, 0]]) {
        const stress = model.stress(0, u, bary);
        near(stress[0], 10);
        for (const v of stress.slice(1)) near(v, 0);
    }
    assert.throws(() => model.stress(0, u, [1, 1, 1, 1]));
    await assert.rejects(createDynamics(module, { nodes, tetrahedra: [...tetrahedra, { ids: [0, 1, 2, 3], ...material }] }));
    const folded = await parseMesh(module, "abaqus10", input.replace("0.5,0,-0.02", "0.5,0,1"));
    await assert.rejects(createDynamics(module, { nodes: folded.points.map(position => ({ position })), tetrahedra }));
}
{
    const config = {
        seed: 123, gravity: [0, 0, 0], rate: 100,
        source: { shape: "disk", radius: 0.25 }, uniformRotation: true,
        velocity: { direction: [0, 0, -1], speed: [1, 2] }, jitter: true,
    };
    const a = await createEmitter(module, config);
    const b = await createEmitter(bytes, config);
    // An over-capacity batch must roll back the credit and random stream.
    assert.throws(() => a.step(25));
    assert.deepEqual(a.step(0.01), b.step(0.01));
    await assert.rejects(createEmitter(module, { rotation: [0, 0, 0, 0] }));
    await assert.rejects(createEmitter(module, { families: [] }));
    const stream = await createEmitter(module, {
        gravity: [0, 0, 0], rateMode: "mass", rate: 1, massLimit: 0.5,
        families: [{ shape: "box", size: [1, 1, 1], density: 1 }],
        rotation: [0, 0, 0, 1], velocity: [-1, 0, 0], ownerVelocity: [1, 0, 0],
        trigger: { shape: "outsideBox", size: [1, 1, 1], remove: true },
    });
    const first = stream.step(0.125);
    assert.equal(first.particles.length, 1);
    near(first.particles[0].position[0], 0.25);
    assert.deepEqual(first.particles[0].size, [1, 1, 1]);
    const last = stream.step(2);
    assert.equal(last.totalCount, 1);
    assert.equal(last.eventCount, 1);
    near(last.eventMass, 1);
    assert.equal(last.particles.length, 0);
    near(first.particles[0].position[0], 0.25);
}
{
    const family = { shape: "cylinder", radius: 0.1, height: 0.8, density: 100, scale: [2, 2] };
    const emitter = await createEmitter(module, { families: [family], rate: 10 });
    const { totalMass, particles: [particle] } = emitter.step(0.1);
    assert.equal(particle.shape, "cylinder");
    near(particle.radius, 0.2);
    near(particle.height, 1.6);
    near(particle.mass, 100 * Math.PI * 0.2 ** 2 * 1.6);
    near(totalMass, particle.mass);
    for (const invalid of [{ height: 0 }, { height: -1 }, { height: Infinity }, { height: undefined },
        { radius: 0 }, { scale: [1, 1e70] }]) {
        await assert.rejects(createEmitter(module, { families: [{ ...family, ...invalid }] }), RangeError);
    }
    // The shared snapshot layout must still distinguish a zero-length capsule.
    const capsule = await createEmitter(module, { families: [{ ...family, shape: "capsule", height: 0 }] });
    const [rounded] = capsule.step(1).particles;
    assert.equal(rounded.shape, "capsule");
    near(rounded.height, 0);
}
{
    const origin = [0, 0, 0], x = [1, 0, 0], y = [0, 1, 0], z = [0, 0, 1];
    const initial = [1, 2, 3];
    for (const [method, args, position, linear, spin] of [
        ["addPointLine", [origin, z], origin, [0, 0, 3], initial],
        ["addPointPlane", [origin, z], origin, [1, 2, 0], initial],
        ["addCylindrical", [origin, z], origin, [0, 0, 3], [0, 0, 3]],
        ["addPlanar", [origin, z], origin, [1, 2, 0], [0, 0, 3]],
        ["addRevolutePrismatic", [origin, z, x], origin, [0, 0, 3], [1, 0, 0]],
        ["addUniversal", [origin, x, y], origin, origin, [1, 2, 0]],
        ["addRevoluteSpherical", [origin, z, x], x, [0, 2, 0], initial],
    ]) {
        const world = await createSystem(module);
        world.setSpringDamper();
        world.setJointSolver("psor");
        const a = world.addBody({ fixed: true });
        const b = world.addBody({ position });
        assert.throws(() => world[method](a, b, origin, origin, x));
        assert.throws(() => world[method](a, a, ...args));
        world[method](a, b, ...args);
        world.setVelocity(b, initial);
        world.setAngularVelocity(b, initial);
        world.step(0.001);
        world.state(b).velocity.forEach((v, j) => near(v, linear[j]));
        world.state(b).angularVelocity.forEach((v, j) => near(v, spin[j]));
        const copy = await createSystem(module);
        copy.setSpringDamper();
        copy.setJointSolver("psor");
        copy.restore(world.checkpoint());
        for (let j = 0; j < 20; ++j) {
            world.step(0.001);
            copy.step(0.001);
        }
        assert.deepEqual(world.state(b), copy.state(b), method);
    }
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const a = world.addBody(), b = world.addBody();
    const torque = [0, 0, 2];
    assert.throws(() => world.addLoad(a, { torque, reaction: a }));
    assert.throws(() => world.addLoad(a, { torque, force: [1, 2, 3] }));
    assert.throws(() => world.addLoad(a, { torque, modulation: { type: "ramp", slope: NaN } }));
    assert.throws(() => world.addBushing(a, b, { yieldForce: [1, 1, 1] }));
    world.addLoad(a, { torque, reaction: b, modulation: {
        type: "sineStep", start: 0, end: 0.2, from: 0, to: 1,
    } });
    world.step(0.1);
    near(world.state(a).angularVelocity[2], 0);
    world.step(0.1);
    near(world.state(a).angularVelocity[2], 0.1);
    near(world.state(b).angularVelocity[2], -0.1);
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    const mass = world.addBody(), base = world.addBody({ fixed: true });
    const mount = world.addBushing(mass, base, {
        neutralPosition: [0.2, 0, 0], stiffness: [100, 100, 100, 0, 0, 0],
        yieldForce: [5, 5, 5],
    });
    const start = world.bushingState(mount);
    near(start.wrench[0], 5);
    near(world.bushingState(mount).plastic[0], 0);
    world.addLoad(mass, { force: [1, 0, 0], modulation: { type: "ramp", intercept: 1, slope: 2 } });
    world.step(0.01);
    near(world.state(mass).velocity[0], -0.04);
    near(world.bushingState(mount).plastic[0], 0.15);
    near(start.plastic[0], 0);
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setJointSolver("psor");
    copy.restore(world.checkpoint());
    for (let i = 0; i < 20; ++i) {
        world.step(0.01);
        copy.step(0.01);
    }
    assert.deepEqual(copy.bushingState(mount), world.bushingState(mount));
    assert.deepEqual(copy.state(mass), world.state(mass));
    const stiffness = new Float64Array(36);
    stiffness[6] = 4;
    const coupled = world.addBushing(mass, base, { stiffness, neutralPosition: [0.5, 0, 0] });
    near(world.bushingState(coupled).wrench[1], 2);
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    const cylinder = [0.1, 0.8];
    const empty = world.checkpoint();
    for (const args of [
        { cylinder: null }, { cylinder: [1] }, { cylinder: [1, 2, 3] },
        { cylinder: [0, 1] }, { cylinder: [1, 0] }, { cylinder: [1, -1] },
        { cylinder: [NaN, 1] }, { cylinder: [1, Infinity] }, { cylinder: [1e300, 1] },
        { cylinder, mass: 0 }, { cylinder, fixed: 1 }, { cylinder, radius: 1 },
        { cylinder, box: [1, 1, 1] }, { cylinder, capsule: [0.1, 0.8] },
    ]) {
        assert.throws(() => world.addBody(args), RangeError);
        assert.deepEqual(world.checkpoint(), empty);
    }
    const id = world.addBody({ mass: 6, cylinder: new Float64Array(cylinder), position: [2, 0, 0] });
    assert.equal(id, 0);
    const { inertia } = world.massProperties();
    near(inertia[0][0], 6 * (3 * 0.1 ** 2 + 0.8 ** 2) / 12);
    near(inertia[1][1], inertia[0][0]);
    near(inertia[2][2], 6 * 0.1 ** 2 / 2);
    near(world.scan().hit(0).range, 1.9);
    assert.equal(world.scan({ position: [0, 0, 0.45] }).hit(0), null);

    // The cap stays flat away from its center, even after a checkpoint.
    world.setOrientation(id, [Math.SQRT1_2, 0, Math.SQRT1_2, 0]);
    const saved = world.checkpoint();
    world.reset();
    world.setSpringDamper();
    world.restore(saved);
    const cap = world.surfaceCamera({ position: [0, 0.06, 0], labels: [[7, 9]] });
    near(cap.depth(0), 1.6);
    near(cap.normal(0)[0], -1);
    assert.deepEqual(cap.label(0), [7, 9]);
    near(world.radar().hit(0).range, 1.6);
    assert.deepEqual(world.checkpoint(), saved);

    // Place three different shapes 1 cm into the same flat cap.
    for (const [shape, z] of [[{ cylinder }, 0.79], [{ capsule: [0.1, 0.8] }, 0.89],
        [{ box: [0.4, 0.4, 0.2] }, 0.49]]) {
        world.reset();
        world.setSpringDamper();
        world.setJointSolver("psor");
        // The analytic depths of the penalty law, not the Bullet margins of NSC.
        world.setSpringDamper();
        world.addBody({ cylinder, fixed: true });
        world.addBody({ ...shape, position: [0, 0, z] });
        const hits = world.contacts();
        assert.ok(hits.length > 0);
        for (const hit of hits) {
            near(hit.depth, -0.01);
            near(Math.abs(hit.normal[2]), 1);
            near(hit.pointA[2], hit.a === 0 ? 0.4 : 0.39);
        }
    }

    // The finite side wall produces an off-center impulse in either insertion order.
    for (const reverse of [false, true]) {
        world.reset();
        world.setSpringDamper();
        const pair = [{ cylinder }, { radius: 0.1, position: [0.19, 0, 0.3] }];
        if (reverse) pair.reverse();
        for (const body of pair) world.addBody(body);
        const [hit] = world.contacts();
        near(hit.depth, -0.01);
        near(hit.effectiveRadius, 0.05);
        world.step(0.001);
        const state = world.state(Number(reverse));
        near(state.velocity[0], -0.1);
        near(state.angularVelocity[1], -0.03 / (inertia[1][1] / 6));
    }
}
{
    // Reconstruct the flat cap and contact settings from a coupled checkpoint.
    const sim = await createShaftCoupledSystem(module);
    const { world } = sim;
    world.setSpringDamper();
    world.setJointSolver("psor");
    // The analytic cap point of the projected solver, not the Bullet margins of ChSolverPSOR contacts.
    world.setJointSolver("psor");
    const base = world.addBody({ cylinder: [0.3, 1], fixed: true });
    const ball = world.addBody({ radius: 0.1, position: [0.18, 0, 0.59] });
    world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
    world.setVelocity(ball, [0, 0, -2]);
    const replay = await createShaftCoupledSystem(module);
    replay.restore(sim.checkpoint());
    for (const scene of [sim, replay]) {
        const [hit] = scene.world.contacts();
        assert.deepEqual([hit.a, hit.b], [base, ball]);
        near(hit.normal[2], 1);
        near(hit.pointA[2], 0.5);
        near(hit.pointB[2], 0.49);
        near(hit.effectiveRadius, 0.1);
        scene.step(0.001);
        near(scene.world.state(ball).velocity[2], 1);
    }
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const capsule = [0.1, 0.8];
    for (const args of [{ capsule: [-1, 1] }, { capsule: [1, -1] }, { capsule: [1] },
        { capsule, radius: 1 }, { capsule, box: [1, 1, 1] }]) {
        assert.throws(() => world.addBody(args));
    }
    const id = world.addBody({ capsule, position: [2, 0, 0] });
    assert.equal(id, 0);
    near(world.scan().hit(0).range, 1.9);
    world.setOrientation(id, [Math.SQRT1_2, 0, Math.SQRT1_2, 0]);
    near(world.scan().hit(0).range, 1.5);
    const saved = world.checkpoint();
    world.reset();
    world.restore(saved);
    near(world.scan().hit(0).range, 1.5);
    // Two parallel witnesses produce a centered separating impulse.
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.addBody({ capsule });
    world.addBody({ capsule, position: [0.19, 0, 0] });
    world.step(0.001);
    near(world.state(0).velocity[0], -0.2);
    near(world.state(1).velocity[0], 0.2);
    near(world.state(0).angularVelocity[1], 0);
    // A side impact above the center must also turn the capsule.
    for (const reverse of [false, true]) {
        world.reset();
        world.setSpringDamper();
        world.setJointSolver("psor");
        const pair = [{ capsule }, { radius: 0.1, position: [0.19, 0, 0.3] }];
        if (reverse) pair.reverse();
        for (const body of pair) world.addBody(body);
        world.step(0.001);
        const hit = world.state(Number(reverse));
        near(hit.velocity[0], -0.1);
        assert.ok(hit.angularVelocity[1] < 0);
    }
    const family = { shape: "capsule", radius: 0.1, height: 0.8, density: 100, scale: [2, 2] };
    const emitter = await createEmitter(module, { families: [family], rate: 10 });
    const [particle] = emitter.step(0.1).particles;
    assert.equal(particle.shape, "capsule");
    near(particle.radius, 0.2);
    near(particle.height, 1.6);
    near(particle.mass, 100 * Math.PI * 0.2 ** 2 * (1.6 + 4 * 0.2 / 3));
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const wall = world.addBody({ radius: 0.5, fixed: true });
    const ball = world.addBody({ radius: 0.5, position: [0.999, 0, 0] });
    world.setVelocity(ball, [-2, 0, 0]);
    const penalty = world.checkpoint();
    world.setNsc({ restitution: 0.75, friction: 0 });
    const saved = world.checkpoint();
    for (const bad of [{ friction: -1 }, { restitution: 1.1 }, { bounceThreshold: -1 },
        { recovery: 2 }, { maxRecoverySpeed: NaN }, false]) {
        assert.throws(() => world.setNsc(bad));
    }
    assert.deepEqual(world.checkpoint(), saved);
    world.setNsc(null);
    assert.deepEqual(world.checkpoint(), penalty);
    world.restore(saved);
    world.step(0.001);
    near(world.state(ball).velocity[0], 1.5);

    // An unlimited motor driving into the wall conflicts with nonpenetration.
    // A failed solve must leave the pending load and time available for retry.
    world.restore(saved);
    const motor = world.addLinearMotor(wall, ball, [0, 0, 0], [1, 0, 0], -1);
    world.applyForce(ball, [1, 0, 0]);
    const before = world.checkpoint();
    assert.throws(() => world.step(0.001));
    assert.deepEqual(world.checkpoint(), before);
    world.setMotorSpeed(motor, 2);
    world.step(0.001);
    near(world.state(ball).velocity[0], 2);
    near(world.driveReaction(motor), 3999);

    world.restore(penalty);
    world.setVelocity(ball, [0, 0, 0]);
    world.setNsc({ recovery: 1, maxRecoverySpeed: 0.2 });
    world.step(0.001);
    near(world.state(ball).velocity[0], 0.2);
}
{
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setSpringDamper();
    world.setJointSolver("psor");
    // Default materials and recovery. With the whole gap corrected, a resting face overlaps by about
    // 1e-12 m and a zero envelope drops the corners whose depth rounds to zero: the box then stands on
    // one edge. An envelope of 1e-6 m keeps all four corners, as the 0.03 m default of ChSystemNSC does.
    world.setNsc();
    const floor = world.addBody({ fixed: true, box: [12, 12, 1], position: [0, 0, -0.5] });
    world.setCollisionEnvelope(floor, 1e-6);
    for (let i = 0; i < 5; ++i)
        world.setCollisionEnvelope(world.addBody({ box: [1, 1, 1], position: [0, 0, i + 0.5] }), 1e-6);
    for (let i = 0; i < 100; ++i) world.step(0.002);
    for (let id = 1; id <= 5; ++id) {
        const { velocity, position } = world.state(id);
        assert.ok(Math.hypot(...velocity) < 1e-5);
        assert.ok(Math.abs(position[2] - (id - 0.5)) < 1e-5);
    }
}
for (const nsc of [false, true]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const floor = world.addBody({ fixed: true, box: [2, 2, 1], position: [2, 0, -0.5] });
    const ball = world.addBody({ radius: 0.1, position: [2.25, 0, 0.09] });
    const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
    for (const bad of [-1, 0.5, 2, 2 ** 32]) assert.throws(() => world.contactLoad(bad), RangeError);
    if (nsc) {
        world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
        world.setVelocity(ball, [0, 0, -2]);
    }
    assert.deepEqual(world.contactLoad(ball), zero);
    world.step(0.001);
    // A 3 N·s impulse over 1 ms, or a 10 kN/m spring compressed by 1 cm.
    const expected = nsc ? 3000 : 100;
    const load = world.contactLoad(floor);
    near(load.force[2], -expected);
    near(load.torque[1], 0.25 * expected);
    near(world.contactLoad(ball).force[2], expected);
    const saved = world.checkpoint();

    // Recomputing geometry and failing a trial step must preserve the committed load.
    world.setCollisionFilter(floor, 0, 0);
    assert.deepEqual(world.contacts(), []);
    assert.deepEqual(world.contactLoad(floor), load);
    world.applyForce(ball, [0, 0, Number.MAX_VALUE]);
    assert.throws(() => world.step(2), RangeError);
    assert.deepEqual(world.contactLoad(floor), load);
    world.restore(saved);
    assert.deepEqual(world.contactLoad(floor), zero);
    assert.deepEqual(world.checkpoint(), saved);
}
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setNsc({ friction: 1, recovery: 0, restitution: 1 });
    const floor = world.addBody({ fixed: true, box: [8, 8, 1], position: [0, 0, -0.5] });
    const ball = world.addBody({ radius: 0.5, position: [0, 0, 0.499] });
    const material = { friction: 0, restitution: 0.25, stiffness: 7000, damping: 5 };
    world.setMaterial(ball, material);
    world.setCollisionFilter(ball, 15, 1);
    world.setCollisionFilter(floor, 0, 0x8000);
    world.setVelocity(ball, [1, 0, -2]);
    const saved = world.checkpoint();
    const [hit] = world.contacts();
    assert.equal(hit.a, floor);
    assert.equal(hit.b, ball);
    near(hit.normal[2], 1);
    near(hit.depth, -0.001);
    near(hit.pointB[2] - hit.pointA[2], hit.depth);
    near(hit.effectiveRadius, 0.5);
    assert.deepEqual(world.checkpoint(), saved);
    for (const bad of [{ friction: -1 }, { restitution: 1.2 }, { damping: Infinity },
                       { stiffness: -1 }, { typo: 1 }]) {
        assert.throws(() => world.setMaterial(ball, bad));
    }
    assert.throws(() => world.setCollisionFilter(ball, 16, 0));
    assert.throws(() => world.setCollisionFilter(ball, 1, -1));
    assert.deepEqual(world.checkpoint(), saved);
    world.setCollisionFilter(floor, 0, 1);
    assert.deepEqual(world.contacts(), []);
    world.step(0.001);
    near(world.state(ball).velocity[2], -2);
    world.restore(saved);
    assert.deepEqual(world.surfaceSettings(ball), { family: 15, mask: 1, material });
    world.step(0.001);
    near(world.state(ball).velocity[2], 0.5);
    near(world.state(ball).velocity[0], 1);
    world.setMaterial(ball);
    world.setCollisionFilter(ball);
    assert.deepEqual(world.surfaceSettings(ball), { family: 0, mask: 65535, material: {} });
}
{
    const text = `<robot name="arm &amp; tool">
        <link name="tip"><inertial><mass value="2"/><origin xyz="1 0 0"/>
            <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="3"/>
        </inertial></link>
        <joint name="arm" type="revolute">
            <parent link="base"/><child link="tip"/><axis xyz="0 0 2"/>
            <limit lower="-2" upper="2" effort="10" velocity="3"/>
            <dynamics damping="0.5" friction="0.25"/>
        </joint>
        <link name="base"/>
    </robot>`;
    const model = await parseUrdf(module, text);
    assert.equal(model.name, "arm & tool");
    assert.equal(model.root, "base");
    assert.equal(model.links.get("tip").mass, 2);
    assert.deepEqual(model.joints.get("arm").limits, [-2, 2]);
    assert.deepEqual(model.joints.get("arm").axis, [0, 0, 1]);
    const first = model.forward();
    const q = new Map([["arm", Math.PI / 2]]);
    const second = model.forward(q, { position: [2, 3, 4] });
    near(second.com[0], 2);
    near(second.com[1], 4);
    near(second.inertia[0], 2);
    q.clear();
    // Izz + m*r² = 5. Reuse both poses and check world gravity along -Y.
    near(first.massMatrix()[0], 5);
    const gravity = [0, -10, 0], velocity = new Map([["arm", -2]]);
    const acceleration = new Map([["arm", 3]]);
    const effort = first.inverseDynamics({ velocity, acceleration, gravity });
    near(effort.get("arm"), 35);
    near(second.inverseDynamics({ gravity }).get("arm"), 0);
    near(first.accelerations({ velocity, effort, gravity }).get("arm"), 3);
    near(first.passiveEffort(velocity).get("arm"), 1.25);
    near(first.energy({ velocity, gravity }).kinetic, 10);
    near(second.energy({ gravity }).potential, 80);
    // Saturate at 10 N·m, subtract friction and solve damping at the new speed.
    const applied = new Map([["arm", 100]]);
    const next = first.step(0.1, { effort: applied });
    near(next.velocity.get("arm"), 0.975 / 5.05);
    near(next.position.get("arm"), 0.0975 / 5.05);
    const stop = model.forward(new Map([["arm", 1.99]])).step(0.1, { effort: applied });
    near(stop.position.get("arm"), 2);
    near(stop.velocity.get("arm"), 0.1);
    near(model.forward(stop.position).step(0.1, { velocity: stop.velocity, effort: applied }).velocity.get("arm"), 0);
    near(first.step(0.1, { effort: new Map([["arm", 0.2]]) }).velocity.get("arm"), 0);
    near(first.step(0.1, { velocity: new Map([["arm", -10]]) }).velocity.get("arm"), -3);
    for (const dt of [0, -1, NaN, Infinity, "1"]) assert.throws(() => first.step(dt));
    assert.throws(() => first.step(0.1, { effort: new Map([["missing", 1]]) }));
    assert.throws(() => first.energy({ gravity: [0, Infinity, 0] }));
    // The massless base leaves an unconstrained rotational degree of freedom.
    assert.throws(() => first.stepFloating(0.01), /singular/);
    const floating = await parseUrdf(module, text.replace('<link name="base"/>',
        `<link name="base"><inertial><mass value="3"/>
            <inertia ixx="2" ixy="0" ixz="0" iyy="2" iyz="0" izz="2"/>
        </inertial></link>`));
    const pose = floating.forward();
    const matrix = pose.floatingMassMatrix();
    assert.equal(matrix.length, 49);
    near(matrix[0], 5);
    near(matrix[48], 5);
    near(matrix[5 * 7 + 6], 5);
    const falling = pose.stepFloating(0.1, { linear: [1, 0, 0], gravity });
    near(falling.linear[1], -1);
    near(falling.root.position[0], 0.1);
    near(falling.root.position[1], -0.1);
    near(falling.root.rotation[0], 1);
    near(falling.velocity.get("arm"), 0);
    const spin = pose.stepFloating(0.01, { effort: applied, gravity: [0, 0, 0] });
    assert.ok(spin.angular[2] < 0 && spin.velocity.get("arm") > 0);
    near(5 * spin.linear[1] + 2 * (spin.angular[2] + spin.velocity.get("arm")), 0);
    assert.throws(() => pose.stepFloating(0.01, { angular: [0, 1, NaN] }));
    assert.throws(() => pose.stepFloating(0));
    near(first.passiveEffort().get("arm"), 0);
    assert.throws(() => first.accelerations({ effort: new Map([["missing", 1]]) }));
    assert.throws(() => first.inverseDynamics({ gravity: [0, NaN, 0] }));
    assert.throws(() => first.inverseDynamics({ velocity: new Map([["arm", Infinity]]) }));
    near(first.jacobian("tip", [1, 0, 0]).get("arm")[1], 1);
    near(second.jacobian("tip", [1, 0, 0]).get("arm")[0], -1);
    assert.throws(() => model.forward(new Map([["arm", 3]])));
    assert.throws(() => model.forward(new Map([["unknown", 0]])));
    assert.throws(() => first.jacobian("unknown"));
    await assert.rejects(parseUrdf(module, text.replace("revolute", "floating")), /unsupported/);
    await assert.rejects(parseUrdf(module, "<!DOCTYPE robot>" + text));
    const single = await parseUrdf(module, '<robot name="demo"><link name="α"/></robot>');
    assert.equal(single.forward().com, null);
    assert.equal(single.forward().massMatrix().length, 0);
    assert.equal(single.forward().step(0.01).position.size, 0);
    near(single.forward().energy().kinetic, 0);
    assert.equal(single.forward().accelerations().size, 0);
    assert.equal(single.forward().jacobian("α").size, 0);
}
{
    const xml = `<robot name="ball"><link name="body">
        <inertial><mass value="2"/>
        <inertia ixx="0.2" iyy="0.2" izz="0.2" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><geometry><sphere radius="0.5"/></geometry></collision>
        <collision><origin xyz="0 0 2"/><geometry><box size="1 2 3"/></geometry></collision>
        <collision><origin xyz="0 0 3"/><geometry><cylinder radius="1" length="2"/></geometry></collision>
        <collision><geometry><mesh filename="unused.obj"/></geometry></collision>
    </link></robot>`;
    const robot = await parseUrdf(module, xml);
    const shapes = robot.links.get("body").collisions;
    assert.deepEqual(shapes.map(s => s.kind), ["sphere", "box", "cylinder", "mesh"]);
    assert.deepEqual(shapes[1].size, [1, 2, 3]);
    assert.deepEqual(shapes[2].origin.position, [0, 0, 3]);
    assert.equal(shapes[2].length, 2);
    assert.equal(shapes[3].filename, "unused.obj");
    assert.equal(shapes[3].vertexCount, 0);
    const ground = { stiffness: 1000, damping: 10, friction: 0.5 };
    const pose = robot.forward(new Map(), { position: [0, 0, 0.49] });
    const linear = [1, 0, -1];
    const loads = pose.groundLoads({ ground, linear });
    assert.equal(loads.contacts, 1);
    near(loads.maxDepth, 0.01);
    near(loads.force[2], 20);
    near(loads.force[0], -10);
    near(loads.torque[1], 5);
    const next = pose.stepFloating(0.001, { ground, linear, gravity: [0, 0, 0] });
    near(next.linear[0], 0.995);
    near(next.linear[2], -0.99);
    near(next.angular[1], 0.025);
    near(pose.stepFloating(0.001, { linear, gravity: [0, 0, 0] }).linear[2], -1);
    assert.throws(() => pose.groundLoads({ ground: { stiffness: -1 } }));
    assert.throws(() => pose.stepFloating(0.1, { ground: { ...ground, slipSpeed: 0 } }));
    await assert.rejects(parseUrdf(module, xml.replace('radius="0.5"', 'radius="0"')));
}
{
    const key = "package://tool/é.OBJ";
    const xml = `<robot name="plate"><link name="base"/>
        <link name="pad">
            <collision><geometry><mesh filename="${key}" scale="-2 1 2"/></geometry></collision>
            <collision><origin xyz="0 0 2"/><geometry><mesh filename="${key}"/></geometry></collision>
        </link>
        <joint name="fixed" type="fixed"><parent link="base"/><child link="pad"/></joint>
    </robot>`;
    const obj = "v 0 0 -0.1\nv 1 0 -0.1\nv 0 1 -0.1\nv 0 0 -2\nf 1 2 3";
    const robot = await parseUrdf(module, xml, new Map([[key, obj]]));
    const [first, second] = robot.links.get("pad").collisions;
    assert.deepEqual(first.scale, [-2, 1, 2]);
    assert.equal(first.vertexCount, 3);
    assert.equal(second.vertexCount, 3);
    assert.deepEqual([...robot.joints.keys()], ["fixed"]);
    const load = robot.forward().groundLoads({ ground: { stiffness: 100 } });
    assert.equal(load.contacts, 3);
    near(load.force[2], 60);
    near(load.torque[1], 40);
    await assert.rejects(parseUrdf(module, xml, new Map([[key, "v 0 0 0"]])));
    await assert.rejects(parseUrdf(module, xml, new Map([["other.obj", obj]])), /Unknown/);
    await assert.rejects(parseUrdf(module, xml.replaceAll(key, "pad.stl"),
        new Map([["pad.stl", new Uint8Array(90)]])), /STL/);
}
{
    const inertial = `<inertial><mass value="1"/>
        <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial>`;
    const slider = (name, x) => `<link name="${name}">${inertial}
        <collision><geometry><sphere radius="0.5"/></geometry></collision></link>
        <joint name="${name}" type="prismatic"><parent link="rail"/><child link="${name}"/>
        <origin xyz="${x} 0 0"/><limit lower="-1" upper="1" effort="0"/></joint>`;
    const robot = await parseUrdf(module, `<robot name="pair"><link name="rail">${inertial}</link>
        ${slider("left", -0.45)}${slider("right", 0.45)}</robot>`);
    const pose = robot.forward(new Map(), { position: [0, 0, 0.49] });
    const pairs = robot.selfPairs();
    assert.deepEqual(pairs, [["left", "right"]]);
    const selfContact = { pairs, stiffness: 500 };
    const loads = pose.selfLoads({ selfContact });
    assert.equal(loads.contacts, 1);
    near(loads.maxDepth, 0.1);
    near(loads.effort.get("left"), -50);
    near(loads.effort.get("right"), 50);
    const gravity = [0, 0, 0];
    const fixed = pose.step(0.001, { selfContact, gravity });
    const free = pose.stepFloating(0.001, { selfContact, gravity });
    const both = pose.stepFloating(0.001, { selfContact, gravity, ground: { stiffness: 3000 } });
    for (const motion of [fixed, free, both]) near(motion.velocity.get("right"), 0.05);
    near(free.linear[0], 0);
    near(both.linear[2], 0.02);
    near(pose.step(0.001).velocity.get("right"), 0);
    assert.equal(pose.selfLoads({ selfContact: { ...selfContact, pairs: [] } }).contacts, 0);
    for (const invalid of [[["left", "missing"]], [["left", "left"]], [...pairs, ["right", "left"]]]) {
        assert.throws(() => pose.selfLoads({ selfContact: { ...selfContact, pairs: invalid } }));
    }
    assert.throws(() => pose.step(0.001, { selfContact: { ...selfContact, stiffness: -1 } }));
}
{
    // A short wheel still has a full-radius side wall and a sharp rim.
    const origin = '<origin xyz="0.2 -0.1 0.3" rpy="0.4 -0.3 0.7"/>';
    const robot = await parseUrdf(module, `<robot name="wheel_probe">
        <link name="wheel"><collision>${origin}
            <geometry><cylinder radius="0.12" length="0.123"/></geometry></collision></link>
        <link name="slide"/>
        <link name="probe"><collision><geometry><sphere radius="0.02"/></geometry></collision></link>
        <joint name="radial" type="prismatic"><parent link="wheel"/><child link="slide"/>
            ${origin}<axis xyz="1 0 0"/><limit lower="-1" upper="1"/></joint>
        <joint name="axial" type="prismatic"><parent link="slide"/><child link="probe"/>
            <axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
    </robot>`);
    const selfContact = { pairs: robot.selfPairs(), stiffness: 1000 };
    for (const [r, z, radial, axial] of [
        [0.13, 0, 10, 0], [0.1, 0.0715, 0, 10], [0.126, 0.0695, 6, 8],
    ]) {
        const pose = robot.forward(new Map([["radial", r], ["axial", z]]));
        const loads = pose.selfLoads({ selfContact });
        assert.equal(loads.contacts, 1);
        near(loads.maxDepth, 0.01);
        near(loads.effort.get("radial"), radial);
        near(loads.effort.get("axial"), axial);
    }
}
{
    const two = await createHydraulic(module);
    const three = await createHydraulic(module, { throttle: true });
    const state = { ...two.initial(), spool: 0.75, stroke: 0.02, speed: 0.1 };
    state.pressure[2] = 5.3e6;
    const result = three.evaluate(state, 2);
    // Same reference point as the C++ hydraulic circuit regression test.
    near(result.force, -11295.906969605789);
    near(result.spoolRate, 54.977871437821378);
    near(result.throttleFlow, 0.0015516826421320784);
    near(result.flows[0], 0.00033252282413607137);
    near(result.pressureRates[2] / -3529704163.277379, 1);
    const simple = two.evaluate(state, 1);
    assert.deepEqual(simple.pressureRates.slice(0, 2), result.pressureRates.slice(0, 2));
    near(simple.pressureRates[2], 0);
    const prescribed = two.step(state, 1, 0.0001);
    near(prescribed.stroke, 0.02001);
    near(prescribed.speed, 0.1);
    near(prescribed.pressure[2], state.pressure[2]);
    near(state.stroke, 0.02);
    const mass = two.step(state, 1, 0.0001, { mass: 200 });
    assert.ok(mass.speed < state.speed);
    const custom = await createHydraulic(module, {
        cylinder: { rodDiameter: 0 }, valve: { frequency: 10 }, throttle: { diameter: 0.003 },
    });
    near(custom.evaluate(custom.initial(), 1).spoolRate, 20 * Math.PI);
    near(custom.evaluate(state).throttleFlow, result.throttleFlow / 4);
    assert.throws(() => two.step(state, 0, -1));
    assert.throws(() => two.step(state, 0, 0.01, { mass: 0 }));
    assert.throws(() => two.evaluate({ ...state, stroke: 0.16 }));
    await assert.rejects(createHydraulic(module, { oilBulk: 0 }));
    await assert.rejects(createHydraulic(module, { cylinder: { rodDiameter: 0.09 } }));
    assert.deepEqual(two.evaluate(state, 1), simple);
}
{
    const config = { throttle: true, pressure: [4.163e6, 3.461e6, 5e6], spool: 0.1 };
    const reference = await createHydraulic(module, config);
    const mass = 150, command = 0.35;
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    const base = world.addBody({ fixed: true });
    const piston = world.addBody({ mass, position: [1, 0, 0] });
    assert.throws(() => world.addHydraulic(base, base), RangeError);
    assert.throws(() => world.addHydraulic(base, piston, { anchorA: [1, 0, 0] }), RangeError);
    assert.throws(() => world.addHydraulic(base, piston, { pressure: [0, 1] }), RangeError);
    const mount = world.addHydraulic(base, piston, { ...config, anchorA: [0.2, 0, 0] });
    assert.equal(mount, 0);
    const initial = reference.initial();
    assert.deepEqual(world.hydraulicState(mount), { ...initial, force: reference.evaluate(initial).force });
    world.setHydraulicCommand(mount, command);
    assert.throws(() => world.setHydraulicCommand(mount, NaN), RangeError);
    assert.throws(() => world.hydraulicState(2 ** 32), RangeError);
    const saved = world.checkpoint();
    // Compare the partitioned rigid-body step with simultaneous RK4 integration.
    let exact = initial;
    for (let i = 0; i < 800; i++) exact = reference.step(exact, command, 0.000025, { mass });
    function error(n) {
        world.restore(saved);
        for (let i = 0; i < n; i++) world.step(0.02 / n);
        const result = world.hydraulicState(mount);
        near(result.stroke, world.state(piston).position[0] - 1);
        near(result.speed, world.state(piston).velocity[0]);
        near(result.spool, exact.spool);
        return Math.abs(result.stroke - exact.stroke);
    }
    const coarse = error(200), fine = error(400);
    assert.ok(fine < 0.6 * coarse && fine < 1e-5);
    world.reset();
    world.setSpringDamper();
    world.setJointSolver("psor");
    assert.throws(() => world.hydraulicState(mount), RangeError);
}
console.log("WebAssembly simulation checks passed");
