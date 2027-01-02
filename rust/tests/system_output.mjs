// Same live assembly, clock and refusal as system_output.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const s = await createSystem(await readFile(process.argv[2]));
const a = s.addBody({}), old = s.addBody({ position: [0, 1, 0] }), b = s.addBody({ position: [2, 0, 0] });
s.removeBody(old);
s.setChTime(0.25);
s.addSpring(a, b, 1, 10, 0);
s.addDistance(a, b, 1.5);
const x = s.addShaft({ angle: 3, speed: 2, torque: 4 });
const y = s.addShaft();
s.addShaftGear(x, y, 2);
for (const [kind, index, name] of [["body", a, "base"], ["spring", 0, "elastic"], ["joint", 0, "rod"], ["shaft", x, "rotor"]])
    s.setItemName({ kind, index }, name);
assert.throws(() => s.writeOutput(7), RangeError);
s.openOutput({ format: "ascii" });
assert.throws(() => s.writeOutput(2 ** 31), RangeError);
assert.equal(s.writeOutput(7), true);
const text = s.finishOutput();
assert.equal(text.match(/^Body /gm).length, 2);
const hierarchy = s.showHierarchy();
const springId = /TSDA (\d+) 'elastic'/.exec(text)[1];
const rodId = /Joint (\d+) 'rod'/.exec(text)[1];
assert.notEqual(springId, rodId);
assert.ok(hierarchy.includes(`LINK:       ${springId} elastic `));
assert.ok(hierarchy.includes(`LINK:       ${rodId} rod `));
for (const expected of ["Time: 0.25\n", "'base'", "'elastic'", "'rod'", "'rotor'", "POS/VEL/ACC: 3 2 0"])
    assert.ok(text.includes(expected), text);
s.openOutput({ format: "ascii", mode: "series" });
assert.equal(s.writeOutput(7), true);
const before = s.finishOutput();
s.removeSpring(0);
assert.equal(s.writeOutput(8), false);
assert.equal(s.finishOutput(), before);
s.openOutput();
assert.equal(s.writeOutput(7), true);
assert.deepEqual(Array.from(s.finishOutput().slice(0, 4)), [137, 72, 68, 70]);

// The output angle starts at zero despite the imposed offset, then crosses
// full turns in both directions. The compact drive has a rotor mounted
// at 0.7 rad instead of a command offset. Restore after the forward turns.
for (const compact of [false, true]) {
    const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 30, tolerance: 0 });
    const stator = world.addBody({ fixed: true }), rotor = world.addBody({});
    world.setInertia(rotor, [1, 1, 1]);
    if (compact) world.setOrientation(rotor, [Math.cos(0.35), 0, 0, Math.sin(0.35)]);
    const motor = compact ? world.addRotationMotor(stator, rotor, [0, 0, 1], 20)
        : world.addRotationSpeedMotor(rotor, stator,
        { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, { speed: 20, offset: 0.35 });
    const path = compact ? "system-output-drive.csv" : "system-output-motor.csv";
    const csv = await readFile(new URL(path, import.meta.url), "utf8");
    const rows = csv.trimEnd().split("\n");
    assert.equal(rows.length, 141);
    for (const [i, row] of rows.entries()) {
        if (i === 49) {
            world.restore(world.checkpoint());
            if (compact) world.setMotorSpeed(motor, -20);
            else world.setRotationSpeed(motor, -20);
        }
        if (i > 0) world.step(0.01);
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i), true);
        const values = /ANG\/VEL: (\S+) (\S+)\s+TORQUE: *(\S+)/.exec(world.finishOutput());
        assert.ok(values);
        const ref = row.split(",").map(Number);
        assert.equal(ref.length, 4);
        assert.equal(ref[0], i);
        for (let k = 1; k <= 3; ++k) {
            // The C++ reference uses 17 digits. The ASCII adapter prints six.
            assert.ok(Math.abs(Number(values[k]) - ref[k]) <= 1e-9 + 5e-6 * Math.abs(ref[k]),
                `step ${i} field ${k}: ${values[k]} vs ${ref[k]}`);
        }
    }
}

// A System tracks acceleration automatically. The coupled train uses
// explicit motion tracking. Read the restored frame before stepping again.
for (const kind of ["gear", "spring", "motor", "command", "clutch", "freewheel"]) {
    const command = kind === "command", spring = kind === "spring";
    const motor = kind === "motor" || command;
    const bytes = await readFile(process.argv[2]);
    const friction = kind === "clutch" || kind === "freewheel";
    const sim = motor || friction ? await createShaftCoupledSystem(bytes) : null;
    const world = sim ? sim.world : await createSystem(bytes);
    const stepper = sim ?? world;
    const input = world.addShaft({ torque: 5 }), output = world.addShaft();
    if (sim) {
        sim.train.setShaftMotion(input);
        sim.train.setShaftMotion(output);
        if (kind === "clutch") {
            assert.equal(sim.train.addClutch(input, output, 3), 0);
        } else if (kind === "freewheel") {
            assert.equal(sim.train.addFreewheel(input, output, { pitch: 0 }), 0);
        } else if (command) {
            assert.equal(sim.train.addMotor(input, output, "torque", 3, 2), 0);
        } else {
            const ramp = { kind: "ramp", intercept: 2, slope: -4 };
            assert.equal(sim.train.addDrivenMotor(input, output, "torque", ramp), 0);
        }
    } else if (spring) {
        for (const args of [[input, input, 12, 1], [input, 9, 12, 1], [input, output, -1, 0], [input, output, 2, NaN]])
            assert.throws(() => world.addShaftTorsionLoad(...args), RangeError);
        assert.equal(world.addShaftTorsionLoad(input, output, 12, 1), 0);
    } else {
        world.addShaftGear(input, output, 2);
    }
    const file = kind === "clutch" ? "system-output-shaft-clutch.csv"
        : kind === "freewheel" ? "system-output-shaft-freewheel.csv"
        : motor ? "system-output-shaft-motor.csv"
        : spring ? "system-output-shaft-spring.csv" : "system-output-shafts.csv";
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trimEnd().split("\n");
    assert.equal(rows.length, spring ? 14 : 9);
    for (const [i, row] of rows.entries()) {
        if (i === 4) world.setSystemShaft(input, { torque: -10 });
        if (i === 9) {
            world.setSystemShaft(input, { angle: 0.25 });
            world.setSystemShaft(input, { speed: 0.5 });
        }
        if (i === 10) assert.throws(() => world.step(0));
        if (i === 12) world.forceToRestAll();
        if ((i > 0 && i <= 8) || i === 11 || i === 13) stepper.step(0.125);
        if (i === 3) {
            stepper.restore(stepper.checkpoint());
            if (spring) world.setCompiledQuirks({ cachedLoads: true });
        }
        if (command && i > 0) {
            // Change the command after the solve, as in the C++ constant function run.
            sim.train.setMotorTarget(0, i === 8 ? -3 : 2 - 0.5 * i);
            if (i === 3) assert.throws(() => sim.train.setMotorTarget(0, Infinity), RangeError);
        }
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i), true);
        const text = world.finishOutput();
        if (motor && i > 0) assert.equal(world.shaftReaction(0), 2 - 0.5 * (i - 1));
        const shafts = [...text.matchAll(/  POS\/VEL\/ACC: (\S+) (\S+) (\S+)\s+LOAD: +(\S+)/g)];
        const couple = /REL POS\/VEL\/ACC: (\S+) (\S+) (\S+)\s+REACTION 1\/2: +(\S+) (\S+)/.exec(text);
        assert.equal(shafts.length, 2);
        assert.ok(couple);
        const values = [i, ...[...shafts, couple].flatMap(match => match.slice(1).map(Number))];
        const expected = row.split(",").map(Number);
        assert.equal(expected.length, values.length);
        for (const [k, value] of values.entries()) {
            // The C++ trace has 17 significant digits, while ASCII prints six.
            const rounding = (spring || motor || (friction && k < 12)) && expected[k] !== 0
                ? 0.5 * 10 ** (Math.floor(Math.log10(Math.abs(expected[k]))) - 5) : 0;
            assert.ok(Math.abs(value - expected[k]) < 1e-12 + rounding,
                `${kind} step ${i} field ${k}: ${value} vs ${expected[k]}`);
        }
    }
}

// The anchors coincide 1.5 m from the base. Their separation starts at zero.
{
    const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 30, tolerance: 0 });
    const base = world.addBody({ fixed: true }), slider = world.addBody({ position: [0, 0, 2] });
    const motor = world.addLinearMotor(base, slider, [0, 0, 1.5], [0, 0, 1], 2);
    const csv = await readFile(new URL("system-output-linear.csv", import.meta.url), "utf8");
    const rows = csv.trimEnd().split("\n");
    assert.equal(rows.length, 9);
    for (const [i, row] of rows.entries()) {
        if (i === 4) world.setMotorSpeed(motor, -1);
        if (i > 0) world.step(0.125);
        if (i === 3) world.restore(world.checkpoint());
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i), true);
        const values = /POS\/VEL: (\S+) (\S+)\s+FORCE: +(\S+)/.exec(world.finishOutput());
        assert.ok(values);
        const expected = row.split(",").map(Number);
        assert.equal(expected.length, 4);
        assert.equal(expected[0], i);
        for (let k = 1; k <= 3; ++k)
            assert.ok(Math.abs(Number(values[k]) - expected[k]) < 1e-12,
                `step ${i} field ${k}: ${values[k]} vs ${expected[k]}`);
    }
}

// The marker frame cyclically permutes the world axes. Compare process-local
// IDs to the hierarchy of the same process, as in the C++ reference.
for (const [moving, legacy] of [[false, false], [true, false], [true, true]]) {
    const world = await createSystem(await readFile(process.argv[2]), [-1, -3, -5]);
    if (legacy) world.setCompiledQuirks({ imposedReactionArm: true });
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 30, tolerance: 0 });
    const part = world.addBody({}), base = world.addBody({ fixed: !moving });
    world.setInertia(base, [1, 1, 1]);
    world.setInertia(part, [1, 1, 1]);
    world.setVelocity(part, [1, 2, 3]);
    world.setAngularVelocity(part, [4, 5, 6]);
    const frame = { position: moving ? [0.1, -0.2, 0.3] : [0, 0, 0], rotation: [0.5, 0.5, 0.5, 0.5] };
    const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
    const zero = { kind: "constant", value: 0 };
    const index = moving
        ? world.addMotionImposed(part, base, frame, frame,
            [ramp(0.02, 0.5), ramp(0, -0.2), zero], [ramp(-0.05, 0.4), ramp(0, 0.3), zero], "cardan-xyz")
        : world.addMate(part, base, frame, frame, Array(6).fill(true));
    world.setItemName({ kind: "joint", index }, "coupler");
    const id = /LINK:\s+(\d+) coupler /.exec(world.showHierarchy())[1];
    const file = legacy ? "system-output-mate-archive.csv" : "system-output-mate.csv";
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const trace = csv.trimEnd().split("\n");
    assert.equal(trace.length, legacy ? 6 : 9);
    const rows = legacy ? trace : moving ? trace.slice(3) : trace.slice(0, 3);
    for (const [i, row] of rows.entries()) {
        world.step(0.125);
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i + 1), true);
        const text = world.finishOutput();
        const outputId = /Joint (\d+) 'coupler'/.exec(text)[1];
        const actual = [i + 1, Number(id === outputId)];
        for (const label of ["REACTION FORCE 1/2:", "REACTION TORQUE 1/2:", "VIOLATIONS:"]) {
            const line = text.split(label)[1].split("\n")[0];
            actual.push(...line.trim().split(/\s+/).filter(v => v !== "|").map(Number));
        }
        const expected = row.split(",").map(Number);
        assert.equal(actual.length, 20);
        // ASCII output uses the default six significant digits. C++ records 17.
        for (const [k, value] of actual.entries())
            assert.ok(value === Number(expected[k].toPrecision(6)), `step ${i + 1} field ${k}: ${value} vs ${expected[k]}`);
    }
}

// Compare the relationships between process-global IDs, including the first
// snapshot before any link has been named or printed by showHierarchy.
{
    const world = await createSystem(await readFile(process.argv[2]));
    const a = world.addBody({}), b = world.addBody({ position: [2, 0, 0] });
    world.addSpring(a, b, 2, 0, 0);
    world.addDistance(a, b, 2);
    const x = world.addShaft(), y = world.addShaft();
    world.addShaftGear(x, y, 2);
    world.addBushing(a, b, { position: [1, 0, 0], stiffness: Array(6).fill(0), damping: Array(6).fill(0) });
    let first;
    const rows = [];
    for (let frame = 0; frame < 3; ++frame) {
        if (frame === 1) {
            const hierarchy = world.showHierarchy();
            for (const [kind, id] of first)
                if (kind === "Joint" || kind === "TSDA")
                    assert.ok(hierarchy.includes(`LINK:       ${id} _obj_${id} `));
        }
        if (frame === 2) {
            world.setItemName({ kind: "joint", index: 0 }, "rod");
            world.setItemName({ kind: "spring", index: 0 }, "elastic");
        }
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(frame), true);
        const entries = [...world.finishOutput().matchAll(/^(Body|Shaft|Joint|TSDA|Couple|Body-body load) (\d+) '([^']*)'/gm)];
        const ids = entries.map(([, kind, id]) => [kind, id]);
        first ??= ids;
        assert.deepEqual(ids, first);
        const unique = new Set(ids.map(([, id]) => id)).size;
        const defaults = entries.filter(([, , id, name]) => name === `_obj_${id}`).length;
        rows.push([frame, unique, defaults].join(","));
        if (frame === 2) {
            assert.equal(entries.find(([, kind]) => kind === "Joint")[3], "rod");
            assert.equal(entries.find(([, kind]) => kind === "TSDA")[3], "elastic");
        }
    }
    assert.equal(rows.join("\n") + "\n", await readFile(new URL("system-output-identities.csv", import.meta.url), "utf8"));
}

// Same public state scatters as the C++ ChLinkRSDA replay. No solver steps.
{
    const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
    world.addBody({});
    world.addBody({});
    const coil = world.addTorsion(0, 1, [0, 0, 1], 3, 0.125, 0.5);
    const x = Array(14).fill(0), v = Array(12).fill(0);
    x[3] = 1;
    const lines = (await readFile(new URL("system-output-torsion.csv", import.meta.url), "utf8")).trim().split("\n");
    assert.equal(lines.length, 61);
    for (const [i, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 9);
        assert.equal(row[0], i);
        [x[10], x[13], v[5], v[11]] = row.slice(2, 6);
        if (i % 2 === 0) world.stateScatter(x, v, row[1]);
        else world.stateScatterPacked(x.concat(v), row[1]);
        if (i === 6) {
            const bad = x.slice();
            bad[10] *= -1;
            assert.throws(() => world.stateScatter(bad, v.slice(0, 11), row[1]), RangeError);
        }
        if (i === 15 || i === 45) world.restore(world.checkpoint());
        const state = world.torsionState(coil);
        assert.ok(Math.abs(state.angle - row[6]) < 1e-12, `angle at ${i}: ${state.angle} vs ${row[6]}`);
        assert.ok(Math.abs(state.torques[1][2] - row[8]) < 1e-12);
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i), true);
        const match = /ANG\/VEL:\s+(\S+)\s+(\S+)\s+TORQUE:\s+(\S+)/.exec(world.finishOutput());
        assert.ok(match);
        // At samples 37 and 53 the C++ and Wasm torques are one ulp apart,
        // on opposite sides of a six-digit rounding boundary. Compare the
        // full-precision state to C++ above, then check its ASCII rendering.
        const fields = [state.angle, row[7], state.torques[1][2]];
        assert.deepEqual(match.slice(1).map(Number), fields.map(v => Number(v.toPrecision(6))));
    }
}

// ChOutput reads the last update when cached loads are enabled. Repeated
// output after changing the law must leave that update untouched.
{
    const rows = (await readFile(new URL("system-output-bushing.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 6);
    for (const cachedLoads of [false, true]) {
        const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
        world.setCompiledQuirks({ cachedLoads });
        const a = world.addBody({ fixed: true }), b = world.addBody({ mass: 1 });
        const zero = Array(6).fill(0);
        const id = world.addBushing(a, b, { stiffness: zero, damping: zero });
        let preload;
        for (const [frame, time, ...reference] of rows) {
            const scale = [1, -2, null, null, 0, null][frame];
            if (scale !== null) {
                preload = [1, -2, 3, -4, 5, -6].map(x => scale * x);
                world.setBushingLaw(id, { preload });
            }
            if ([0, 3, 5].includes(frame)) world.step(0.01);
            assert.ok(Math.abs(world.time - time) < 1e-14);
            world.openOutput({ format: "ascii" });
            assert.equal(world.writeOutput(frame), true);
            const values = /Body-body load .*\s+FORCE:\s+(.+)\s+TORQUE:\s+(.+)/.exec(world.finishOutput());
            assert.ok(values);
            const actual = values.slice(1).flatMap(row => row.trim().split(/\s+/).map(Number));
            const expected = cachedLoads ? reference : preload.map(x => -x);
            assert.equal(actual.length, 6);
            actual.forEach((v, i) => assert.ok(v === expected[i], `frame ${frame} field ${i}`));
        }
    }
}

// Preserve both spring reports and the next solve across edits of the moving body.
{
    const rows = (await readFile(new URL("system-output-coils.csv", import.meta.url), "utf8")).trimEnd().split("\n");
    assert.equal(rows.length, 10);
    const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
    world.setCompiledQuirks({ cachedLoads: true });
    const base = world.addBody({ fixed: true });
    const part = world.addBody({ position: [2, 0, 0], mass: 1, inertia: [1, 1, 1] });
    world.setVelocity(part, [1, 0, 0]);
    world.setAngularVelocity(part, [0, 0, 1]);
    world.addSpring(base, part, 1.5, 8, 2);
    world.addTorsion(base, part, [0, 0, 1], 3, 0.25, 0.5);
    for (const [i, row] of rows.entries()) {
        if (i === 2) world.forceToRestAll();
        else if (i === 5) {
            world.setPosition(part, [1.25, 0, 0]);
            world.setVelocity(part, [-0.5, 0, 0]);
            world.setAngularVelocity(part, [0, 0, -0.25]);
        } else if (i === 3 || i === 6) assert.throws(() => world.step(0));
        else world.step(0.0625);
        const state = world.state(part);
        world.openOutput({ format: "ascii" });
        assert.equal(world.writeOutput(i), true);
        const text = world.finishOutput();
        const linear = /POINTS 1\/2:\s+(.+)\s+\|\s+(.+)\s+LEN\/VEL:\s+(.+)\s+FORCE:\s+(\S+)/.exec(text);
        const rotary = /ANG\/VEL:\s+(\S+)\s+(\S+)\s+TORQUE:\s+(\S+)/.exec(text);
        assert.ok(linear && rotary);
        const values = [i, world.time, state.position[0], state.velocity[0], state.angularVelocity[2],
            ...linear.slice(1).flatMap(field => field.trim().split(/\s+/).map(Number)), ...rotary.slice(1).map(Number)];
        const expected = row.split(",").map(Number);
        assert.equal(expected.length, 17);
        assert.equal(values.length, expected.length);
        for (const [j, ref] of expected.entries()) {
            // The body state is full precision. The ASCII fields have six significant figures.
            const halfUnit = j < 5 || ref === 0 ? 0 : 0.5 * 10 ** (Math.floor(Math.log10(Math.abs(ref))) - 5);
            assert.ok(Math.abs(values[j] - ref) <= halfUnit + 1e-12, `frame ${i} field ${j}: ${values[j]} vs ${ref}`);
        }
    }
}

// Implicit shaft loads share a train with the gear and explicit spring.
// ChSystem::WriteOutput includes only the latter two as couples.
{
    const module = await WebAssembly.compile(await readFile(process.argv[2]));
    const file = new URL("system-output-shaft-loads.csv", import.meta.url);
    const rows = (await readFile(file, "utf8")).trim().split("\n");
    assert.equal(rows.length, 5);
    for (const compiledQuirks of [false, true]) {
        const { world, train } = await createShaftCoupledSystem(module);
        const a = train.addShaft({ angle: 2 }), b = train.addShaft({ angle: -1 });
        assert.throws(() => world.writeOutput(0), RangeError);
        for (const [i, row] of rows.entries()) {
            if (i === 1) assert.equal(train.addTorsion(a, b, 12, 1, 0, { compiledQuirks }), 0);
            if (i === 2) assert.equal(world.addShaftGear(a, b, 2), 1);
            if (i === 3) assert.equal(train.addElasticGear(a, b, 20, 2, 0.5, -2, 0, { compiledQuirks }), 2);
            if (i === 4) assert.equal(world.addShaftTorsionLoad(b, a, 10, 0), 3);
            world.openOutput({ format: "ascii" });
            assert.equal(world.writeOutput(i), true);
            const text = world.finishOutput();
            const positions = [...text.matchAll(/^  REL POS\/VEL\/ACC: (\S+)/gm)].map(m => Number(m[1]));
            const actual = [i, ...[/^Shaft /gm, /^Body-body load /gm, /^Couple /gm]
                .map(re => [...text.matchAll(re)].length), ...positions];
            assert.deepEqual(actual, row.split(",").map(Number), `frame ${i}, compiledQuirks=${compiledQuirks}`);
        }
    }
}

// ChLinkDistance exposes the last accepted sample until the next update.
{
    const world = await createSystem(await readFile(process.argv[2]), [2, 0, 0]);
    const base = world.addBody({ fixed: true });
    const body = world.addBody({ position: [1, 0, 0] });
    const link = world.addDistanceLink(base, body, [0, 0, 0], [0, 0, 0],
        { relative: true, mode: "rod", length: 1 });
    const csv = await readFile(new URL("system-output-distance.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 13);
    for (const [i, line] of rows.entries()) {
        if (i === 2) world.setImposedDistance(link, 1.25);
        if (i === 3) world.setDistanceEndpoint(link, 1, [.125, 0, 0], true);
        if (i === 4) world.setDistanceMode(link, "max");
        if (i === 5) world.setImposedDistance(link, 1.125);
        if (i === 7) world.setDistanceMode(link, "min");
        if (i === 9) {
            world.setDistanceEndpoint(link, 0, [.25, 0, 0], false);
            world.setDistanceMode(link, "rod");
        }
        if (i === 10) world.setImposedDistance(link, world.stateGather().x[0] - .125);
        if ([1, 6, 8, 11, 12].includes(i)) world.step(.125);
        if (i === 6) world.loadSystemCheckpoint(world.saveSystemCheckpoint());
        if (i === 2) {
            assert.equal(world.distanceLink(link).gap, -.25);
            assert.throws(() => world.setImposedDistance(link, 0));
        }
        const state = world.stateGather();
        const expected = line.split(",").map(Number);
        assert.equal(expected.length, 16);
        for (let repeat = 0; repeat < 2; ++repeat) {
            world.openOutput({ format: "ascii" });
            assert.equal(world.writeOutput(i), true);
            const text = world.finishOutput();
            const actual = [i, state.x[0], state.v[0]];
            for (const label of ["REACTION FORCE 1/2:", "REACTION TORQUE 1/2:", "VIOLATIONS:"]) {
                const values = text.split(label)[1].split("\n")[0];
                actual.push(...values.trim().split(/\s+/).filter(v => v !== "|").map(Number));
            }
            assert.equal(actual.length, expected.length);
            for (const [k, value] of actual.entries())
                assert.ok(Math.abs(value - expected[k]) <= 1e-10,
                    `distance frame ${i} field ${k}: ${value} vs ${expected[k]}`);
        }
    }
}

// Replay all nine component categories together, in ChSystem output order.
{
    const csv = await readFile(new URL("system-output-mixed.csv", import.meta.url), "utf8");
    const rows = csv.trimEnd().split("\n");
    assert.equal(rows.length, 5);
    const world = await createSystem(await readFile(process.argv[2]), [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 30, tolerance: 0 });
    const base = world.addBody({ fixed: true });
    const part = world.addBody({ position: [2, 0, 0] });
    const slider = world.addBody({ position: [0, 0, 2] });
    const rotor = world.addBody({});
    for (const id of [base, part, slider, rotor]) world.setInertia(id, [1, 1, 1]);
    const rotary = world.addRotationMotor(base, rotor, [0, 0, 1], 1);
    world.addSpring(base, part, 1.5, 8, 0);
    world.addDistance(base, part, 2);
    const linear = world.addLinearMotor(base, slider, [0, 0, 1.5], [0, 0, 1], 2);
    world.addTorsion(base, part, [0, 0, 1], 3, 0.25, 0.5);
    const x = world.addShaft({ torque: 5 }), y = world.addShaft();
    world.setItemName({ kind: "shaft", index: x }, "input");
    world.setItemName({ kind: "shaft", index: y }, "output");
    world.addShaftGear(x, y, 2);
    world.addBushing(base, part, { position: [1, 0, 0], stiffness: Array(6).fill(0), damping: Array(6).fill(0) });
    for (let i = 0; i < 5; i++) {
        if (i === 3) {
            world.restore(world.checkpoint());
            world.setMotorSpeed(linear, -1);
            world.setMotorSpeed(rotary, -2);
        }
        if (i) world.step(0.125);
        world.openOutput({ format: "ascii" });
        world.writeOutput(i);
        const ids = new Set(), kinds = [], actual = [];
        for (const line of world.finishOutput().trimEnd().split("\n").slice(1)) {
            if (!line.includes(":")) {
                const [, kind, id] = /^(.+) (\d+) '[^']*'$/.exec(line);
                ids.add(id);
                kinds.push(kind);
                continue;
            }
            const [key, values] = line.split(":");
            const fields = values.trim().split(/[\s|]+/);
            if (key.trim() === "SHAFTS 1/2") assert.deepEqual(fields, ["input", "output"]);
            else actual.push(...fields.map(Number));
        }
        assert.deepEqual(kinds, [
            "Body", "Body", "Body", "Body", "Shaft", "Shaft",
            "Joint", "Couple", "Body-body load", "TSDA", "RSDA", "Lin motor", "Rot motor",
        ]);
        assert.equal(ids.size, kinds.length);
        const expected = rows[i].split(",").map(Number);
        assert.equal(expected.length, 203);
        assert.equal(actual.length, expected.length);
        // C++ records 17 significant digits. The public ASCII writer emits six.
        for (const [k, value] of expected.entries()) {
            const halfUnit = 5e-6 * 10 ** Math.floor(Math.log10(Math.abs(value)));
            assert.ok(Math.abs(actual[k] - value) <= halfUnit + 1e-12,
                `mixed frame ${i} field ${k}: ${actual[k]} vs ${value}`);
        }
    }
}
