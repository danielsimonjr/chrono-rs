import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSystem, loadSystemArchive, loadSystemCheckpoint, loadSystemSettingsArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const dt = 1 / 128;
const probe = await createSystem(source);
// This test checks the analytic contact path, not the Bullet default.
probe.setMeshContactMode("auto");
function sphereProbe(law, step) {
    probe.reset([0, 0, 0]);
    probe.setMeshContactMode("auto");
    probe.setSmc(law);
    const a = probe.addBody({ mass: 2, fixed: true, radius: 0.5 });
    const b = probe.addBody({ mass: 6, radius: 0.5, position: [0, 0, 63 / 64] });
    for (const body of [a, b]) probe.setSmcMaterial(body, { adhesion: 2, adhesionDmt: 3 });
    probe.setVelocity(b, [0.125, step / 32, -0.25]);
    probe.step(dt);
    const { force, torque } = probe.contactLoad(b);
    return [...force, ...torque];
}
const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
const torqueIndex = id => Number(id === 1);
const reaction = (sim, name, id) => name === "torque"
    ? sim.torqueMotorState(torqueIndex(id)).reaction
    : name === "slider" ? sim.sliderReaction(0)
    : name === "spherical" ? sim.sphericalReaction(0) : sim.hingeReaction(0);
function advance(live, id, restart, step, rows, name) {
    const row = rows[12 * id + (restart ? step + 3 : step - 1)];
    const { time, bodies, torques } = live.step(dt);
    const { force, torque } = reaction(live, name, id);
    assert.equal(torques.length, Number(id !== 0) + Number(name === "torque"));
    const actual = [id, restart, step, time];
    for (const b of bodies.slice(-2)) actual.push(...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity);
    actual.push(id ? torques[Number(name === "torque" && id === 2)] : 0, ...force, ...torque);
    if (name !== "hinge") {
        // Compare the actual serialized body-axis gyro against C++ omega × I omega.
        const saved = JSON.parse(live.checkpointJson()).sys.assembly.bodies;
        for (const { gyro } of saved.slice(-2)) actual.push(gyro.x, gyro.y, gyro.z);
    }
    assert.deepEqual(live.appliedLoad(0), zero);
    assert.throws(() => live.appliedLoad(bodies.length));
    if (["loads", "spring", "torque", "tsda", "smc", "auxref", "marker", "revolute", "lock", "slider", "spherical"].includes(name)) {
        const applied = live.appliedLoad(bodies.length - 1);
        actual.push(...applied.force, ...applied.torque);
    }
    if (["spring", "torque", "tsda", "smc", "auxref", "marker", "revolute", "lock", "slider"].includes(name)) {
        const { angle, deformation, speed, torque } = live.springState(0);
        actual.push(angle, deformation, speed, torque);
    }
    if (name === "torque") {
        const index = torqueIndex(id);
        const motor = live.torqueMotorState(index);
        assert.equal(torques[index], motor.torque);
        actual.push(motor.torque, motor.angle, motor.speed);
    }
    if (["tsda", "smc", "auxref", "marker", "revolute", "lock", "slider", "spherical"].includes(name)) {
        const { length, deformation, speed, force, points } = live.linearSpringState(0);
        actual.push(length, deformation, speed, force, ...points[0], ...points[1]);
    }
    if (name === "auxref") {
        for (let i = bodies.length - 2; i < bodies.length; ++i) {
            const ref = live.referenceFrame(i);
            actual.push(...ref.position, ...ref.orientation, ...ref.velocity, ...ref.angularVelocity,
                ...ref.acceleration, ...ref.angularAcceleration);
            if (step === 1) assert.ok(ref.angularAcceleration.every(x => x === 0));
        }
    }
    if (name === "marker" || name === "lock" || name === "slider" || name === "spherical") {
        for (let i = 0; i < live.markers.length; ++i) {
            const { local, world } = live.markerFrame(i);
            for (const frame of [local, world]) {
                actual.push(...frame.position, ...frame.orientation, ...frame.velocity,
                    ...frame.angularVelocity, ...frame.acceleration, ...frame.angularAcceleration);
            }
        }
    }
    if (name === "smc") actual.push(...sphereProbe(live.smc(), step));
    assert.equal(row.length, {hinge: 37, tilted: 43, loads: 49, spring: 53, torque: 56, tsda: 63, smc: 69, auxref: 101, marker: 177, revolute: 63, lock: 139, slider: 139, spherical: 135}[name]);
    assert.equal(actual.length, row.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - row[i]) < 1e-10,
        `case ${id}, restart ${restart}, step ${step}, field ${i}: ${x} vs ${row[i]}`));
}
for (const [name, csv] of [
    ["hinge", "archive-hinge.csv"], ["tilted", "archive-tilted.csv"], ["loads", "archive-loads.csv"],
    ["spring", "archive-spring.csv"], ["torque", "archive-torque.csv"], ["tsda", "archive-tsda.csv"],
    ["smc", "archive-smc.csv"], ["auxref", "archive-auxref.csv"], ["marker", "archive-marker.csv"],
    ["revolute", "archive-revolute.csv"], ["lock", "archive-lock.csv"], ["slider", "archive-slider.csv"],
    ["spherical", "archive-spherical.csv"],
]) {
    const rows = (await read(csv)).trim().split("\n").map(row => row.split(",").map(Number));
    assert.equal(rows.length, 36);
    for (let id = 0; id < 3; ++id) {
        const text = await read(`archive-${name}-${id}.json`);
        const file = `archive-${name}-resume-${id}.json`;
        const raw = JSON.parse(text).sys.assembly.links;
        const hingeType = name === "revolute" ? "ChLinkRevolute" :
            name === "lock" ? "ChLinkLockRevolute" : "ChLinkMateGeneric";
        const mate = raw.find(link => link._type === hingeType);
        const live = await loadSystemArchive(source, text);
        const owners = JSON.parse(text).sys.assembly.bodies;
        assert.deepEqual(live.markers, owners.flatMap(body =>
            body.markers.map(m => ({ id: m._object_ID, body: body._object_ID }))));
        assert.throws(() => live.markerFrame(-1));
        assert.throws(() => live.markerFrame(live.markers.length));
        if (name === "smc") {
            const settings = await loadSystemSettingsArchive(source, text);
            const law = live.smc();
            assert.deepEqual(law, settings.smc());
            assert.equal(law.model, ["hooke", "hertz", "plainCoulomb"][id]);
            assert.equal(law.adhesion, ["dmt", "constant", "perko"][id]);
            assert.equal(law.oneStep, id !== 2);
            assert.equal(law.useMaterialProperties, id === 0);
            assert.equal(law.impactVelocity, 1.5 + id);
            assert.equal(law.slipThreshold, id === 1 ? 0.1875 : 0.03125);
            const edited = {
                ...law, model: "flores", impactVelocity: 2, slipThreshold: 1 / 16,
                useMaterialProperties: !law.useMaterialProperties, oneStep: id !== 0,
                adhesion: ["constant", "perko", "dmt"][id],
            };
            settings.setSmc(edited);
            const saved = settings.toJson();
            if (process.argv[3]) await writeFile(join(process.argv[3], `archive-smc-settings-${id}.json`), saved);
            assert.equal(saved.includes("MultiStep"), id === 1);
            const reloaded = await loadSystemArchive(source, saved);
            assert.deepEqual(reloaded.smc(), edited);
            assert.deepEqual(reloaded.bodyIds, live.bodyIds);
            assert.throws(() => settings.setSmc({ effectiveRadius: 1 }));
            assert.throws(() => settings.setSmc(null));
            assert.equal(settings.toJson(), saved);
        } else assert.equal(live.smc(), null);
        if (name === "auxref") {
            assert.throws(() => live.referenceFrame(live.bodyIds.length));
            assert.throws(() => live.referenceToCom(-1));
            const index = live.bodyIds.length - 1;
            assert.equal(live.item(live.bodyIds[index]).type, "ChBodyAuxRef");
            assert.deepEqual(live.referenceToCom(index).position, [0.125, -0.25, 0.5]);
            if (id) assert.deepEqual(live.referenceToCom(0).position, [0, 0, 0]);
        }
        assert.deepEqual(live.hinges, !mate ? [] : [{
            id: mate._object_ID, first: mate.m_body1._reference_ID, second: mate.m_body2._reference_ID,
        }]);
        assert.throws(() => live.hingeMarkers(live.hinges.length));
        assert.throws(() => live.hingeMarkers(-1));
        const slider = raw.find(link => link._type === "ChLinkLockPrismatic");
        assert.deepEqual(live.sliders, slider ? [{
            id: slider._object_ID, first: slider.m_body1._reference_ID, second: slider.m_body2._reference_ID,
        }] : []);
        assert.throws(() => live.sliderMarkers(live.sliders.length));
        assert.throws(() => live.sliderReaction(live.sliders.length));
        if (slider) {
            assert.deepEqual(live.sliderMarkers(0), {
                first: slider.marker1._reference_ID, second: slider.marker2._reference_ID,
            });
            assert.throws(() => live.hingeReaction(0));
        }
        const spherical = raw.find(link => link._type === "ChLinkLockSpherical");
        assert.deepEqual(live.sphericalJoints, spherical ? [{
            id: spherical._object_ID, first: spherical.m_body1._reference_ID, second: spherical.m_body2._reference_ID,
        }] : []);
        assert.throws(() => live.sphericalMarkers(live.sphericalJoints.length));
        assert.throws(() => live.sphericalReaction(live.sphericalJoints.length));
        if (spherical) {
            assert.deepEqual(live.sphericalMarkers(0), {
                first: spherical.marker1._reference_ID, second: spherical.marker2._reference_ID,
            });
            assert.throws(() => live.hingeReaction(0));
        }
        if (mate) {
            const pair = name === "lock" ? {
                first: mate.marker1._reference_ID, second: mate.marker2._reference_ID,
            } : null;
            assert.deepEqual(live.hingeMarkers(0), pair);
        }
        const axial = raw.filter(link => link._type === "ChLinkTSDA");
        assert.deepEqual(live.linearSprings, axial.map(s => ({
            id: s._object_ID, first: s.m_body1._reference_ID, second: s.m_body2._reference_ID,
        })));
        assert.throws(() => live.linearSpringState(-1));
        assert.throws(() => live.linearSpringState(axial.length));
        if (["tsda", "smc", "auxref", "marker", "revolute", "lock", "slider", "spherical"].includes(name)) assert.equal(live.linearSpringState(0).force > 0, id !== 2);
        const springs = raw.filter(link => link._type === "ChLinkRSDA");
        assert.deepEqual(live.springs, springs.map(s => ({
            id: s._object_ID, first: s.m_body1._reference_ID, second: s.m_body2._reference_ID,
        })));
        assert.throws(() => live.springState(-1));
        assert.throws(() => live.springState(springs.length));
        if (name === "spring" && id === 2) {
            assert.ok(Math.abs(live.springState(0).angle + 2 * Math.PI) < 1e-13);
        }
        const motors = raw.filter(link => link.m_func);
        assert.deepEqual(live.motors.map(m => m.id), motors.map(m => m._object_ID));
        if (id) {
            const speed = Number(name === "torque" && id === 2);
            assert.equal(live.motorKind(speed), "speed");
            assert.throws(() => live.torqueMotorState(speed));
        }
        if (name === "torque") {
            assert.equal(live.motorKind(torqueIndex(id)), "torque");
            assert.equal(live.torqueMotorState(torqueIndex(id)).torque, 1.5);
            assert.throws(() => live.hingeReaction(0));
        }
        assert.throws(() => live.hingeReaction(-1));
        assert.throws(() => live.hingeReaction(1));
        assert.deepEqual(reaction(live, name, id), zero);
        for (let step = 1; step <= 8; ++step) {
            advance(live, id, 0, step, rows, name);
            if (step !== 4) continue;
            const saved = live.checkpointJson();
            if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
            const expected = reaction(live, name, id);
            assert.throws(() => live.step(-dt));
            assert.deepEqual(reaction(live, name, id), expected);
            assert.equal(live.checkpointJson(), saved);
            for (const checkpoint of [await read(file), saved]) {
                await assert.rejects(loadSystemArchive(source, checkpoint));
                const restored = await loadSystemCheckpoint(source, checkpoint);
                assert.deepEqual(restored.hinges, live.hinges);
                assert.deepEqual(restored.sliders, live.sliders);
                assert.deepEqual(restored.sphericalJoints, live.sphericalJoints);
                if (spherical) assert.deepEqual(restored.sphericalMarkers(0), live.sphericalMarkers(0));
                if (slider) assert.deepEqual(restored.sliderMarkers(0), live.sliderMarkers(0));
                assert.deepEqual(restored.markers, live.markers);
                if (mate) assert.deepEqual(restored.hingeMarkers(0), live.hingeMarkers(0));
                assert.deepEqual(restored.smc(), live.smc());
                if (name === "auxref") {
                    const i = live.bodyIds.length - 1;
                    const original = live.referenceFrame(i);
                    const after = restored.referenceFrame(i);
                    for (const key of Object.keys(original)) {
                        original[key].forEach((x, j) => assert.ok(Math.abs(x - after[key][j]) < 1e-10));
                    }
                }
                if (name === "torque") assert.equal(restored.torqueMotorState(torqueIndex(id)).torque, -0.5);
                assert.deepEqual(restored.springs, live.springs);
                assert.deepEqual(restored.linearSprings, live.linearSprings);
                assert.deepEqual(reaction(restored, name, id), zero);
                for (let k = 5; k <= 8; ++k) advance(restored, id, 1, k, rows, name);
                restored.reset();
                assert.deepEqual(reaction(restored, name, id), zero);
                advance(restored, id, 1, 5, rows, name);
            }
        }
    }
}
for (const patch of [{ c_x: false }, { c_rx: false }, { c_rz: true }, { rot_offset: 0 }, { mrot: 0 }]) {
    const obj = JSON.parse(await read("archive-hinge-2.json"));
    Object.assign(obj.sys.assembly.links[0], patch);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}

// A passive record can precede the only editable motor.
{
    const obj = JSON.parse(await read("archive-hinge-2.json"));
    const fn = obj.sys.assembly.links[1].m_func;
    delete fn._version_ChFunctionRamp;
    delete fn.m_y0;
    delete fn.m_ang_coeff;
    Object.assign(fn, { _type: "ChFunctionConst", _version_ChFunctionConst: 0, m_constant: 0.5 });
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    live.step(dt);
    live.setConstant(fn._object_ID, -0.75);
    assert.deepEqual(live.hingeReaction(0), zero);
    assert.ok(Math.abs(live.step(dt).bodies[1].angularVelocity[2] + 0.75) < 1e-10);
}

// A stale body-space gyro must not be applied as a user torque.
{
    const doc = JSON.parse(await read("archive-tilted-resume-2.json"));
    doc.sys.assembly.bodies[1].gyro.x = 0;
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)));
}

// Reject a carrier joining nonparallel axes, even when each individual
// hinge starts with coincident markers.
{
    const doc = JSON.parse(await read("archive-chain-0.json"));
    const second = doc.sys.assembly.links[1];
    const tilted = { e0: Math.cos(0.2), e1: Math.sin(0.2), e2: 0, e3: 0 };
    for (const frame of [second.m_frame1, second.m_frame2]) frame.m_csys.rot = tilted;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}

// A centered speed motor sees projected inertia. At constant speed the
// gyroscopic moment remains transverse to the marker axis.
{
    const doc = JSON.parse(await read("core-archive-0.json"));
    const { bodies, links } = doc.sys.assembly;
    for (const frame of [links[0].m_frame1, links[0].m_frame2]) {
        frame.m_csys.rot = { e0: 0.8, e1: 0.6, e2: 0, e3: 0 };
    }
    bodies[1].variables.inertia.data = [1, 0, 0, 0, 1.25, 0, 0, 0, 0.875];
    const live = await loadSystemArchive(source, JSON.stringify(doc));
    const inertia = 1.25 * 0.96 ** 2 + 0.875 * 0.28 ** 2;
    assert.ok(Math.abs(live.step(dt).torques[0] - Math.PI * inertia / dt) < 1e-10);
    const snapshot = live.checkpointJson();
    const { gyro } = JSON.parse(snapshot).sys.assembly.bodies[1];
    assert.ok(Math.abs(gyro.x - 0.375 * 0.96 * 0.28 * Math.PI ** 2) < 1e-12);
    const resumed = await loadSystemCheckpoint(source, snapshot);
    assert.ok(Math.abs(resumed.step(dt).torques[0]) < 1e-10);
}

for (const edit of [
    b => b.Xforce.x += 0.1,
    b => b.Xtorque.y += 0.1,
    b => b.forces[0].app_point_abs.z += 0.1,
    b => b.forces[0].vreldir.x += 0.1,
    b => b.forces[0].alignment_frame_type = "LOCAL",
    b => b.forces[0].force_type = "UNKNOWN",
    b => b.forces[0].ChTime = 0,
    b => b.forces[1].vdir.y += 0.1,
]) {
    const obj = JSON.parse(await read("archive-loads-resume-1.json"));
    edit(obj.sys.assembly.bodies.at(-1));
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}
{
    const obj = JSON.parse(await read("archive-loads-0.json"));
    obj.sys.assembly.bodies[1].forces[0].f_time.m_ang_coeff = 1e308;
    const sim = await loadSystemArchive(source, JSON.stringify(obj));
    const before = sim.appliedLoad(1);
    assert.throws(() => sim.step(0.25));
    assert.deepEqual(sim.appliedLoad(1), before);
    assert.deepEqual(sim.hingeReaction(0), zero);
    assert.throws(() => sim.checkpointJson());
}

// A shared ChFunctionRamp is defined earlier in the C++ body traversal.
// JSON serialization can sort f_z before move_y without changing this relation.
{
    const obj = JSON.parse(await read("archive-loads-1.json"));
    const force = obj.sys.assembly.bodies.at(-1).forces[0];
    force.f_z = { _type: "ChFunctionRamp", _reference_ID: force.move_y._object_ID };
    const sim = await loadSystemArchive(source, JSON.stringify(obj));
    assert.deepEqual(sim.appliedLoad(2).force, [0, 12, 0]);
    sim.step(dt);
    assert.deepEqual(sim.appliedLoad(2).force, [0, 9.75, 0.75 * dt]);
    const restored = await loadSystemCheckpoint(source, sim.checkpointJson());
    assert.deepEqual(restored.appliedLoad(2).force, sim.appliedLoad(2).force);
}

for (const change of [
    r => r.m_stiff = true,
    r => r.m_k = -1,
    r => r.m_csys1.rot = {e0: 1, e1: 0, e2: 0, e3: 0},
    r => r.m_body2 = r.m_body1,
    r => r.m_angle_dt += 0.125,
    r => r.m_last_angle += 0.125,
    r => r.m_turns = 0.5,
]) {
    const obj = JSON.parse(await read("archive-spring-resume-1.json"));
    change(obj.sys.assembly.links.find(link => link._type === "ChLinkRSDA"));
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}

for (const edit of [{ c_rz: true }, { c_y: false }, { avoid_angle_drift: false },
    { rot_offset: 0 }, { mrot: 0.2 }]) {
    const doc = JSON.parse(await read("archive-torque-resume-2.json"));
    Object.assign(doc.sys.assembly.links[0], edit);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)));
}
// The outgoing command can fail despite a valid incoming residual.
{
    const obj = JSON.parse(await read("archive-torque-0.json"));
    const drive = obj.sys.assembly.links.find(link => link._type === "ChLinkMotorRotationTorque");
    drive.m_func.m_ang_coeff = 1e308;
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    const before = live.torqueMotorState(0);
    assert.throws(() => live.step(2));
    assert.deepEqual(live.torqueMotorState(0), before);
    assert.throws(() => live.checkpointJson());
}

for (const change of [
    s => s.m_stiff = true,
    s => s.m_body2 = s.m_body1,
    s => s.m_aloc1.z += 0.5,
    s => s.m_length_dt += 0.25,
    s => s.m_length += 0.25,
    s => s.m_rest_length = -1,
]) {
    const obj = JSON.parse(await read("archive-tsda-resume-1.json"));
    change(obj.sys.assembly.links.find(link => link._type === "ChLinkTSDA"));
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}

// The first load is finite. Only the outgoing damping term overflows.
{
    const obj = JSON.parse(await read("archive-tsda-0.json"));
    const spring = obj.sys.assembly.links[0];
    spring.m_f = 32000;
    const reference = await loadSystemArchive(source, JSON.stringify(obj));
    reference.step(dt);
    assert.ok(reference.linearSpringState(0).speed > 2);
    spring.m_r = 1.79e308;
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    const initial = live.linearSpringState(0);
    assert.equal(initial.speed, 0);
    assert.throws(() => live.step(dt));
    assert.deepEqual(live.linearSpringState(0), initial);
    assert.deepEqual(live.hingeReaction(0), zero);
    assert.throws(() => live.checkpointJson());
}

for (const patch of [{ _version_ChSystemNSC: 0 }, { m_use_mat_props: 1 }, { contact_model: "Unknown" },
    { adhesion_model: "dmt" }, { tangential_model: "History" }, { m_minSlipVelocity: 0 },
    { m_characteristicVelocity: -1 }, { m_stiff_contact: true }]) {
    const obj = JSON.parse(await read("archive-smc-1.json"));
    Object.assign(obj.sys, patch);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
    await assert.rejects(loadSystemSettingsArchive(source, JSON.stringify(obj)));
}
const nsc = await loadSystemSettingsArchive(source, await read("archive-hinge-1.json"));
assert.equal(nsc.smc(), null);
assert.throws(() => nsc.setSmc({ model: "flores" }));

for (const change of [
    b => b.ref_to_com.m_csys_dt.pos.x = 1,
    b => b.ref_to_com.m_csys_dtdt.rot.e0 = 1,
    b => b.ref_to_com.m_csys.rot.e0 = 2,
    b => b.ref_to_abs.m_csys.pos.y += 0.125,
    b => b.ref_to_abs.m_csys_dt.rot.e3 += 0.125,
    b => delete b.ref_to_abs,
]) {
    const obj = JSON.parse(await read("archive-auxref-resume-1.json"));
    change(obj.sys.assembly.bodies[1]);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}

for (const edit of [
    m => { m.m_body._reference_ID = 1000000007; },
    m => { m.m_motion_type = "KEYFRAMED"; },
    m => { m.m_motion_axis.z = 0; },
    m => { m.m_csys_dt.rot.e0 = 1; },
]) {
    const doc = JSON.parse(await read("archive-marker-0.json"));
    edit(doc.sys.assembly.bodies[0].markers[0]);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}

for (const edit of [
    h => { h.c_rz = false; },
    h => { h.mrot = 0; },
    h => { delete h._version_ChLinkRevolute; },
]) {
    const doc = JSON.parse(await read("archive-revolute-2.json"));
    edit(doc.sys.assembly.links.find(link => link._type === "ChLinkRevolute"));
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}
{
    const doc = JSON.parse(await read("archive-revolute-resume-0.json"));
    const hinge = doc.sys.assembly.links.find(link => link._type === "ChLinkRevolute");
    hinge.m_frame1.m_csys.pos.x = -0.25;
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)));
}

for (const edit of [
    h => { h.marker2 = h.marker1; },
    h => { h.mask.constraints.pop(); },
    h => { h.mask.constraints[0].broken = true; },
    h => { h.mask.constraints[1].cfm_i = 0.125; },
    h => { h.mask.constraints[3].mode = "LOCK"; },
    h => { h.mask.constraints[6].mode = "LOCK"; },
    h => { h.force_D_ptr = h.marker2; },
    h => { delete h.mask._version_ChLinkMask; },
]) {
    const doc = JSON.parse(await read("archive-lock-2.json"));
    edit(doc.sys.assembly.links.find(link => link._type === "ChLinkLockRevolute"));
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}
{
    const doc = JSON.parse(await read("archive-lock-0.json"));
    doc.sys.assembly.bodies[0].markers[0].m_motion_X.m_constant = 0.125;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}

for (const edit of [
    joint => { joint.link_type = "REVOLUTE"; },
    joint => { joint._type = "ChLinkLockRevolute"; },
    joint => { joint.mask.constraints[2].mode = "LOCK"; },
    joint => { joint.mask.constraints[6].mode = "FREE"; },
]) {
    const doc = JSON.parse(await read("archive-slider-1.json"));
    edit(doc.sys.assembly.links.find(link => link._type === "ChLinkLockPrismatic"));
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}

for (const edit of [
    joint => { joint.link_type = "PRISMATIC"; },
    joint => { joint._type = "ChLinkLockRevolute"; },
    joint => { joint.mask.constraints[2].mode = "FREE"; },
    joint => { joint.mask.constraints[6].mode = "LOCK"; },
]) {
    const doc = JSON.parse(await read("archive-spherical-2.json"));
    edit(doc.sys.assembly.links.find(link => link._type === "ChLinkLockSpherical"));
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}
