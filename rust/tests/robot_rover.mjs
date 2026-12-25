// Replay robot-rover.csv through Wasm: contacts, smooth drive, locks and external loads of the Viper (rover 0) and the
// Curiosity (rover 1). The bounds are those of robot_rover.rs, which gives their origin.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCuriosity, createViper } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-rover.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const col = (rover, file) => readFile(new URL(`../../data/robot/${rover}/col/${rover}_${file}.obj`, import.meta.url), "utf8");
const load = async (rover, files) => Object.fromEntries(await Promise.all(Object.entries(files)
    .map(async ([key, file]) => [key, await col(rover, file)])));
const viperMeshes = await load("viper", { chassis: "chassis", wheel: "wheel", upperLeft: "L_up_sus", upperRight: "R_up_sus",
    lowerLeft: "L_bt_sus", lowerRight: "R_bt_sus", uprightLeft: "L_steer", uprightRight: "R_steer" });
const curiosityMeshes = await load("curiosity", { rockerLeft: "F_L_arm", rockerRight: "F_R_arm", bogieLeft: "B_L_arm",
    bogieRight: "B_R_arm", balancer: "balancer", barLeft: "bar_L", barRight: "bar_R" });
const simple = { viper: await col("viper", "simplewheel"), curiosity: await col("curiosity", "simplewheel") };
const FREE = [[1e-11, 1e-9, 0], [1e-10, 1.3e-7, 0]];
const DRIVE = [[6.51e-6, 2.89e-3, 294], [1e-7, 1e-4, 1]];
const STEP = 1e-3;
const wheelParts = [[1, 5, 9, 13], [12, 13, 14, 15, 16, 17]];
const create = (rover, options = {}, wheel = viperMeshes.wheel) => rover === 0
    ? createViper(module, { ...viperMeshes, wheel }, { position: [0, 0, 0.5], drive: "speed", speed: 2, ...options })
    : createCuriosity(module, curiosityMeshes, { position: [0, 0, 0.5], drive: "speed", speed: 2, ...options });

// The state of a row: chassis pose and velocities, then the angular velocity and contact force of each wheel.
function state(robot, rover, reference) {
    const m = robot.partMotion(0);
    const sign = m.rotation.reduce((d, q, i) => d + q * reference[3 + i], 0) < 0 ? -1 : 1;
    return [...m.position, ...m.rotation.map(q => sign * q), ...m.velocity, ...m.angularVelocity,
        ...wheelParts[rover].flatMap((p, w) => [...robot.partMotion(p).angularVelocity, ...robot.wheelState(w).contactForce])];
}

function replay(name, kind, rover, bound, robot, before) {
    const worst = [0, 0, 0], expected = rows.filter(v => v[0] === kind && v[1] === rover);
    expected.forEach((v, i) => {
        before(i);
        robot.step(STEP);
        state(robot, rover, v.slice(3)).forEach((a, k) => {
            const c = k < 7 ? 0 : k < 13 || (k - 13) % 6 < 3 ? 1 : 2;
            worst[c] = Math.max(worst[c], Math.abs(a - v[3 + k]));
            assert.ok(Math.abs(a - v[3 + k]) <= bound[c], `${name} step ${i} value ${k}: ${a} vs ${v[3 + k]}`);
        });
    });
    assert.ok(expected.length >= 10);
    console.log(`robot-rover ${name} ${rover}: ${expected.length} samples, largest errors ${worst}`);
}

for (const rover of [0, 1]) {
    {
        const robot = await create(rover);
        if (rover === 1) robot.setWheelMesh(await col("curiosity", "wheel"));
        assert.deepEqual(robot.contacts(), []);
        robot.addFloor({ height: [0.2475, 0.4965][rover] });
        const pairs = robot.contacts(), expected = rows.filter(v => v[0] === 0 && v[1] === rover);
        assert.deepEqual(pairs.map(p => [p.first, p.second, p.count]), expected.map(v => v.slice(2, 5)));
        pairs.forEach((p, i) => assert.ok(Math.abs(p.distance - expected[i][5]) <= 1e-9));
        // A step with non-smooth contacts, and the refused iteration counts.
        robot.setSolverIterations(200);
        assert.throws(() => robot.setSolverIterations(4097), RangeError);
        robot.step(STEP);
        assert.ok(robot.wheelState(0).contactForce[2] > 0);
    }
    const about = (axis, a) => [Math.cos(a / 2), ...axis.map(x => x * Math.sin(a / 2))];
    const [w, x] = about([1, 0, 0], 0.02), [c, , y] = about([0, 1, 0], 0.01);
    const drive = await create(rover, { rotation: [w * c, x * c, w * y, x * y] }, simple.viper);
    drive.setCompiledQuirks(true);
    drive.setWheelType("simple");
    if (rover === 1) drive.setWheelMesh(simple.curiosity);
    drive.useSmoothContacts();
    drive.addFloor({ height: [0.2052, 0.4405][rover] });
    assert.throws(() => drive.addFloor({ height: 0 }), RangeError); // one floor only
    replay("smooth drive", 1, rover, DRIVE[rover], drive, i => i === 5 && drive.setSteering(0.25));

    const locked = await create(rover);
    locked.setCompiledQuirks(true);
    if (rover === 0) locked.fixChassis(true);
    replay("locks", 2, rover, FREE[rover], locked, i => {
        if (rover === 1 && i % 5 === 0) {
            locked.fixChassis(i < 10);
            locked.fixSuspension(i === 5);
        }
        if (i === 5) locked.setSteeringAngles([0.25, 0.25, 0.25, 0.25]);
    });

    const loaded = await create(rover);
    const points = wheelParts[rover].map(p => loaded.partMotion(p).position).map(([a, b, h]) => [a, b, h - 0.25]);
    replay("loads", 3, rover, FREE[rover], loaded, () => points.forEach((point, n) => loaded.applyLoad(wheelParts[rover][n],
        { force: [10 + n, -20, 90 + 5 * n], point, torque: [1, 2 - n, 0.5] })));

    // Masses, and rejections that leave the rover unchanged.
    const parts = loaded.parts().slice(0, 18 - (rover === 0)); // without the steering rods of a Viper, as GetRoverMass
    assert.ok(Math.abs(loaded.roverMass() - parts.reduce((s, p) => s + p.mass, 0)) < 1e-9);
    assert.equal(loaded.wheelMass(), parts[wheelParts[rover][0]].mass);
    const before = JSON.stringify([state(loaded, rover, [0, 0, 0, 1, 0, 0, 0]), loaded.collisionShapes(), loaded.partName(0)]);
    for (const bad of [() => loaded.applyLoad(18, {}), () => loaded.applyLoad(0, { force: [NaN, 0, 0] }), () => loaded.setWheelMesh("x"),
        () => loaded.setPartMesh(0, "x"), () => loaded.enableCollision(0, true), () => loaded.setPartName(0, "x".repeat(257)),
        () => loaded.setWheelContactMaterial({ friction: -1 }), () => loaded.addFloor({ height: NaN }), () => loaded.setWheelType("x"),
        () => loaded.setSteeringAngles([0, 0, 0]), () => loaded.fixChassis(1), () => loaded.partName(18),
        () => loaded.setDirectControl({ driveSpeeds: [0, 0, 0, 0], steerAngles: [0, 0, 0, 0], liftAngles: [0, 0, 0, 0] })])
        assert.throws(bad, RangeError);
    assert.equal(JSON.stringify([state(loaded, rover, [0, 0, 0, 1, 0, 0, 0]), loaded.collisionShapes(), loaded.partName(0)]), before);
    loaded.setWheelContactMaterial({ friction: 0.2 });
}

{
    const robot = await createViper(module, viperMeshes, { drive: "direct" });
    robot.setDirectControl({ driveSpeeds: [1, 2, 3, 4], steerAngles: [0.1, -0.1, 0.2, -0.2], liftAngles: [0.01, 0.02, 0.03, 0.04] });
    const c = robot.update(0);
    assert.deepEqual(c.drive.map(d => d[0]), [1, 2, 3, 4]);
    // Update clamps the steering and hands the angles to the motors in wheel order.
    assert.deepEqual(c.steer, [0.1, -0.1, 0.2, -0.2]);
    assert.deepEqual(c.lift, [0.01, 0.02, 0.03, 0.04]);
}
// Collision meshes near the largest number of triangles, 2^18 over all parts, stay below 96 MiB over two steps, whose
// overlapping parts have more contacts than a step takes; a mesh above it fails.
{
    const instance = await WebAssembly.instantiate(module, {}), wasm = instance.exports ?? instance;
    const send = value => {
        const bytes = new TextEncoder().encode(value), at = wasm.input_buffer(bytes.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
    };
    const surface = (columns, rows) => {
        const lines = [];
        for (let i = 0; i <= columns; i++) for (let j = 0; j <= rows; j++) lines.push(`v ${i} ${j} ${(i * i + j * j) % 7}`);
        for (let i = 0; i < columns; i++) for (let j = 0; j < rows; j++) {
            const a = i * (rows + 1) + j + 1, b = a + rows + 1;
            lines.push(`f ${a} ${a + 1} ${b}`, `f ${a + 1} ${b + 1} ${b}`);
        }
        return lines.join("\n");
    };
    const files = ["chassis", "wheel", "upperLeft", "upperRight", "lowerLeft", "lowerRight", "uprightLeft", "uprightRight"];
    send(files.map(key => viperMeshes[key]).join("\0"));
    assert.ok(wasm.viper_init(0, 0, 0, 0, 0, 0.5, 1, 0, 0, 0));
    send(viperMeshes.wheel);
    const large = surface(128, 128);
    for (let part = 0; part < 7; part++) {
        send(large);
        assert.ok(wasm.rover_set_text(1, part) && wasm.rover_switch(1, part, true));
    }
    send(surface(256, 128));
    assert.ok(!wasm.rover_set_text(1, 7));
    assert.ok(!wasm.rover_step(1e-3) && !wasm.rover_step(1e-3));
    const size = wasm.memory.buffer.byteLength;
    assert.ok(size < 96 * 2 ** 20, `${size} bytes`);
    console.log(`robot-rover memory: ${(size / 2 ** 20).toFixed(1)} MiB`);
}
console.log("robot_rover.mjs: ok");
