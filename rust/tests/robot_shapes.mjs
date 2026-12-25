// Replay the shapes of the C++ robot classes (src/tests/rust/robot-shapes.sh) through Wasm. Tolerance 1e-12 absolute,
// declared before the comparison: every value is a constant or one product of trigonometric functions.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCopter, createCuriosity, createIndustrialRobot, createRoboSimian, createTurtlebot, createViper, ROBOSIMIAN_COLLISION, ROBOSIMIAN_FAMILIES } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-shapes.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));

const dimensions = {
    box: s => s.lengths, sphere: s => [s.radius, 0, 0], cylinder: s => [s.radius, s.height, 0],
    mesh: s => [s.sweepRadius, 0, 0], hull: () => [0, 0, 0],
    // The row holds the first point here and the last one as the position.
    polyline: s => s.points[0],
};
// Compares the shapes with the rows of one robot in one layer (0 visual, 1 collision) in body order.
function compare(name, layer, shapes) {
    const expected = rows.filter(v => v[0] === name && v[2] === layer);
    assert.equal(shapes.length, expected.length, `${name} layer ${layer}`);
    let worst = 0;
    [...shapes].sort((a, b) => a.body - b.body).forEach((s, n) => {
        const v = expected[n], number = v.slice(4, 18).map(Number);
        assert.deepEqual([String(s.body), s.kind], [v[1], v[3]]);
        const sign = s.rotation.reduce((d, q, i) => d + q * number[6 + i], 0) < 0 ? -1 : 1;
        [...dimensions[s.kind](s), ...(s.kind === "polyline" ? s.points[1] : s.position), ...s.rotation.map(q => sign * q)].forEach((a, i) => {
            worst = Math.max(worst, Math.abs(a - number[i]));
            assert.ok(Math.abs(a - number[i]) < 1e-12, `${name} ${n} field ${i}: ${a} vs ${number[i]}`);
        });
        assert.deepEqual(s.color?.map(Math.fround) ?? null, number[10] ? number.slice(11, 14).map(Math.fround) : null);
        if (s.kind === "mesh") assert.equal(s.file, v[18]);
    });
    console.log(`robot-shapes ${name} layer ${layer}: ${expected.length} samples, largest error ${worst}`);
}

{
    const hexy = await createCopter(module, { position: [0, 0, 1], gravity: 0 });
    assert.deepEqual([hexy.visualShapes(), hexy.collisionShapes()], [[], []]);
    assert.deepEqual(hexy.meshFilenames(),
        { chassisMeshFilename: "robot/copters/hexi_body.obj", propellerMeshFilename: "robot/copters/prop.obj" });
    hexy.addVisualizationAssets();
    hexy.addCollisionShapes({ friction: 0.4 });
    compare("hexy", "0", hexy.visualShapes());
    compare("hexy", "1", hexy.collisionShapes());
    const about = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
    hexy.addVisualizationAssets({ chassisFrame: { position: [0.1, 0.2, -0.3], rotation: about([1, 0, 0], 0.25) },
        propellerFrame: { position: [0, 0, 0.05], rotation: about([0, 0, 1], -0.5) } });
    compare("hexy-frames", "0", hexy.visualShapes());
    assert.throws(() => hexy.addVisualizationAssets({ chassisFrame: { rotation: [0, 0, 0, 0] } }), RangeError);
    assert.throws(() => hexy.addCollisionShapes(), RangeError);
    assert.equal(hexy.visualShapes().length, 14);
    assert.equal(hexy.collisionShapes().length, 2);
}

{
    const files = { chassis: "chassis", activeWheel: "active_wheel", passiveWheel: "passive_wheel", rodShort: "support_rod_short",
        rodLong: "support_rod_long", plate1: "plate_1", plate2: "plate_2", plate3: "plate_3" };
    const meshes = Object.fromEntries(await Promise.all(Object.entries(files).map(async ([key, file]) =>
        [key, await readFile(new URL(`../../data/robot/turtlebot/${file}.obj`, import.meta.url), "utf8")])));
    const robot = await createTurtlebot(module, meshes);
    compare("turtlebot", "0", robot.visualShapes());
    compare("turtlebot", "1", robot.collisionShapes());
    assert.deepEqual(robot.collisionFilters().map(f => [f.family, f.mask, Number(f.enabled)]),
        rows.filter(v => v[0] === "turtlebot" && v[2] === "2").map(v => v.slice(3).map(Number)));
}

// Rovers: the cases of the generator. The shapes name their files by the wheel type, so one mesh serves every part.
const col = (rover, file) => readFile(new URL(`../../data/robot/${rover}/col/${rover}_${file}.obj`, import.meta.url), "utf8");
const load = async (rover, files) => Object.fromEntries(await Promise.all(Object.entries(files)
    .map(async ([key, file]) => [key, await col(rover, file)])));
const viperMeshes = await load("viper", { chassis: "chassis", wheel: "wheel", upperLeft: "L_up_sus", upperRight: "R_up_sus",
    lowerLeft: "L_bt_sus", lowerRight: "R_bt_sus", uprightLeft: "L_steer", uprightRight: "R_steer" });
const curiosityMeshes = await load("curiosity", { rockerLeft: "F_L_arm", rockerRight: "F_R_arm", bogieLeft: "B_L_arm",
    bogieRight: "B_R_arm", balancer: "balancer", barLeft: "bar_L", barRight: "bar_R" });
const mesh = await col("viper", "simplewheel");
for (const [kind, parts, wheel] of [["viper", 17, 1], ["curiosity", 18, 12]]) {
    for (const [variant, type] of ["real", "simple", "cylinder"].entries()) {
        const robot = kind === "viper" ? await createViper(module, viperMeshes)
            : await createCuriosity(module, curiosityMeshes, { chassis: variant === 2 ? "scarecrow" : "full" });
        robot.setWheelType(type);
        robot.setWheelMesh(mesh);
        if (variant === 1) {
            robot.setWheelVisualization(false);
            for (let i = 0; i < parts; i++) {
                robot.setPartMesh(i, mesh);
                robot.enableCollision(i, true);
            }
            robot.enableCollision(wheel, false);
        }
        if (variant === 2) {
            robot.setChassisVisualization(false);
            robot.setSuspensionVisualization(false);
            robot.setVisualize(2, true);
            robot.setPartName(2, "arm");
        }
        const name = `${kind}-${variant}`;
        compare(name, "0", robot.visualShapes());
        compare(name, "1", robot.collisionShapes());
        assert.deepEqual(Array.from({ length: parts }, (_, i) => robot.partName(i)),
            rows.filter(v => v[0] === name && v[2] === "3").map(v => v[3]));
    }
}

// RoboSimian: the cases of the generator.
for (const variant of [0, 1, 2]) {
    const robot = await createRoboSimian(module);
    if (variant === 1) {
        robot.addDirectDriveWheel("dd", { position: [-0.42943, -0.19252, 0.0638], rpy: [0, 1.5708, -1.5708] });
        for (const target of ["chassis", "sled", "limbs"]) robot.setVisualization(target, "mesh");
        robot.setVisualization(42, "collision");
        robot.enableCollision(ROBOSIMIAN_COLLISION.all);
    }
    if (variant === 2) {
        robot.setVisualization("sled", "none");
        robot.setVisualization("RL", "none");
        // The compiled SetVisualizationTypeWheels does nothing.
        robot.setCompiledQuirks(true);
        robot.setVisualization("wheels", "mesh");
        robot.enableCollision(ROBOSIMIAN_COLLISION.chassis);
        robot.setCollideLinks("RR", true);
        robot.setCollideWheel("FL", true);
    }
    const name = `robosimian-${variant}`;
    compare(name, "0", robot.visualShapes());
    compare(name, "1", robot.collisionShapes());
    const filters = robot.collisionFilters();
    assert.deepEqual(filters.map(f => [f.body, f.family, f.mask, Number(f.enabled)]),
        rows.filter(v => v[0] === name && v[2] === "2").map(v => [v[1], v[3], v[4], v[5]].map(Number)));
    assert.deepEqual([0, 1, 2].map(i => filters[i].family), [ROBOSIMIAN_FAMILIES.chassis, ROBOSIMIAN_FAMILIES.sled, ROBOSIMIAN_FAMILIES.FR]);
    if (variant === 0) {
        robot.setVisualization("wheels", "mesh");
        assert.equal(robot.visualShapes().filter(s => s.file?.endsWith("robosim_wheel.obj")).length, 4);
        assert.throws(() => robot.setVisualization("wheel", "mesh"), RangeError);
        assert.throws(() => robot.setVisualization(42, "mesh"), RangeError);
        assert.throws(() => robot.enableCollision(0x10000), RangeError);
    }
}

// Industrial robots: the lines and volumes at the world frame, then on a tilted base with one color for all shapes.
{
    const [a, b, c, d] = [Math.cos(0.25), Math.sin(0.25), Math.cos(-0.1875), Math.sin(-0.1875)];
    const tilted = { position: [0.125, -0.5, 1.25], rotation: [a * c, b * c, a * d, b * d] };
    for (const [name, options] of [["sixaxis", { lengths: [0.18, 0.25, 0.317, 0.258] }],
        ["scara", { kind: "scara", lengths: [0.5, 0.375, 0.25, 0.125, 0.0625] }]]) {
        const level = await createIndustrialRobot(module, { ...options, compiledQuirks: true });
        assert.deepEqual(level.visualShapes(), []);
        level.add1dShapes();
        level.add3dShapes(0.05);
        compare(`${name}-0`, "0", level.visualShapes());
        for (const radius of [-1, NaN, Infinity]) assert.throws(() => level.add3dShapes(radius), RangeError);
        assert.throws(() => level.setColor([2, 0, 0]), RangeError);
        compare(`${name}-0`, "0", level.visualShapes());
        level.clearShapes();
        assert.deepEqual(level.visualShapes(), []);
        const robot = await createIndustrialRobot(module, { ...options, base: tilted, compiledQuirks: true });
        robot.add3dShapes(0.0375, [0.25, 0.5, 0.75]);
        robot.add1dShapes([0.5, 0.25, 1]);
        robot.setColor([0.125, 0.875, 0.375]);
        compare(`${name}-1`, "0", robot.visualShapes());
    }
}
