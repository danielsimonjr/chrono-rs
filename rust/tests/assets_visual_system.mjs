// ChVisualSystem as data records through Wasm, against src/tests/rust/assets-visual-system.sh, which describes the
// lines of assets-visual-system.txt. Tolerance, declared before the comparison: every number is exact.
// node rust/tests/assets_visual_system.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVisualSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("assets-visual-system.txt", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(/\s+/));
const rows = prefix => {
    const found = table.filter(row => row[0] === prefix);
    assert.ok(found.length > 0, prefix);
    return found;
};
let compared = 0;
const same = (ours, theirs) => {
    assert.deepEqual(ours, theirs);
    compared += Array.isArray(ours) ? ours.length : 1;
};
const names = ["bodies", "links", "meshes", "shafts", "states", "constraints", "contacts"];
const counts = v => [v.getNumBodies(), v.getNumLinks(), v.getNumMeshes(), v.getNumShafts(), v.getNumStates(),
    v.getNumConstraints(), v.getNumContacts()];
const info = ([time, rtf, ...rest]) => ({ time, rtf, ...Object.fromEntries(names.map((k, i) => [k, rest[i]])) });
const systems = rows("system").map(row => row.slice(2).map(Number));

// The enumerations, the settings and the state of a new visual system.
{
    const v = await createVisualSystem(module);
    same(v.types.map((name, i) => [name, String(i)]).flat(), rows("type").flatMap(row => row.slice(1)));
    same(v.skyModes.map((name, i) => [name, String(i)]).flat(), rows("sky").flatMap(row => row.slice(1)));
    same(v.getImageOutputDirectory(), rows("image_dir")[0][1]);
    // Without a back-end C++ returns -1 for a camera and a model; the records have an ID.
    const row = rows("defaults")[0].slice(1).map(Number);
    same([Number(v.isInitialized()), Number(v.run()), ...v.getCameraPosition(), ...v.getCameraTarget()],
        [row[0], ...row.slice(4)]);
    same([v.getSimulationTime(), v.getRtf(), v.getSimulationRtf(0), ...counts(v)], rows("empty")[0].slice(1).map(Number));
    assert.deepEqual([v.getType(), v.getSkyMode(), v.isVerbose(), v.getImageOutput()], ["NONE", "NONE", false, false]);
    assert.equal((await createVisualSystem(module, { type: "VSG" })).getType(), "VSG");
    await assert.rejects(createVisualSystem(module, { type: "OPTIX" }));
    v.setSkyMode("BOX");
    v.setVerbose(true);
    assert.deepEqual([v.getType(), v.getSkyMode(), v.isVerbose(), v.getImageOutput()], ["NONE", "BOX", true, false]);
    assert.throws(() => v.setSkyMode("SPHERE"));
    assert.throws(() => v.setVerbose(1));
    assert.deepEqual([v.getSkyMode(), v.isVerbose()], ["BOX", true]);
}

// The counters of the attached systems.
{
    const v = await createVisualSystem(module), hosts = [{}, {}, {}];
    rows("attach").forEach(([, size], call) => {
        const i = [0, 1, 2, 1][call];
        // The last call repeats the second system: it keeps its place and its counters.
        same(v.attachSystem(hosts[i], call === 3 ? {} : info(systems[i])), i);
        same(v.getSystems().length, Number(size));
    });
    hosts.forEach((host, i) => {
        assert.equal(v.getSystem(i), host);
        const { time, rtf, ...rest } = v.getSystemInfo(i);
        same([time, rtf, ...names.map(k => rest[k])], systems[i]);
    });
    same([v.getSimulationTime(), ...counts(v)], rows("total")[0].slice(1).map(Number));
    same([...v.getSimulationRtfs(), v.getSimulationRtf(3)], rows("rtfs")[0].slice(1).map(Number));
    assert.throws(() => v.getSystem(3));
    for (const bad of [{ time: NaN }, { rtf: -1 }, { bodies: 1.5 }, { links: -1 }, { bodies: 2 ** 32 }, { mass: 1 }]) {
        assert.throws(() => v.attachSystem({}, bad));
        assert.throws(() => v.updateSystem(hosts[0], bad));
    }
    assert.throws(() => v.updateSystem({}, {}));
    assert.deepEqual([v.getSystems().length, v.getNumBodies()], [3, 3]);
}

// The first system of the generator, built from the rigid world of this package.
{
    const world = await createSystem(module, [0, 0, 0]);
    world.setSleepingAllowed(true);
    for (let i = 0; i < 4; ++i) world.addBody({ mass: 1000, inertia: [1, 1, 1], position: [5 * i, 0, 10], fixed: i === 3 });
    world.setAsleep(2, true);
    world.addDistanceAt(0, 1, [0, 0, 10], [5, 0, 10], 5);
    world.addSpringAt(0, 1, [0, 0, 10], [5, 0, 10], 5, 0, 0);
    world.addShaft();
    world.addShaft({ fixed: true });
    world.step(1e-3);
    const v = await createVisualSystem(module), [row] = systems;
    v.attachSystem(world, { rtf: row[1], constraints: row[7], contacts: row[8] });
    same([v.getSimulationTime(), v.getSimulationRtf(0), ...counts(v)], row);
    world.step(1e-3);
    v.updateSystem(world);
    assert.equal(v.getSimulationTime(), world.time);
}

// GetRTF after each Render of two visual systems. The static variable of the compiled function belongs to the Wasm
// instance, and each createVisualSystem has its own instance; reset() starts a second visual system in one instance.
{
    const table = rows("rtf").map(row => [row[1], ...row.slice(2).map(Number)]);
    const own = table.map(row => row[3]);
    // By default each visual system measures its own advance.
    own[7] = 2 / 0.75;
    own[9] = 4 / 1.5;
    for (const name of ["A", "B"]) {
        const v = await createVisualSystem(module), host = {};
        table.forEach(([which, clock, time], i) => {
            if (which !== name) return;
            if (v.getSystems().length === 0) v.attachSystem(host, { time });
            v.updateSystem(host, { time });
            v.render(clock);
            same(v.getRtf(), own[i]);
        });
    }
    // One visual system alone: the rows of A up to the first one of B.
    const v = await createVisualSystem(module), host = {};
    v.attachSystem(host);
    for (const [which, clock, time, rtf] of table) {
        if (which !== "A") break;
        v.updateSystem(host, { time });
        v.render(clock, { compiledQuirks: true });
        same(v.getRtf(), rtf);
    }
    // The static outlives the visual system: at its first call, the row B 104, the second one finds the time 1.25 s of the
    // first one. Its next compiled call, at a time that another visual system already saw, gives 0, as the row B 106.
    v.reset();
    v.attachSystem(host, { time: 1.25 });
    v.render(104, { compiledQuirks: true });
    same(v.getRtf(), table[5][3]);
    v.updateSystem(host, { time: 3 });
    v.render(108, { compiledQuirks: true });
    v.reset();
    v.attachSystem(host, { time: 1.25 });
    v.render(104);
    v.updateSystem(host, { time: 3 });
    v.render(108, { compiledQuirks: true });
    assert.equal(v.getRtf(), 0);
    for (const clock of [107, NaN, Infinity]) assert.throws(() => v.render(clock));
    assert.throws(() => v.render(109, { compiledQuirks: 1 }));
    v.updateSystem(host, { time: 5 });
    v.render(110, { compiledQuirks: true });
    assert.equal(v.getRtf(), 1);
}

// Bindings.
{
    const v = await createVisualSystem(module);
    assert.throws(() => v.bindItem({ item: 1, model: 2 }));
    v.attachSystem({});
    v.attachSystem({});
    v.bindAll([{ system: 1, item: 5, model: 9 }, { item: 5, model: 8 }]);
    const sorted = [{ system: 0, item: 5, model: 8 }, { system: 1, item: 5, model: 9 }];
    assert.deepEqual(v.getBindings(), sorted);
    for (const bad of [[{ item: 1, model: 1 }, { item: 1, model: 2 }], [{ system: 2, item: 1, model: 1 }],
        [{ item: -1, model: 1 }], [{ item: 1 }]]) {
        assert.throws(() => v.bindAll(bad));
    }
    assert.deepEqual(v.getBindings(), sorted);
    v.bindItem({ item: 5, model: 7 });
    assert.deepEqual(v.getBindings()[0], { system: 0, item: 5, model: 7 });
    assert.deepEqual([v.unbindItem(5), v.unbindItem(5), v.unbindItem(5, 1)], [true, false, true]);
    assert.deepEqual(v.getBindings(), []);
    // The largest accepted table and one row more.
    const all = Array.from({ length: 100_001 }, (_, item) => ({ item, model: 0 }));
    assert.throws(() => v.bindAll(all));
    assert.equal(v.getBindings().length, 0);
    const extra = all.pop();
    v.bindAll(all);
    assert.throws(() => v.bindItem(extra));
    assert.equal(v.getBindings().length, 100_000);
    assert.ok(v.memoryBytes() < 96 * 2 ** 20, `${v.memoryBytes()} bytes`);
}

// Cameras, grids, the background and the visualization-only models.
{
    const v = await createVisualSystem(module);
    const p = [1, 2, 3], q = [4, 5, 6];
    assert.equal(v.getActiveCamera(), null);
    assert.throws(() => v.setCameraPosition(p));
    assert.throws(() => v.addCamera(p, p));
    assert.throws(() => v.addCamera([NaN, 0, 0]));
    assert.deepEqual([v.addCamera(p, q), v.addCamera(q, p)], [0, 1]);
    assert.deepEqual([v.getCameraPosition(), v.getCameraTarget()], [p, q]);
    v.setActiveCamera(1);
    assert.throws(() => v.setActiveCamera(2));
    v.setCameraPosition([1, 0, 0]);
    v.setCameraTarget([0, 1, 0], 0);
    assert.throws(() => v.setCameraTarget([1, 0, 0]));
    assert.deepEqual([v.getActiveCamera(), v.getCameraPosition(), v.getCameraTarget()], [1, [1, 0, 0], p]);
    assert.deepEqual(v.getCameras(), [{ position: p, target: [0, 1, 0] }, { position: [1, 0, 0], target: p }]);
    v.updateCamera(p, q, 1);
    v.updateCamera(q, p, 0);
    assert.deepEqual(v.getCameras(), [{ position: q, target: p }, { position: p, target: q }]);

    const f32 = color => color.map(Math.fround);
    assert.deepEqual(v.getBackgroundColor(), f32([0.1, 0.2, 0.3]));
    assert.throws(() => v.setBackgroundColor([0, 1.5, 0]));
    assert.deepEqual(v.getBackgroundColor(), f32([0.1, 0.2, 0.3]));
    v.setBackgroundColor([0, 0.5, 1]);
    assert.deepEqual(v.getBackgroundColor(), [0, 0.5, 1]);

    const pose = { position: p, rotation: [1, 0, 0, 0] };
    const grid = { step: [0.5, 1], divisions: [10_000, 1], pose, color: [0, 0.5, 0] };
    for (const bad of [{ step: [0, 1] }, { divisions: [10_001, 1] }, { divisions: [1, 0] }, { divisions: [1.5, 1] },
        { color: [0, 0, 2] }, { pose: { rotation: [0, 0, 0, 0] } }, { step: [1] }]) {
        assert.throws(() => v.addGrid({ ...grid, ...bad }));
    }
    assert.equal(v.addGrid(grid), 0);
    assert.deepEqual(v.getGrids(), [grid]);

    assert.deepEqual([v.addVisualModel({ model: 3 }, pose), v.addVisualModel({ shape: 4 })], [0, 1]);
    for (const bad of [{}, { model: 1, shape: 1 }, { mesh: 1 }, { model: -1 }]) assert.throws(() => v.addVisualModel(bad));
    assert.throws(() => v.updateVisualModel(2, pose));
    assert.throws(() => v.updateVisualModel(1, { position: [Infinity, 0, 0] }));
    assert.deepEqual(v.getVisualModels()[1], { shape: 4, pose: { position: [0, 0, 0], rotation: [1, 0, 0, 0] } });
    v.updateVisualModel(1, pose);
    assert.deepEqual(v.getVisualModels(), [{ model: 3, pose }, { shape: 4, pose }]);
}

// The loop, the frames of an image and the image output.
{
    const v = await createVisualSystem(module);
    assert.deepEqual([v.run(), v.initialize(), v.initialize(), v.isInitialized(), v.run()], [false, true, false, true, true]);
    assert.throws(() => v.endScene());
    v.beginScene();
    assert.throws(() => v.beginScene());
    const pose = { position: [1, 0, 0], rotation: [1, 0, 0, 0] };
    for (const length of [0, -1, NaN]) {
        assert.throws(() => v.renderFrame(pose, length));
        assert.throws(() => v.renderCogFrames(length));
    }
    assert.equal(v.renderFrame(pose, 0.5), 0);
    v.renderCogFrames(0.25);
    v.endScene();
    assert.deepEqual([v.getFrames(), v.getCogAxes()], [[{ pose, axisLength: 0.5 }], 0.25]);
    v.beginScene();
    assert.deepEqual([v.getFrames(), v.getCogAxes()], [[], null]);

    for (const name of ["", "a\0b", "n".repeat(4097)]) {
        assert.throws(() => v.writeImageToFile(name));
        assert.throws(() => v.setImageOutputDirectory(name));
    }
    assert.deepEqual([v.getImageOutputDirectory(), v.takeImageRequest()], [".", null]);
    v.writeImageToFile("n".repeat(4096));
    v.writeImageToFile("é.png");
    assert.deepEqual([v.takeImageRequest(), v.takeImageRequest()], ["é.png", null]);
    v.setImageOutputDirectory("out");
    v.setImageOutput(true);
    assert.equal(v.getImageOutput(), true);
    const images = [0, 1, 2].map(clock => {
        v.render(clock);
        return v.takeImageRequest();
    });
    assert.deepEqual(images, [null, "out/img_00001.png", "out/img_00002.png"]);
    v.quit();
    assert.deepEqual([v.run(), v.isInitialized()], [false, true]);
    v.reset();
    assert.deepEqual([v.isInitialized(), v.getImageOutput(), v.getImageOutputDirectory()], [false, false, "."]);
}
console.log(`assets_visual_system: ${compared} values; exact`);
