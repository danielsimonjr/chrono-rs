// Replays rust/tests/core-contact-archives.txt (src/tests/rust/core-contact-archives.sh, which documents its rows) through
// contactMaterialArchive, contactMaterialFromArchive and the archive methods of a world, then the feeder record of a
// checkpoint and the memory of the largest texts.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { combineContactMaterials, contactMaterialArchive, contactMaterialFromArchive, createSystem,
    defaultContactMaterial } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("core-contact-archives.txt", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split("\t"));
assert.equal(rows.length, 34);
const archive = name => rows.find(r => r[0] === name)[1];
// The fields of the document, whose own name is free.
const fields = text => {
    const values = Object.values(JSON.parse(text));
    assert.equal(values.length, 1);
    return values[0];
};
// The same fields and values in the same order.
const same = (name, text) => assert.equal(JSON.stringify(fields(text)), JSON.stringify(fields(archive(name))), name);
const edit = (name, from, to) => {
    assert.equal(archive(name).split(from).length, 2, `${name} ${from}`);
    return archive(name).replace(from, to);
};
const f = Math.fround;

// Materials.
for (const name of ["nsc", "nsc-default", "smc", "smc-default"]) {
    const { method, material } = await contactMaterialFromArchive(module, "material", archive(name));
    assert.equal(method, name.slice(0, 3));
    if (name.endsWith("default")) assert.deepEqual(material, await defaultContactMaterial(module, method));
    same(name, await contactMaterialArchive(module, method, material));
}
const { material: nsc } = await contactMaterialFromArchive(module, "material", archive("nsc"));
assert.deepEqual([nsc.staticFriction, nsc.cohesion, nsc.complianceSpinning], [0.875, 1.5, f(4e-5)]);
const { material: smc } = await contactMaterialFromArchive(module, "material", archive("smc"));
assert.deepEqual([smc.restitution, smc.kt, smc.gt], [f(0.3), 1.2e5, 21]);
const data = await contactMaterialFromArchive(module, "data", archive("data"));
assert.deepEqual(data, { mu: f(0.35), cr: f(0.15), Y: 3.5e8, nu: f(0.28), kn: 1e5, gn: 50, kt: 3e5, gt: 25 });
same("data", await contactMaterialArchive(module, "data", data));
const composite = await contactMaterialFromArchive(module, "nscComposite", archive("composite-nsc"));
assert.deepEqual(composite, await combineContactMaterials(module, "nsc", nsc,
    { ...nsc, staticFriction: 0.9375, rollingFriction: 0.125, cohesion: 2.5 }));
same("composite-nsc", await contactMaterialArchive(module, "nscComposite", composite));
for (const [kind, name] of [["smcComposite", "composite-smc"], ["strategy", "strategy"]]) {
    same(name, await contactMaterialArchive(module, kind));
    assert.equal(await contactMaterialFromArchive(module, kind, archive(name)), undefined);
    await assert.rejects(contactMaterialFromArchive(module, kind, archive("nsc")));
}
for (const text of [edit("nsc", "\"cohesion\": 1.5,", ""), edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": -1.5"),
    edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": 1e39"), edit("smc", "\"poisson_ratio\": 0.35", "\"poisson_ratio\": 1.5"),
    archive("data"), archive("nsc").slice(0, 200), archive("nsc") + " ".repeat(2 << 20)])
    await assert.rejects(contactMaterialFromArchive(module, "material", text));
await assert.rejects(contactMaterialArchive(module, "nsc", { ...nsc, cohesion: -1 }));
await assert.rejects(contactMaterialArchive(module, "nsc", { cohesion: 1 }));
await assert.rejects(contactMaterialArchive(module, "nscComposite", { ...composite, cohesion: -1 }));
await assert.rejects(contactMaterialArchive(module, "plastic", nsc));
await assert.rejects(contactMaterialFromArchive(module, "data", edit("data", "\"gt\": 25", "\"gt\": 1e39")));

// The contactable and the two containers.
async function build(method) {
    const world = await createSystem(module, [0, 0, 0]);
    method === "nsc" ? world.setNsc() : world.setSmc();
    for (const x of [0, 0.9]) world.addBody({ mass: 1, position: [x, 0, 0], radius: 0.5 });
    return world;
}
const touch = { a: 0, b: 1, depth: 0.1, effectiveRadius: 0.25, normal: [1, 0, 0], pointA: [0.5, 0, 0], pointB: [0.4, 0, 0] };
{
    const world = await build("nsc");
    const body = world.contactable(1);
    same("contactable", body.archive());
    body.fromArchive(archive("contactable"));
    assert.throws(() => body.fromArchive(edit("contactable", "E\": 0", "E\": 1")));

    const container = world.createContactContainer();
    assert.equal(container.supportsCheckpoint(), true);
    assert.equal(container.addContact(touch), true);
    for (const text of [edit("container-nsc", "\"min_bounce_speed\": 0.375", "\"min_bounce_speed\": -1"),
        edit("container-nsc", "\"m_tag\": 7", "\"m_tag\": 7.5"), archive("container-smc")]) {
        assert.throws(() => container.fromArchive(text));
        assert.equal(container.numContacts(), 1);
        assert.notEqual(fields(container.archive()).min_bounce_speed, 0.375);
    }
    const item = container.fromArchive(archive("container-nsc"));
    assert.deepEqual(item, { name: "contacts", tag: 7, time: 0.125 });
    assert.equal(container.numContacts(), 0);
    same("container-nsc", container.archive(item));
    container.dispose();
    assert.throws(() => container.archive(item));
    assert.throws(() => container.supportsCheckpoint());

    const smooth = (await build("smc")).createContactContainer();
    same("container-smc", smooth.archive(smooth.fromArchive(archive("container-smc"))));
    assert.throws(() => smooth.fromArchive(archive("container-nsc")));
}

// The feeder, the load container and the indexed items.
{
    const world = await build("nsc");
    const feeder = world.addFeeder(1);
    assert.equal(world.feederSupportsCheckpoint(feeder), true);
    const item = world.feederFromArchive(feeder, archive("feeder"));
    assert.deepEqual(item, { name: "shaker", tag: -3, time: 0 });
    const state = world.feederState(feeder);
    assert.equal(state.object, 1);
    assert.deepEqual(state.vibration.velocity, [1, 2, 3]);
    assert.deepEqual(state.vibration.angularVelocity, [-4, 5, -6]);
    assert.deepEqual(state.vibration.frame.position, [0.5, -0.25, 0.125]);
    same("feeder", world.feederArchive(feeder, item));
    for (const text of [edit("feeder", ",\"w_z\": -6", ""), edit("feeder", "\"e0\": 0.98", "\"e0\": 1.98"), archive("nodes")])
        assert.throws(() => world.feederFromArchive(feeder, text));
    assert.deepEqual(world.feederState(feeder), state);
    assert.throws(() => world.feederArchive(1, item));
    assert.throws(() => world.feederSupportsCheckpoint(1));

    same("loads", world.loadContainerArchive());
    world.loadContainerFromArchive(archive("loads"));
    assert.throws(() => world.loadContainerFromArchive(archive("nodes")));
    const nodes = world.indexedNodesFromArchive(archive("nodes"));
    assert.deepEqual(nodes, { name: "mesh", tag: 11, time: 0 });
    same("nodes", world.indexedNodesArchive(nodes));
    assert.throws(() => world.indexedNodesFromArchive(archive("particles")));
    same("particles", world.indexedParticlesArchive(world.indexedParticlesFromArchive(archive("particles"))));
    assert.throws(() => world.indexedParticlesFromArchive(archive("nodes")));
    // ChPhysicsItem(): tag -1 and time 0; C++ names an object by its identifier.
    const plain = world.physicsItemFromArchive(archive("item"));
    assert.ok(plain.name.startsWith("_obj_") && plain.tag === -1 && plain.time === 0);
    same("item", world.physicsItemArchive(plain));
    assert.throws(() => world.physicsItemFromArchive(archive("nodes")));
    const near = world.proximityContainerFromArchive(archive("proximity"));
    assert.deepEqual(near, { name: "near", tag: 5, time: 0 });
    same("proximity", world.proximityContainerArchive(near));
    for (const text of [edit("proximity", "\"_version\": 1", "\"_version\": 2"), archive("item")])
        assert.throws(() => world.proximityContainerFromArchive(text));
    for (const name of ["a\"b", "a\\b", "a\nb", "a".repeat(4097)]) assert.throws(() => world.indexedNodesArchive({ name }));
    for (const wrong of [{ tag: 1.5 }, { tag: 2 ** 31 }, { time: NaN }, { colour: 1 }])
        assert.throws(() => world.indexedNodesArchive(wrong));
    const longest = { name: "ä".repeat(2048), tag: -(2 ** 31), time: -0.5 };
    assert.deepEqual(world.indexedNodesFromArchive(world.indexedNodesArchive(longest)), longest);
    assert.deepEqual(world.indexedNodesFromArchive(world.indexedNodesArchive()), { name: "", tag: -1, time: 0 });
}

// A checkpoint holds the feeders: the copy goes on as the world does.
{
    const shaken = async () => {
        const world = await createSystem(module, [0, 0, -9.81]);
        world.setNsc();
        world.addBody({ mass: 1, position: [0, 0, -0.5], fixed: true, box: [8, 8, 1] });
        world.addBody({ mass: 1, position: [0, 0, 0.4995], radius: 0.5 });
        return world;
    };
    const world = await shaken(), copy = await shaken();
    const feeder = world.addFeeder(0);
    world.configureFeeder(feeder, { compiledQuirks: true, vibration: { frame: { position: [0.5, -0.2, 0.1],
        rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)] }, velocity: [0.3, 0.1, 0.05], angularVelocity: [0, 0, 0.5] } });
    for (let i = 0; i < 20; i++) world.step(1e-3);
    copy.restore(world.checkpoint());
    assert.deepEqual(copy.feederState(0), world.feederState(feeder));
    for (let i = 0; i < 50; i++) { world.step(1e-3); copy.step(1e-3); }
    assert.deepEqual(copy.state(1), world.state(1));
    assert.ok(Math.hypot(...world.state(1).velocity) > 0.05);
}

// The memory of the instance that read the largest text (2 MiB) and refused one above, and of a full item name.
{
    const { exports: wasm } = await WebAssembly.instantiate(module, {});
    const read = (call, text) => {
        const bytes = new TextEncoder().encode(text);
        const at = wasm.input_buffer(bytes.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
        return call();
    };
    const full = text => text + " ".repeat((2 << 20) - text.length);
    assert.equal(read(() => wasm.contact_material_from_archive(0), full(archive("smc"))), 14);
    assert.equal(read(() => wasm.contact_material_from_archive(0), full(archive("smc")) + " "), -1);
    assert.equal(read(() => wasm.item_from_archive(3, 0), full(archive("nodes"))), 5);
    assert.equal(read(() => wasm.item_from_archive(3, 0), full(archive("nodes")) + " "), 0);
    const bytes = wasm.memory.buffer.byteLength;
    assert.ok(bytes < 96 << 20, `${bytes}`);
    console.log(`contact archives: ${rows.length} documents, Wasm memory ${bytes} bytes`);
}
