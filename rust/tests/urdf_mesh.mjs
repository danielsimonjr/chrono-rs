// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseUrdf } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-10, actual + " != " + expected);
const gravity = [0, 0, 0], dt = 0.001;
const inertia = `<inertial><mass value="1"/>
    <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>`;
function slider(name, x, geometry, origin = "") {
    return `<link name="${name}">${inertia}
        <collision>${origin}<geometry>${geometry}</geometry></collision></link>
        <joint name="${name}" type="prismatic"><parent link="rail"/><child link="${name}"/>
        <origin xyz="${x} 0 0"/><axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="0"/></joint>`;
}
const rail = parts => `<robot name="press"><link name="rail">${inertia}</link>${parts}</robot>`;
const sphere = '<sphere radius="0.5"/>';
// One triangle in three formats. No vertex is inside the probe, so a
// vertex-only representation could not detect any of the contacts.
const obj = "v -2 -2 0.25\nv 2 -2 0.25\nv 0 2 0.25\nf 1 2 3";
const stl = new TextEncoder().encode(`solid plate
facet normal 0 0 1
outer loop
vertex -2 -2 0.25
vertex 2 -2 0.25
vertex 0 2 0.25
endloop
endfacet
endsolid plate`);
const dae = `<COLLADA><asset><unit meter="0.25"/><up_axis>Z_UP</up_axis></asset>
    <library_geometries><geometry id="plate"><mesh>
    <source id="src"><float_array id="a" count="9">-8 -8 1 8 -8 1 0 8 1</float_array>
    <technique_common><accessor source="#a" count="3" stride="3"/></technique_common></source>
    <vertices id="v"><input semantic="POSITION" source="#src"/></vertices>
    <triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
    </mesh></geometry></library_geometries></COLLADA>`;

for (const [ext, asset, primitive, count] of [
    ["OBJ", obj, sphere, 1],
    ["stl", stl, '<box size="1 1 1"/>', 4],
    ["dae", dae, '<cylinder radius="0.5" length="1"/>', 2],
]) {
    // Reflection reverses the winding. Scale, rotation and translation
    // bring the surface to x = 0.75 in the frame of the rail.
    const key = "package://tool/plaqué." + ext;
    const panel = slider("panel", 0, `<mesh filename="${key}" scale="-2 1 2"/>`,
        '<origin xyz="0.25 0 0" rpy="0 1.5707963267948966 0"/>');
    const xml = rail(panel + slider("probe", 1.125, primitive));
    const model = await parseUrdf(module, xml, new Map([[key, asset]]));
    const [shape] = model.links.get("panel").collisions;
    assert.equal(shape.vertexCount, 3);
    assert.deepEqual(shape.scale, [-2, 1, 2]);
    assert.deepEqual(model.selfPairs(), []);
    const pairs = model.selfPairs({ meshes: true });
    assert.deepEqual(pairs, [["panel", "probe"]]);
    const root = { position: [1, -1, 8], rotation: [0.5, 0.5, 0.5, 0.5] };
    const pose = model.forward(new Map(), root);
    const velocity = new Map([["panel", 0.25], ["probe", -0.25]]);
    for (const order of [pairs, [["probe", "panel"]]]) {
        const selfContact = { pairs: order, stiffness: 800, damping: 20 };
        const options = { gravity, velocity, selfContact };
        const loads = pose.selfLoads(options);
        assert.equal(loads.contacts, count);
        near(loads.maxDepth, 0.125);
        // Each point contributes 100 N from penetration and 10 N from
        // damping. Internal forces cancel, leaving the base at rest.
        const force = 110 * count;
        near(loads.effort.get("panel"), -force);
        near(loads.effort.get("probe"), force);
        const fixed = pose.step(dt, options);
        const floating = pose.stepFloating(dt, options);
        near(Math.hypot(...floating.linear, ...floating.angular), 0);
        const speed = force * dt - 0.25;
        for (const motion of [fixed, floating]) {
            near(motion.velocity.get("probe"), speed);
            near(motion.velocity.get("panel"), -speed);
            near(motion.position.get("probe"), dt * speed);
            near(motion.position.get("panel"), -dt * speed);
        }
    }
    const selfContact = { pairs, stiffness: 800 };
    const back = model.forward(new Map([["probe", -0.75]]));
    const clear = model.forward(new Map([["probe", 0.25]]));
    near(back.selfLoads({ selfContact }).effort.get("probe"), -100 * count);
    assert.equal(clear.selfLoads({ selfContact }).contacts, 0);
    near(pose.selfLoads({ selfContact }).effort.get("probe"), 100 * count);
}

// One supplied asset resolves both instances. Missing and unsupported
// geometry stays out of generated candidates and fails on explicit use.
{
    const mesh = '<mesh filename="plate.obj"/>';
    const model = await parseUrdf(module, rail(
        slider("west", -0.4375, sphere) + slider("panel", 0, mesh) +
        slider("east", 0.4375, sphere) + slider("copy", 0, mesh) +
        slider("missing", 0, '<mesh filename="missing.obj"/>') + slider("unknown", 0, "<plane/>")
    ), new Map([["plate.obj", obj]]));
    for (const meshes of ["true", 1, 0, null, {}, []]) {
        assert.throws(() => model.selfPairs({ meshes }), RangeError);
    }
    for (const invalid of [true, null, []]) assert.throws(() => model.selfPairs(invalid), RangeError);
    const pairs = model.selfPairs();
    assert.deepEqual(pairs, [["west", "east"]]);
    assert.deepEqual(model.selfPairs({ meshes: false }), pairs);
    assert.deepEqual(model.selfPairs({ meshes: true }), [
        ["west", "panel"], ["west", "east"], ["west", "copy"],
        ["panel", "east"], ["east", "copy"],
    ]);
    const pose = model.forward();
    for (const bad of [["panel", "copy"], ["west", "missing"], ["unknown", "east"]]) {
        const selfContact = { pairs: [...pairs, bad], stiffness: 800 };
        assert.throws(() => pose.selfLoads({ selfContact }), RangeError);
        assert.throws(() => pose.step(dt, { selfContact }), RangeError);
        assert.throws(() => pose.stepFloating(dt, { selfContact }), RangeError);
    }
    const loads = pose.selfLoads({ selfContact: { pairs, stiffness: 800 } });
    assert.equal(loads.contacts, 1);
    near(loads.effort.get("west"), -100);
    near(loads.effort.get("east"), 100);
}
