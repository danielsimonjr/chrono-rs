// Replay rust/tests/parser-urdf-shapes.csv (src/tests/rust/parser-urdf-shapes.sh) through createUrdfParser in Wasm: the
// visual and collision shapes, bounding boxes, queries, prints and custom processing of the compiled ChParserURDF.
// Then the documented behavior, the refused input and the memory of the largest accepted input.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { URDF_MESH_COLLISION_TYPES, createUrdfParser } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const [text, wedge, csv] = await Promise.all(["urdf", "obj", "csv"].map(e => read(`parser-urdf-shapes.${e}`)));
// The bound of parser_urdf_shapes.rs.
const BOUND = 1e-14; // measured 8.9e-16

function tetra() {
    const corners = [[0, 0, 0], [0.1, 0, 0], [0, 0.2, 0], [0, 0, 0.3]];
    const view = new DataView(new ArrayBuffer(84 + 4 * 50));
    view.setUint32(80, 4, true);
    [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]].forEach((facet, i) => facet.flatMap(k => corners[k])
        .forEach((x, k) => view.setFloat32(84 + 50 * i + 12 + 4 * k, x, true)));
    return new Uint8Array(view.buffer);
}
const meshes = new Map([["wedge.obj", wedge], ["file://parts/tetra.stl", tetra()], ["slab.dae", "no mesh"]]);
const options = { filename: "shapes.urdf", meshes, compiledQuirks: true };
const multiply = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const about = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const pose = z => ({ position: [0.1, -0.2, z], rotation: multiply(about([1, 0, 0], 0.2), about([0, 0, 1], 0.4)) });
const RUBBER = { mu: 0.9, cr: 0.4, Y: 3e6, nu: 0.45, kn: 1e5, gn: 30, kt: 2e4, gt: 7 };
const ICE = { mu: 0.05, cr: 0.1, Y: 9e9, nu: 0.33, kn: 3e5, gn: 11, kt: 4e4, gt: 13 };

const results = new Map();
let parser, made, lines, ends, robots = [], largest = 0, count = 0;
function same(actual, expected, line) {
    assert.equal(actual.length, expected.length, line);
    actual.forEach((v, i) => {
        const e = Number(expected[i]), error = Math.abs(v - e) / (Math.abs(e) > 1e3 ? Math.abs(e) : 1);
        assert.ok(error <= BOUND, `${v} vs ${e} in ${line}`);
        largest = Math.max(largest, error);
    });
}
const frame = (f, like) => {
    const s = f.rotation.reduce((sum, v, i) => sum + v * Number(like[i]), 0) < 0 ? -1 : 1;
    return [...f.position, ...f.rotation.map(v => s * v)];
};
const corners = b => [...b.min, ...b.max];
const split = s => s.split("\n").slice(0, -1);

async function start(number, method) {
    parser = number === 4 ? robots.at(-1).addRobot(text, options) : await createUrdfParser(module, text, options);
    parser.setRootInitPose(pose(number === 4 ? 1.5 : 0.5));
    if (number === 1) {
        parser.setDefaultContactMaterial(ICE);
        parser.setBodyContactMaterial("arm", RUBBER);
        parser.setBodyContactMaterial("tip", {});
    }
    if (number === 2) {
        parser.setAllBodiesMeshCollisionType("convexHull");
        parser.enableCollisionVisualization();
    }
    if (number === 3) {
        for (const body of ["base", "slab"]) parser.setBodyMeshCollisionType(body, "nodeCloud");
        parser.setBodyMeshCollisionType("tip", "convexHull");
        parser.setJointActuationType("hinge", "speed");
    }
    made = parser.populate(number === 4 ? {} : { contactMethod: method === 1 ? "smc" : "nsc" });
    results.set(parser, made);
    if (number < 4) ends = [];
    ends.push(...made.joints.map(j => [j.name, ...j.bodies]));
    robots.push(parser);
    const bodies = parser.printChronoBodies();
    lines = [split(made.warnings.join("")), split(bodies), split(parser.printChronoJoints()),
        // The stream of the second print is left aligned.
        split(bodies.replace("                       base", "  base                     ")), [], []];
    if (number === 0) {
        let seen = "";
        // An empty change keeps the elements as they are.
        assert.equal(parser.customProcess("gazebo", () => {}), parser.customProcess("none", () => assert.fail()));
        const document = parser.customProcess("gazebo", (element, world) => {
            assert.equal(world, parser.world);
            seen += print(element) + "\n";
            element.attributes.bodies = String(world.bodyCounts?.().bodies ?? made.bodies.length);
            element.content.push({ name: "note", content: ['a < b & "c"'] });
        });
        lines[4] = split(seen);
        lines[5] = split(document);
    }
}

// The XMLPrinter of the fixture's elements.
function print({ name, attributes, content }, indent = "") {
    const escape = s => s.replaceAll("&", "&amp;").replaceAll("<", "&lt;").replaceAll(">", "&gt;");
    const head = Object.entries(attributes).map(([k, v]) =>
        ` ${k}="${escape(v).replaceAll('"', "&quot;").replaceAll("'", "&apos;")}"`).join("");
    if (content.length === 0) return `${indent}<${name}${head}/>`;
    if (typeof content[0] === "string") return `${indent}<${name}${head}>${escape(content[0])}</${name}>`;
    const inner = content.map(c => c.comment === undefined ? print(c, `${indent}    `) : `${indent}    <!--${c.comment}-->`);
    return [`${indent}<${name}${head}>`, ...inner, `${indent}</${name}>`].join("\n");
}

// The body of a row: for first_NAME that of the first robot with what the second one has given it.
function shapesOf(name) {
    if (!name.startsWith("first_")) return [made.bodies.find(b => b.name === name)?.visuals, () => parser.collisionShapes(name)];
    const first = robots.at(-2), link = name.slice(6), id = first.body(link);
    const added = made.merged.find(b => b.id === id);
    return [[...results.get(first).bodies.find(b => b.id === id).visuals, ...added?.visuals ?? []], () => {
        const model = first.collisionShapes(link), more = added && parser.collisionShapes(link, { merged: true });
        if (!more) return model;
        const [a, b] = [model.localBoundingBox, more.localBoundingBox];
        return { shapes: [...model.shapes, ...more.shapes], localBoundingBox: {
            min: a.min.map((v, i) => Math.min(v, b.min[i])), max: a.max.map((v, i) => Math.max(v, b.max[i])) } };
    }];
}

for (const line of split(csv)) {
    count++;
    const f = line.split(",");
    if (f[0] === "text") {
        assert.equal(lines[f[2]].shift(), line.split(",").slice(3).join(","), line);
    } else if (f[0] === "case") {
        assert.ok(!lines || lines.every(l => l.length === 0));
        await start(Number(f[1]), Number(f[2]));
    } else if (f[0] === "visual") {
        const v = shapesOf(f[2])[0][f[3]];
        assert.equal(v.kind, ["box", "cylinder", "sphere", "mesh"][f[4]]);
        let rest = f.slice(12);
        const size = v.size ?? v.scale ?? (v.length === undefined ? [v.radius] : [v.radius, v.length]);
        if (v.kind === "mesh") assert.equal(v.filename, rest.shift());
        same([...frame(v, f.slice(8, 12)), ...size, ...(v.color ?? [])], [...f.slice(5, 12), ...rest.slice(0, size.length + (v.color ? 3 : 0))], line);
        rest = rest.slice(size.length);
        assert.equal(rest[3] ?? "", v.texture ?? "");
        assert.equal(rest.length, v.color ? 4 : 0);
    } else if (f[0] === "collision") {
        const s = shapesOf(f[2])[1]().shapes[f[3]];
        const code = { sphere: 0, box: 2, cylinder: 4 }[s.type];
        if (code !== undefined) assert.equal(code, Number(f[4]));
        const size = s.type === "triangleMesh" ? [s.parameters[2]] : s.type === "convexHull" ? [] : s.parameters;
        const m = s.material;
        same([...frame(s, f.slice(8, 12)), ...size, ...Object.values(m)], f.slice(5), line);
    } else if (f[0] === "point") {
        const { type, parameters } = shapesOf(f[2])[1]().shapes[f[3]];
        const at = (type === "triangleMesh" ? 5 : 0) + 3 * f[4];
        same(parameters.slice(at, at + 3), f.slice(5), line);
    } else if (f[0] === "bounds") {
        same(corners(shapesOf(f[2])[1]().localBoundingBox), f.slice(3), line);
    } else if (f[0] === "geometry") {
        const g = parser.collisionGeometry(f[2]);
        same([g.boxes.length, g.cylinders.length, g.spheres.length, g.meshes.length, ...Object.values(g.materials[0])], f.slice(3), line);
    } else if (f[0] === "gbox") {
        const [box] = parser.collisionGeometry(f[2]).boxes;
        same([...frame(box, f.slice(6, 10)), ...box.dimensions], f.slice(3), line);
    } else if (f[0] === "gpoint") {
        const { positions } = parser.collisionGeometry(f[2]).meshes[f[3]];
        same(Array.from(positions.subarray(3 * f[4], 3 * f[4] + 3)), f.slice(5), line);
    } else if (f[0] === "aabb") {
        same([...corners(parser.visualizationBoundingBox()), ...corners(parser.collisionBoundingBox())], f.slice(2), line);
    } else if (f[0] === "query") {
        const body = parser.body(f[2]), link = parser.link(f[2]);
        assert.equal(body === null ? -1 : parser.world.bodyTag(body), Number(f[3]), line);
        assert.equal(link === null ? -1 : made.joints.findIndex(j => j.name === link.name), Number(f[4]), line);
        assert.equal(+(parser.motor(f[2]) !== null), Number(f[5]), line);
        assert.equal(+(parser.collisionGeometry(f[2]) !== null), Number(f[6]), line);
    } else if (f[0] === "ends") {
        const end = ends.shift();
        assert.deepEqual(end, [f[2], Number(f[3]), Number(f[4])]);
        ends.push(end);
    } else assert.fail(line);
}
assert.ok(lines.every(l => l.length === 0));
assert.deepEqual(made.merged.map(b => b.name), ["arm"]);
// The replay fails for a changed value.
assert.throws(() => same([1], [1 + 1e-13], "changed"));
console.log(`${count} rows, largest difference ${largest}`);

// The documented behavior: the wedge is scaled and placed once, and the second robot has its own bodies.
const inertia = "<inertial><mass value='1'/><inertia ixx='1' ixy='0' ixz='0' iyy='1' iyz='0' izz='1'/></inertial>";
const single = shape => `<robot name="r"><link name="a">${inertia}<collision><origin xyz="0 0 1" rpy="0 0 1.5707963267948966"/>
    <geometry>${shape}</geometry></collision></link></robot>`;
const mesh = single('<mesh filename="wedge.obj" scale="2 1 1"/>');
const obj = new Map([["wedge.obj", wedge]]);
const one = await createUrdfParser(module, mesh, { meshes: obj });
one.populate();
const box = one.collisionShapes("a").localBoundingBox;
for (const [i, v] of [-0.102, -0.002, 0.998, 0.002, 0.402, 1.152].entries()) assert.ok(Math.abs(corners(box)[i] - v) < 5e-8); // measured 6e-9
const two = one.addRobot(mesh, { meshes: obj });
assert.equal(two.world, null);
two.populate();
assert.deepEqual([one.rootBody(), two.rootBody(), one.body("a"), two.body("a")], [0, 1, 0, 1]);
assert.equal(two.world, one.world);
one.world.state(1);

// A sole shape at the frame of its link comes to rest on a floor when its collision is on.
const ball = await createUrdfParser(module, `<robot name="r"><link name="a">${inertia}<collision><geometry><sphere radius="0.5"/>
    </geometry></collision></link></robot>`);
ball.populate({ gravity: [0, 0, -9.81] });
ball.world.addBody({ position: [0, 0, -1], box: [9, 9, 1], fixed: true });
ball.world.setCollisionEnabled(0, true);
for (let i = 0; i < 100; i++) ball.world.step(1e-3);
assert.ok(Math.abs(ball.world.state(0).velocity[2]) < 2e-5); // measured 3.8e-6

// Refused calls change nothing.
const refused = await createUrdfParser(module, text, { filename: "shapes.urdf", meshes });
const throws = run => assert.throws(run, RangeError);
const bad = [() => refused.setRootInitPose({ position: [NaN, 0, 0] }), () => refused.setRootInitPose({ rotation: [0, 0, 0, 0] }),
    () => refused.setRootInitPose({ position: [1e300, 1e308, Infinity] }),
    () => refused.setBodyMeshCollisionType("none", "convexHull"), () => refused.setBodyMeshCollisionType("arm", "hull"),
    () => refused.setAllBodiesMeshCollisionType(1), () => refused.setDefaultContactMaterial({ mu: -1 }),
    () => refused.setDefaultContactMaterial({ Y: 1e300 }), () => refused.setDefaultContactMaterial({ friction: 1 }),
    () => refused.setBodyContactMaterial("none", ICE), () => refused.setMotorFunction("hinge", { kind: "constant", value: 1 }),
    () => refused.customProcess("gazebo", () => assert.fail()), () => refused.printChronoBodies(),
    () => refused.populate({ gravity: [0, 0, NaN] }), () => refused.populate({ contactMethod: "dem" }), () => refused.populate({ dt: 1 })];
bad.forEach(throws);
assert.deepEqual([refused.world, refused.rootBody(), refused.body("arm"), refused.link("hinge"), refused.collisionShapes("arm"),
    refused.collisionGeometry("arm"), refused.collisionBoundingBox()], Array(7).fill(null));
throws(() => refused.addRobot("<robot/>"));
throws(() => refused.addRobot(mesh, { meshes: new Map([["other.obj", wedge]]) }));
refused.setJointActuationType("hinge", "force");
const fresh = await createUrdfParser(module, text, { filename: "shapes.urdf", meshes });
fresh.setJointActuationType("hinge", "force");
assert.deepEqual(refused.populate(), fresh.populate());
for (const body of ["base", "arm", "slab"]) assert.deepEqual(refused.collisionShapes(body), fresh.collisionShapes(body));
assert.deepEqual(refused.world.referenceFrame(0), fresh.world.referenceFrame(0));
for (const run of [() => refused.populate(), () => refused.setRootInitPose(), () => refused.setDefaultContactMaterial(ICE),
    () => refused.enableCollisionVisualization(), () => refused.setAllBodiesMeshCollisionType(URDF_MESH_COLLISION_TYPES[0]),
    () => refused.setAllJointsActuationType("speed"), () => refused.setMotorFunction("hinge", { kind: "constant", value: NaN }),
    () => refused.setMotorFunction("shelf", { kind: "constant", value: 1 }), () => refused.setMotorFunction("none", { kind: "constant", value: 1 })]) throws(run);
// A change that is no XML is refused, and one that throws ends the processing.
throws(() => refused.customProcess("gazebo", e => { e.name = "1"; }));
throws(() => refused.customProcess("gazebo", e => { e.attributes.k = 1; }));
throws(() => refused.customProcess("gazebo", e => { e.content.push(e); }));
throws(() => refused.customProcess("gazebo", e => { e.content.push({ comment: "a-->b" }); }));
assert.throws(() => refused.customProcess("gazebo", () => { throw new Error("stop"); }), /stop/);
assert.equal(refused.customProcess("gazebo", () => {}), fresh.customProcess("gazebo", () => {}));
// The queries end with the world of the parser.
refused.world.reset([0, 0, 0]);
assert.deepEqual([refused.rootBody(), refused.body("arm"), refused.link("hinge"), refused.collisionShapes("arm")], [null, null, null, null]);
throws(() => refused.setMotorFunction("hinge", { kind: "constant", value: 1 }));
throws(() => refused.printChronoJoints());

const tiny = "<robot name='r'><link name='a'/></robot>";
// The largest accepted input stays below 96 MiB, and one more is refused.
const LIMIT = 96 * 2 ** 20;
const { instantiate } = WebAssembly;
let instance;
WebAssembly.instantiate = async (...args) => (instance = await instantiate(...args));
// n vertices and n triangles in few bytes.
const heap = n => Array.from({ length: n }, (_, i) => `v ${i % 7} ${i % 3} ${i % 2}\n`).join("") + "f 1 2 3\n".repeat(n);
for (const [type, n] of [["triangleMesh", 100_000], ["convexHull", 100_000], ["nodeCloud", 9_999]]) {
    const large = await createUrdfParser(module, mesh, { meshes: new Map([["wedge.obj", heap(n).padEnd(1 << 23, "\n")]]) });
    large.setAllBodiesMeshCollisionType(type);
    large.populate();
    assert.equal(large.collisionGeometry("a").meshes[0].positions.length, 3 * n);
    large.collisionShapes("a");
    const more = large.addRobot(mesh, { meshes: obj });
    more.setAllBodiesMeshCollisionType(type);
    throws(() => more.populate());
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`${type}: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
    const over = await createUrdfParser(module, mesh, { meshes: new Map([["wedge.obj", heap(n + 1)]]) });
    over.setAllBodiesMeshCollisionType(type);
    throws(() => over.populate());
    assert.equal(over.world, null);
}
// The largest text with the largest meshes and the most shapes, then with a comment whose quotes double in the exchange
// with custom processing.
const full = (extra, tail = "") => {
    const body = `<collision><geometry><mesh filename="wedge.obj"/></geometry></collision>${extra}`;
    return `<robot name="r"><link name="a">${inertia}${body}</link>${tail}</robot>`.padEnd(1 << 23, "\n");
};
const sphere = "<collision><geometry><sphere radius='1'/></geometry></collision>";
const files = new Map([["wedge.obj", heap(100_000).padEnd(1 << 23, "\n")]]);
for (const [name, input, accepted] of [["shapes", full(sphere.repeat(9_999)), true], ["one shape more", full(sphere.repeat(10_000)), false],
    ["comment", full("", `<gazebo><!--${'"'.repeat(8_300_000)}--></gazebo>`), true]]) {
    const large = await createUrdfParser(module, input, { meshes: files });
    if (accepted) {
        large.populate();
        large.collisionShapes("a");
        large.customProcess("gazebo", () => {});
        large.xmlString();
    } else throws(() => large.populate());
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`${name}: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
}
// Custom processing takes 220 000 items: attributes, texts, comments and the two ends of each element. Every kind of item
// next to the largest meshes and the most shapes, read and written back.
const attributes = n => Array.from({ length: n }, (_, i) => ` a${i}=""`).join("");
const rest = sphere.repeat(9_999);
// The robot and link have a name, the link holds the inertia of 13 items, the mesh of 7 and spheres of 7, then the gazebo
// element.
const taken = 3 + 3 + 13 + 7 + 9_999 * 7 + 2;
const free = 220_000 - taken;
const kinds = { attributes: [attributes, 1], comments: [n => `>${"<!---->".repeat(n)}`, 1],
    texts: [n => `>${"x<!---->".repeat(n)}`, 2] };
for (const [name, [items, size]] of Object.entries(kinds)) {
    for (const over of [0, 1]) {
        const inside = items(Math.floor(free / size) + over);
        const tail = `<gazebo${inside}${name === "attributes" ? "/>" : "</gazebo>"}`;
        const large = await createUrdfParser(module, full(rest, tail), { meshes: files });
        large.populate();
        const run = () => large.customProcess("gazebo", () => {});
        if (over) throws(run);
        else {
            const before = run();
            throws(() => large.customProcess("gazebo", e => { e.attributes.more = "1"; e.attributes.again = "2"; }));
            assert.equal(run(), before);
        }
        const bytes = instance.exports.memory.buffer.byteLength;
        console.log(`${name}${over ? ", one more" : ""}: ${bytes / 2 ** 20} MiB`);
        assert.ok(bytes < LIMIT);
    }
}
// The reader takes 100 000 elements: the robot, the link, three of the inertia, three of each shape, the gazebo element and
// these.
const nested = 100_000 - 2 - 3 - 3 * 10_000 - 1;
const elements = n => full(rest, `<gazebo>${"<b/>".repeat(n)}</gazebo>`);
await assert.rejects(createUrdfParser(module, elements(nested + 1), { meshes: files }), RangeError);
{
    const large = await createUrdfParser(module, elements(nested), { meshes: files });
    large.populate();
    const before = large.customProcess("gazebo", () => {});
    throws(() => large.customProcess("gazebo", e => { e.content.push({ name: "b" }); }));
    assert.equal(large.customProcess("gazebo", () => {}), before);
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`elements: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
}
// The largest change that is read, then one more: of the text, and of the items next to the most shapes. In the second
// robot of a world the document has no shapes, and all its items can be changed.
const quotes = n => e => { e.content = ['"'.repeat(n)]; };
const many = n => e => { for (let i = 0; i < n; i++) e.attributes[`a${i}`] = ""; };
const plain = '<robot name="s"><link name="b"/><gazebo/></robot>';
for (const [name, input, change, most, fits] of [["text", full(rest, "<gazebo/>"), quotes, 8_388_000, false],
    ["attributes", full(rest, "<gazebo/>"), many, free, true], ["second text", null, quotes, 8_388_000, true],
    ["second attributes", null, many, 220_000 - 3 - 3 - 2, true]]) {
    for (const over of [0, 1000]) {
        const large = await createUrdfParser(module, input ?? full(rest).trimEnd(), { meshes: files });
        large.populate();
        const last = input ? large : large.addRobot(plain);
        if (!input) last.populate();
        const run = () => last.customProcess("gazebo", change(most + over));
        if (over || !fits) throws(run);
        else assert.ok(run().length > most);
        const bytes = instance.exports.memory.buffer.byteLength;
        console.log(`change of ${name}${over ? ", more" : ""}: ${bytes / 2 ** 20} MiB`);
        assert.ok(bytes < LIMIT);
    }
}

// One custom processing runs at a time, so the documents of 16 robots do not add up. The refused call leaves the one that
// runs as it was.
{
    const first = await createUrdfParser(module, plain);
    const second = first.addRobot(plain);
    first.populate();
    second.populate();
    const inside = [];
    const changed = first.customProcess("gazebo", e => {
        for (const robot of [first, second]) throws(() => robot.customProcess("gazebo", () => inside.push(robot)));
        e.attributes.k = "1";
    });
    assert.deepEqual(inside, []);
    assert.ok(changed.includes('<gazebo k="1"/>'));
    // The next one starts after an end and after an exception.
    assert.throws(() => first.customProcess("gazebo", () => { throw new TypeError("stop"); }), TypeError);
    second.customProcess("gazebo", e => inside.push(e));
    assert.equal(inside.length, 1);
}

// The links of the robots of one world: 1,000 in one robot next to the largest meshes, the most shapes and the most
// items, then in 16 robots, each with one more.
const crew = (n, kind, body = "", tail = "") => {
    const links = Array.from({ length: n - 1 }, (_, i) => `<link name="${i}">${inertia}</link>`
        + `<joint name="${i}" type="${kind}"><parent link="a"/><child link="${i}"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>`);
    return `<robot name="r"><link name="a">${inertia}${body}</link>${links.join("")}${tail}</robot>`;
};
await assert.rejects(createUrdfParser(module, crew(1001, "revolute")), RangeError);
// A link and its joint have 39 items.
const crowded = `<gazebo${attributes(free - 999 * 39)}/>`;
for (const [kind, type] of [["revolute", null], ["prismatic", "position"], ["revolute", "speed"], ["revolute", "force"], ["floating", null]]) {
    const body = `<collision><geometry><mesh filename="wedge.obj"/></geometry></collision>${rest}`;
    const large = await createUrdfParser(module, crew(1000, kind, body, crowded).padEnd(1 << 23, "\n"), { meshes: files });
    if (type) large.setAllJointsActuationType(type);
    large.populate();
    large.collisionShapes("a");
    large.customProcess("gazebo", () => {});
    large.printChronoBodies();
    large.printChronoJoints();
    throws(() => large.addRobot(tiny));
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`1000 links, ${kind}, ${type}: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
}
{
    const first = await createUrdfParser(module, crew(62, "revolute"));
    const robots = [first];
    for (let i = 1; i < 15; i++) robots.push(first.addRobot(crew(62, "revolute")));
    throws(() => first.addRobot(crew(71, "revolute")));
    robots.push(first.addRobot(crew(70, "revolute")));
    for (const robot of robots) robot.populate();
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`1000 links of 16 robots: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
}

// The largest change of a text after the largest queries, with a mesh that is a visual and a collision shape and the most
// links.
for (const [n, type] of [[1, "triangleMesh"], [1, "convexHull"], [1000, "triangleMesh"], [1000, "convexHull"]]) {
    const file = '<geometry><mesh filename="wedge.obj"/></geometry>';
    const both = `<collision>${file}</collision><visual>${file}</visual>${sphere.repeat(9_998)}`;
    const large = await createUrdfParser(module, crew(n, "prismatic", both, "<gazebo/>").padEnd(1 << 23, "\n"), { meshes: files });
    large.setAllJointsActuationType("position");
    large.setAllBodiesMeshCollisionType(type);
    large.populate();
    large.collisionShapes("a");
    large.collisionGeometry("a");
    throws(() => large.customProcess("gazebo", quotes(8_300_000)));
    const bytes = instance.exports.memory.buffer.byteLength;
    console.log(`${n} links, ${type}, change of text: ${bytes / 2 ** 20} MiB`);
    assert.ok(bytes < LIMIT);
}

// The limits of the robots of one world: 16 parsers, 8 MiB of URDF text and 8 MiB of mesh files that wait for populate.
const crowd = await createUrdfParser(module, tiny);
for (let i = 1; i < 16; i++) crowd.addRobot(tiny);
throws(() => crowd.addRobot(tiny));
const wide = await createUrdfParser(module, tiny.padEnd(1 << 22, "\n"));
// The parser holds its text with one more line end.
throws(() => wide.addRobot(tiny.padEnd(1 << 22, "\n")));
wide.addRobot(tiny.padEnd((1 << 22) - 1, "\n"));
throws(() => wide.addRobot(tiny));
const files3 = (a, b) => new Map([["a.obj", wedge.padEnd(a, "\n")], ["b.obj", wedge.padEnd(b, "\n")]]);
const shared = single('<mesh filename="a.obj"/>').replace("</collision>",
    '</collision><visual><geometry><mesh filename="b.obj"/></geometry></visual>');
const [half, quarter] = [1 << 22, 1 << 21];
const waiting = await createUrdfParser(module, shared, { meshes: files3(quarter, quarter) });
throws(() => waiting.addRobot(shared, { meshes: files3(quarter, quarter + 1) }));
const next = waiting.addRobot(shared, { meshes: files3(quarter, quarter) });
throws(() => waiting.addRobot(shared, { meshes: new Map([["a.obj", wedge]]) }));
// The files of a robot are free after populate.
waiting.populate();
next.populate();
waiting.addRobot(shared, { meshes: files3(half, half) }).populate();
await assert.rejects(createUrdfParser(module, mesh, { meshes: new Map([["wedge.obj", " ".repeat((1 << 23) + 1)]]) }), RangeError);
