// Replay rust/tests/parser-urdf.csv (src/tests/rust/parser-urdf.sh) through createUrdfParser in Wasm: the XML string, the
// names, the model tree and the text of the print functions of the compiled ChParserURDF for four models. Text agrees
// byte for byte and numbers to 1e-15, as in the native test parser_urdf.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { URDF_ACTUATION_TYPES, createUrdfParser } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const fixture = (await read("parser-urdf.csv")).split("\n").slice(0, -1);
const rover = await read("parser-urdf.urdf");
const models = [rover, ...await Promise.all(["urdf/box.urdf", "robot/r2d2/r2d2.urdf", "robot/robosimian/rs.urdf"]
    .map(path => read(`../../data/${path}`)))];
const TOLERANCE = 1e-15;
const pose = f => [...f.position, ...f.rotation];
const shapeRow = s => [["sphere", "box", "cylinder", "mesh"].indexOf(s.kind), ...pose(s.origin),
    ...(s.kind === "sphere" ? [s.radius, 0, 0] : s.kind === "cylinder" ? [s.radius, s.length, 0] : s.size ?? s.scale), s.filename ?? "-"];
// An optional record as a flag and its values, 0 when absent.
const record = (r, names) => [+(r !== null), ...names.map(n => r?.[n] ?? 0)];
function treeRows(m) {
    const none = { mass: 0, origin: { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, inertia: [[0, 0, 0], [0, 0, 0], [0, 0, 0]] };
    const rows = m.materials.map(x => ["material", x.name, ...x.color, x.texture || "-"]);
    for (const l of m.links) {
        const i = l.inertial ?? none, t = i.inertia;
        rows.push(["link", l.name, l.parent ?? "-", l.children.length, +(l.inertial !== null), i.mass, ...pose(i.origin),
            t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]]);
        for (const v of l.visuals) {
            rows.push(["visual", l.name, ...shapeRow(v), v.material?.name ?? "-", ...(v.material?.color ?? [])]);
        }
        for (const c of l.collisions) rows.push(["collision", l.name, ...shapeRow(c)]);
    }
    const types = ["revolute", "continuous", "prismatic", "planar", "floating", "fixed"];
    for (const j of m.joints) {
        const edge = v => [+(v !== null), v ?? 0];
        const c = j.calibration ?? { rising: null, falling: null };
        rows.push(["joint", j.name, types.indexOf(j.type), j.parent, j.child, ...pose(j.origin), ...j.axis,
            ...record(j.limits, ["lower", "upper", "effort", "velocity"]),
            ...record(j.safety, ["softLowerLimit", "softUpperLimit", "kPosition", "kVelocity"]),
            +(j.calibration !== null), ...edge(c.rising), ...edge(c.falling), ...record(j.dynamics, ["damping", "friction"]),
            +(j.mimic !== null), j.mimic?.joint ?? "-", j.mimic?.multiplier ?? 0, j.mimic?.offset ?? 0]);
    }
    return rows;
}
let largest = 0, records = 0;
function compare(row, want) {
    const fields = want.split(",");
    assert.equal(row.length, fields.length, want);
    row.forEach((v, i) => {
        if (typeof v === "string") return assert.equal(v, fields[i]);
        const error = Math.abs(v - Number(fields[i]));
        assert.ok(error <= TOLERANCE, `${v} vs ${fields[i]} in ${want}`);
        largest = Math.max(largest, error);
    });
}
for (const [i, text] of models.entries()) {
    const lines = kind => fixture.filter(l => l.startsWith(`${i},${kind},`)).map(l => l.slice(`${i},${kind},`.length) + "\n").join("");
    const parser = await createUrdfParser(module, text, { filename: "robot.urdf" });
    assert.equal(parser.filename, "robot.urdf");
    const bytes = new TextEncoder().encode(parser.xmlString());
    let hash = 0xcbf29ce484222325n;
    for (const c of bytes) hash = BigInt.asUintN(64, (hash ^ BigInt(c)) * 0x100000001b3n);
    assert.equal(lines("xml"), `${bytes.length},${hash}\n`);
    assert.equal(lines("names"), `${parser.name},${parser.model.name}\n`);
    assert.equal(lines("tree"), parser.printModelBodyTree());
    assert.equal(lines("bodies"), parser.printModelBodies());
    assert.equal(lines("joints"), parser.printModelJoints());
    const kinds = ["material", "link", "visual", "collision", "joint"];
    const want = fixture.filter(l => l.startsWith(`${i},`) && kinds.includes(l.split(",")[1])).map(l => l.slice(2));
    const rows = treeRows(parser.model);
    assert.equal(rows.length, want.length);
    rows.forEach((row, k) => compare(row, want[k]));
    records += rows.length;
    // The replay fails for a changed value.
    const changed = rows.at(-1).with(-1, 1e-9);
    assert.throws(() => compare(changed, want.at(-1)));
    const first = parser.model.joints.find(j => ["revolute", "continuous", "prismatic"].includes(j.type));
    if (first) {
        parser.setJointActuationType(first.name, "speed");
        assert.equal(lines("joints1"), parser.printModelJoints());
    }
}
console.log(`${records} records of the model trees, largest difference ${largest}`);

// A refused setting changes nothing.
const parser = await createUrdfParser(module, rover);
const before = parser.printModelJoints();
for (const name of ["bracket_mount", "slider", "tether", "none", ""]) {
    assert.throws(() => parser.setJointActuationType(name, "force"), RangeError);
}
assert.throws(() => parser.setJointActuationType("shoulder", "torque"), RangeError);
assert.throws(() => parser.setAllJointsActuationType("torque"), RangeError);
assert.equal(parser.printModelJoints(), before);
for (const type of URDF_ACTUATION_TYPES) parser.setAllJointsActuationType(type);
assert.equal(parser.printModelJoints().split("[A]").length, 5);
const { links } = parser.model;
assert.deepEqual(links.filter(l => l.discarded).map(l => l.name), ["bracket", "tag"]);

// Refused texts name their cause, and the limits hold at their edge.
const robot = body => `<robot name="r">${body}</robot>`;
for (const [body, cause] of [["", /no root link/], ["<link name='a'/><link name='b'/>", /multiple root/],
    ["<link name='a'/><link name='b'/><joint name='j' type='revolute'><parent link='a'/><child link='b'/></joint>", /joint j: missing limit/],
    ["<link name='a'><inertial><mass value='NaN'/></inertial></link>", /link a: invalid number/]]) {
    await assert.rejects(createUrdfParser(module, robot(body)), cause);
}
await assert.rejects(createUrdfParser(module, rover, { name: "x" }), RangeError);
await assert.rejects(createUrdfParser(module, 5), RangeError);
const padded = n => {
    const text = robot("<link name='a'/>");
    return " ".repeat(n - text.length) + text;
};
assert.equal((await createUrdfParser(module, padded(1 << 23))).name, "r");
await assert.rejects(createUrdfParser(module, padded((1 << 23) + 1)), RangeError);
