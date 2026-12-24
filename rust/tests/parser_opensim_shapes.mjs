// Replay rust/tests/parser-opensim-shapes.csv (src/tests/rust/parser-opensim-shapes.sh) through
// openSimShapes in Wasm: shapes, families, materials, PrintReport and console text of the
// compiled ChParserOpenSim for each case of parser-opensim-shapes.txt. Numbers agree to 1e-11
// (relative above 1); a cylinder is compared by its center and axis, as in the native test.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { openSimShapes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await fixture("parser-opensim-shapes.csv")).split("\n").filter(Boolean);
const cases = [];
for (const line of (await fixture("parser-opensim-shapes.txt")).split("\n").filter(Boolean)) {
    const f = line.split(",");
    if (f[0] === "case") cases.push({ id: f[1], deck: await fixture(f[2]), settings: [] });
    else cases.at(-1).settings.push(line);
}
const TOLERANCE = 1e-11;
const axis = ([w, x, y, z]) => [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
// Numbers of a parsed row, with the axis of a cylinder in place of its quaternion.
const numbers = row => {
    const v = row.slice(2);
    if (row[0] !== "collision" && row[0] !== "cylinder") return v;
    return [...v.slice(0, 5), ...axis(v.slice(5, 9)), ...v.slice(9)];
};
const parse = line => {
    const comma = line.indexOf(",");
    const kind = line.slice(0, comma), rest = line.slice(comma + 1);
    if (kind === "report" || kind === "console") return [kind, rest];
    if (kind === "mesh") return [kind, Number(rest.split(",")[0]), rest.slice(rest.indexOf(",") + 1)];
    return [kind, ...rest.split(",").map(Number)];
};
let largest = 0;
const compare = (mine, want) => {
    assert.equal(mine.length, want.length);
    mine.forEach((a, i) => {
        const b = want[i];
        assert.equal(a[0], b[0]);
        if (typeof b[1] === "string" || typeof b[2] === "string") return assert.deepEqual(a, b);
        assert.equal(a[1], b[1]);
        const [na, nb] = [numbers(a), numbers(b)];
        assert.equal(na.length, nb.length);
        na.forEach((x, k) => {
            const e = Math.abs(x - nb[k]) / Math.max(Math.abs(nb[k]), 1);
            assert.ok(e <= TOLERANCE, `${a} vs ${b}`);
            largest = Math.max(largest, e);
        });
    });
};
const program = (settings, quirks) => [...settings, `quirks,${quirks ? 1 : 0}`, "shapes", "report", "console"].join("\n");
for (const c of cases) {
    const want = rows.filter(r => r.startsWith(`${c.id},`)).map(r => parse(r.slice(c.id.length + 1)));
    compare(await openSimShapes(module, c.deck, program(c.settings, true)), want);
    // The replay fails for a changed family or a changed number.
    const changed = want.map(r => [...r]);
    const at = changed.findIndex(r => r[0] === "body");
    changed[at][3] += 1;
    assert.throws(() => compare(changed, want));
}
console.log(`${rows.length} rows, largest error ${largest}`);
// Float members: the friction default prints as the float 0.6.
const deck = cases[0].deck;
const quiet = await openSimShapes(module, deck, "collision,1\nfriction,-1\nshapes");
assert.deepEqual(quiet[0], ["reject", "friction,-1"]);
assert.deepEqual(quiet.find(r => r[0] === "material"), ["material", 1, Math.fround(0.6), Math.fround(0.4)]);
// Documented cylinders: twice the compiled collision height.
const doc = await openSimShapes(module, deck, "collision,1\nshapes");
const compiled = await openSimShapes(module, deck, "collision,1\nquirks,1\nshapes");
const height = rows => rows.find(r => r[0] === "collision")[3];
assert.ok(Math.abs(height(doc) - 2 * height(compiled)) < 1e-14);
for (const bad of ["friction,x", "visualization,lines", "nothing", "families,1", "file"]) {
    await assert.rejects(() => openSimShapes(module, deck, `${bad}\nshapes`));
}
await assert.rejects(() => openSimShapes(module, "<OpenSimDocument/>", "shapes"));
await assert.rejects(() => openSimShapes(module, deck, "shapes\ndeck\nx"));
// A valid program that prints nothing gives no rows, not a refusal.
assert.deepEqual(await openSimShapes(module, deck, "collision,1\nverbose,1"), []);
// Memory: the largest document (8 MiB) and the largest output stay below 96 MiB of Wasm
// memory; one byte more of document, or more than 8 MiB of output, is refused.
{
    const head = deck.slice(0, deck.indexOf("<BodySet>"));
    const name = "m".repeat(1000);
    const body = i => `<Body name="b${i}"><mass>1</mass><mass_center>0 0.25 0</mass_center>` +
        "<inertia_xx>1</inertia_xx><inertia_yy>1</inertia_yy><inertia_zz>1</inertia_zz>" +
        "<inertia_xy>0</inertia_xy><inertia_xz>0</inertia_xz><inertia_yz>0</inertia_yz>" +
        `<Joint><PinJoint name="j${i}"><parent_body>${i ? `b${i - 1}` : "ground"}</parent_body>` +
        "<location_in_parent>0 0.5 0</location_in_parent><orientation_in_parent>0 0 0</orientation_in_parent>" +
        "<location>0 0 0</location><orientation>0 0 0</orientation><CoordinateSet><objects>" +
        `<Coordinate name="q${i}"><default_value>0.1</default_value></Coordinate></objects></CoordinateSet>` +
        `</PinJoint></Joint><VisibleObject><GeometrySet><objects><G><geometry_file>${name}</geometry_file></G>` +
        `<G><geometry_file>${name}</geometry_file></G></objects></GeometrySet></VisibleObject></Body>\n`;
    const ground = '<Body name="ground"><mass>0</mass><mass_center>0 0 0</mass_center><inertia_xx>0</inertia_xx>' +
        "<inertia_yy>0</inertia_yy><inertia_zz>0</inertia_zz><inertia_xy>0</inertia_xy><inertia_xz>0</inertia_xz>" +
        "<inertia_yz>0</inertia_yz><Joint/></Body>\n";
    let bodies = "";
    for (let i = 0; i < 2900; ++i) bodies += body(i);
    let text = `${head}<BodySet><objects>${ground}${bodies}</objects></BodySet></Model></OpenSimDocument>`;
    const room = 8 * 1024 * 1024 - new TextEncoder().encode(text).length;
    assert.ok(room > 0);
    text = text.replace("</Model>", `<!--${"c".repeat(room - 7)}--></Model>`);
    assert.equal(new TextEncoder().encode(text).length, 8 * 1024 * 1024);
    const run = (input) => {
        const raw = new WebAssembly.Instance(module, {}).exports;
        const bytes = new TextEncoder().encode(input);
        const ptr = raw.input_buffer(bytes.length);
        assert.notEqual(ptr, 0);
        new Uint8Array(raw.memory.buffer, ptr, bytes.length).set(bytes);
        const size = raw.opensim_shapes();
        assert.ok(raw.memory.buffer.byteLength < 96 * 1024 * 1024, `${raw.memory.buffer.byteLength}`);
        return size;
    };
    const accepted = run(`collision,1\nvisualization,primitives\nverbose,1\nshapes\nreport\nconsole\ndeck\n${text}`);
    assert.ok(accepted > 1 << 20, `${accepted}`);
    // Mesh rows with a long folder exceed the 8 MiB output.
    assert.equal(run(`visualization,mesh\nfile,${"d".repeat(1000)}/x.osim\nshapes\ndeck\n${text}`), -1);
    assert.equal(run(`shapes\ndeck\n${text} `), -1);
    // The raw export takes a program of 1 MiB with the largest document and refuses one byte more.
    const exact = `${"verbose,0\n".repeat(104857)}report`;
    assert.equal(exact.length, 1 << 20);
    assert.ok(run(`${exact}\ndeck\n${text}`) > 0);
    assert.equal(run(`${"verbose,0\n".repeat(104856)}method,nsc\nreport\ndeck\n${text}`), -1);
}
console.log("OpenSim shapes, report and console checks passed");
