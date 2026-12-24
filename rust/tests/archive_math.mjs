// Replay standalone ChArchiveJSON values. The generator can pass a fresh
// C++ fixture directory and a directory for an independent C++ reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadMathArchive, writeMathArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-math.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
let peak = 0;
function close(values, expected) {
    assert.equal(values.length, expected.length);
    values.forEach((v, i) => {
        const e = Math.abs(v - expected[i]);
        assert.ok(e < 1e-13, `${v} vs ${expected[i]}`);
        peak = Math.max(peak, e);
    });
}

for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 35);
    assert.equal(row[0], i);
    const path = `archive-math-${i}.json`;
    const text = await read(path);
    const record = await loadMathArchive(module, text);
    const { name, kind, value, parent, local } = record;
    assert.deepEqual(Object.keys(JSON.parse(text)), [name]);
    assert.equal(kind, ["vector", "quaternion", "frame", "movingFrame", "vector2", "coordsys"][row[1]]);
    if (kind === "vector2") {
        assert.deepEqual(value, row.slice(2, 4));
        const planar = JSON.parse(text);
        planar[name].z = 0;
        await assert.rejects(loadMathArchive(module, JSON.stringify(planar)), RangeError);
    } else if (kind === "vector") assert.deepEqual(value, row.slice(2, 5));
    else if (kind === "quaternion") assert.deepEqual(value, row.slice(5, 9));
    else {
        const { position, rotation } = value;
        assert.deepEqual([...position, ...rotation], row.slice(2, 9));
        if (kind === "coordsys") {
            await assert.rejects(writeMathArchive(module, name, "frame", value), RangeError);
            await assert.rejects(loadMathArchive(module, text.replace("ChVector3IdEE", "ChVector3IfEE")), RangeError);
        }
        if (kind === "movingFrame") {
            const { velocity, rotationDt, acceleration, rotationDt2 } = value;
            assert.deepEqual([...velocity, ...rotationDt, ...acceleration, ...rotationDt2], row.slice(9, 23));
            close([...parent.velocity, ...parent.acceleration, ...local.velocity, ...local.acceleration], row.slice(23));
            const alternate = await writeMathArchive(module, name, kind, {
                position, rotation, velocity, acceleration,
                angularVelocity: parent.velocity, angularAcceleration: parent.acceleration,
            });
            const other = await loadMathArchive(module, alternate);
            close([...other.value.rotationDt, ...other.value.rotationDt2], [...rotationDt, ...rotationDt2]);
        }
    }
    const json = await writeMathArchive(module, name, kind, value);
    assert.deepEqual(JSON.parse(json), JSON.parse(text));
    assert.deepEqual(await loadMathArchive(module, json), record);
    if (output) await writeFile(join(output, path), json);
}

const name = '\uFEFF"測定" \\ Δ';
const custom = await writeMathArchive(module, name, "quaternion", new Float64Array([-0, 1e-250, -1e250, .25]));
assert.deepEqual(await loadMathArchive(module, custom), { name, kind: "quaternion", value: [-0, 1e-250, -1e250, .25] });

const text = await read("archive-math-7.json");
const { value: moving } = await loadMathArchive(module, text);
for (const change of [
    m => { m._version_N6chrono7ChFrameIdEE = 1; },
    m => { delete m._version_N6chrono13ChFrameMovingIdEE; },
    m => { delete m.m_csys.pos._version_N6chrono9ChVector3IdEE; },
    m => { m.m_csys_dt.rot._version_N6chrono12ChQuaternionIdEE = 0; },
    m => { m.m_csys.extra = 0; },
    m => { m.m_csys.rot.e2 = 0; },
    m => { m.m_csys_dt.rot.e2 = .125; },
    m => { m.m_csys_dtdt.rot.e2 = 0; },
    m => { delete m.m_csys_dt.rot.e0; },
    m => { m.m_csys_dtdt.pos.x = "1"; },
]) {
    const bad = JSON.parse(text);
    change(bad.motion);
    await assert.rejects(loadMathArchive(module, JSON.stringify(bad)), RangeError);
}
for (const bad of ["", "{}", "{", "[]", '{"v":{},"v":{}}', "\ud800", text + text]) {
    await assert.rejects(loadMathArchive(module, bad), RangeError);
}
for (const args of [
    ["", "quaternion", [0, 0, 0, 0]], ["x\0y", "vector", [0, 0, 0]], ["λ".repeat(513), "vector", [0, 0, 0]],
    ["v", "vector2", [0, 1, 2]], ["v", "vector2", [0, NaN]],
    ["v", "vector", [0, 1]], ["v", "vector", [0, NaN, 2]], ["x", "vec", [0, 1, 2]],
    ["q", "quaternion", [1, Infinity, 0, 0]], ["f", "frame", { position: [1, 2, 3], rotation: [2, 0, 0, 0] }],
    ["f", "frame", moving], ["m", "movingFrame", null], ["m", "movingFrame", { ...moving, rotationDt2: [0, 0, 0, 0] }],
    ["m", "movingFrame", { ...moving, angularVelocity: [0, 0, 0] }],
    ["m", "movingFrame", { ...moving, velocity: [0, "0", 0] }],
]) {
    await assert.rejects(writeMathArchive(module, ...args), RangeError);
}
console.log(`Math archives: 12 C++ records, maximum angular or derivative error ${peak}`);
