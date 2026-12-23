// The custom command hooks of ChBlender against blender-commands.sh, through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const expected = (await readFile(new URL("blender-commands.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(expected.length, 20);

// The same classification as the Python of blender-commands.sh.
function classify(index, text) {
    const rows = [];
    let owner = -1;
    text.split("\n").forEach((line, number) => {
        const body = line.match(/^make_chrono_object_assetlist\('body_(\d+)'/);
        if (body) owner = Number(body[1]);
        const custom = line.match(/^chrono_custom_(\w+) = (\d+)$/);
        let row = null;
        if (custom) row = `${custom[1]},${custom[2]}`;
        else if (line === "# Custom user-added script:") row = "header,0";
        else if (line.startsWith("chrono_view_item_csys_size = ")) row = `setting,${Number(line.split("=")[1])}`;
        else if (line.startsWith("chrono_background")) row = "background,0";
        if (row) rows.push([owner, number, row]);
    });
    rows.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    return rows.map(([owner, , row]) => `${index},${owner},${row}`);
}

const model = await createVisualModel(source);
model.addMesh({ positions: [-.375, -.5, 0, .375, -.5, 0, 0, .5, 0], indices: [0, 1, 2] },
    model.addMaterial({ diffuse: [1, 1, 1] }));
for (let i = 0; i < 3; i++) model.addInstance(0);
const owners = [0, 1, 2];
const poses = [0, 1, 2, 3].map(i => owners.map(b => ({ position: [b, i / 8, 0] })));
const b2 = "chrono_custom_b2 = 1\nchrono_custom_c2 = 1";
// ChBlender keeps the text of an item, so the frames repeat it.
const options = {
    owners, up: "Z", scene: { itemAxes: .125 },
    customScript: "chrono_custom_script = 1\nchrono_custom_more = 2",
    background: [.25, .5, .75],
    frameData: ["chrono_custom_data = 0", "chrono_custom_data = 1", "", "chrono_custom_data = 3\nchrono_custom_more = 3"],
    frameCommands: [["chrono_custom_b0 = 0"], ["chrono_custom_b0 = 1", "", b2], ["chrono_custom_b0 = 1", "", b2],
        ["chrono_custom_b0 = 1", undefined, b2]],
    frameBodies: [[0, 1, 2], [0, 1, 2], [1, 2], [0, 1, 2]],
};
const rows = files => files.flatMap(({ text }, i) => classify(i, text));
assert.deepEqual(rows(model.exportBlender(poses, { ...options, compiledQuirks: true })), expected);
// The default writes the documented background before the symbol settings.
const files = model.exportBlender(poses, options);
const withBackground = [...expected];
withBackground.splice(withBackground.indexOf("0,-1,setting,0.125"), 0, "0,-1,background,0");
assert.deepEqual(rows(files), withBackground);
assert.ok(files[0].text.includes("chrono_background = (0.25,0.5,0.75)\n"));
// No custom options: white background, no custom block, nothing stored.
const plain = model.exportBlender(poses, { owners, up: "Z" });
assert.ok(plain[0].text.includes("chrono_background = (1.0,1.0,1.0)\n"));
assert.ok(plain.every(({ text }) => !text.includes("chrono_custom")));

// Rejections of the JavaScript layer.
const big = "x".repeat(1024 * 1024 + 1);
for (const bad of [{ customScript: big }, { customScript: "a\0" }, { frameData: ["a"] },
    { frameCommands: [[], [], [], [""]].map(() => ["", "", "", ""]) }, { background: [2, 0, 0] },
    { compiledQuirks: 1 }, { frameData: [1, "", "", ""] }]) {
    assert.throws(() => model.exportBlender(poses, { owners, up: "Z", ...bad }));
}
assert.deepEqual(model.exportBlender(poses, { owners, up: "Z" }), plain);

// Direct boundary: limits, counts and state after each rejection.
const { exports: wasm } = await WebAssembly.instantiate(source);
const write = bytes => {
    const at = wasm.input_buffer(bytes.length) >>> 0;
    assert.ok(at);
    new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
};
const enc = new TextEncoder();
// 1 frame, 1 body: script, data and one command.
write(enc.encode("a = 1\0b = 2\0c = 3\0"));
assert.equal(wasm.visual_blender_commands(1, 1, 1, 1, 1, 0), 1);
for (const args of [[1, 2, 1, 1, 1, 0], [2, 1, 1, 1, 1, 0], [1, 1, 1.5, 1, 1, 0], [1, 1, 1, 1, 1, 2],
    [1, 1, -0.5, 1, 1, 0], [1, 1, NaN, 1, 1, 0], [1_000_001, 0, 1, 1, 1, 0]]) {
    assert.equal(wasm.visual_blender_commands(...args), 0);
}
write(enc.encode("a = 1\0b = 2\0c = 3"));
assert.equal(wasm.visual_blender_commands(1, 1, 1, 1, 1, 0), 0);
write(new Uint8Array([0xff, 0, 0, 0]));
assert.equal(wasm.visual_blender_commands(1, 1, 1, 1, 1, 0), 0);
// The largest accepted INPUT: four texts of 1 MiB - 1 bytes and terminators.
const max = new Uint8Array(4 * 1024 * 1024).fill(0x61);
for (let i = 1; i <= 4; i++) max[i * 1024 * 1024 - 1] = 0;
write(max);
assert.equal(wasm.visual_blender_commands(1, 2, 1, 1, 1, 0), 1);
assert.ok(wasm.memory.buffer.byteLength < 96 * 1024 * 1024);
const over = new Uint8Array(4 * 1024 * 1024 + 1).fill(0x61);
over[over.length - 1] = 0;
write(over);
assert.equal(wasm.visual_blender_commands(0x7fffffff, 0, 1, 1, 1, 0), 0);
// One text of 1 MiB + 1 bytes is above the limit of a text.
const longText = new Uint8Array(1024 * 1024 + 3).fill(0x61);
longText[1024 * 1024 + 1] = 0;
longText[1024 * 1024 + 2] = 0;
write(longText);
assert.equal(wasm.visual_blender_commands(1, 0, 1, 1, 1, 0), 0);
assert.equal(wasm.visual_blender_commands(0, 0, 1, 1, 1, 0), 1);
assert.ok(wasm.memory.buffer.byteLength < 96 * 1024 * 1024);
console.log("blender commands: 20 rows, quirks and default match");
