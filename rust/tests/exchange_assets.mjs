// utils::WriteVisualizationAssets, the body checkpoint of ChUtilsInputOutput and the static functions of ChOutput through
// Wasm, against src/tests/rust/exchange-assets.sh and exchange-text.sh. The texts are compared byte for byte. Tolerance
// of outputNodeState, declared before the comparison: exact, but 1e-15 for the angular velocity in the absolute frame.
// node rust/tests/exchange_assets.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createFeaNodes, outputFormatAsString, outputModeAsString, outputNodeState, outputSettings, readBodyShapesCheckpoint,
    writeBodyShapesCheckpoint, writeVisualizationAssets,
} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");

// WriteVisualizationAssets, without and with a selector.
const system = JSON.parse(await fixture("exchange-assets.json"));
assert.equal(await writeVisualizationAssets(module, system), await fixture("exchange-assets-all.txt"));
const leftOut = system.bodies[3].id;
assert.equal(await writeVisualizationAssets(module, system,
    { select: body => body.id !== leftOut, bodyInfo: false, delimiter: " ; " }), await fixture("exchange-assets-selected.txt"));
assert.equal(await writeVisualizationAssets(module, { bodies: [] }), "0,0,0,0,\n\n");
{
    const change = edit => {
        const copy = structuredClone(system);
        edit(copy);
        return writeVisualizationAssets(module, copy);
    };
    // The sign of a zero coordinate stays, as in the C++ stream.
    assert.ok((await change(s => { s.bodies[2].position[0] = -0; })).includes("\n5,0,-0,0,5,"));
    for (const edit of [
        s => { s.bodies[0].id = 0.5; }, s => { s.bodies[0].id = 2 ** 31; }, s => { s.bodies[0].active = 1; },
        s => { s.bodies[0].position = [0, 0]; }, s => { s.bodies[0].position[1] = NaN; },
        s => { s.bodies[0].rotation = [0, 0, 0, 0]; }, s => { s.bodies[0].shapes[0].type = "torus"; },
        s => { s.bodies[0].shapes[0].values = [1, 2]; }, s => { s.bodies[0].shapes[0].color = [1, 1]; },
        s => { s.bodies[0].shapes[8].name = "a\"b"; }, s => { delete s.bodies[0].shapes[9].name; },
        s => { s.links[0].type = "weld"; }, s => { s.links[5].visuals = ["line"]; }, s => { delete s.links[7].point2; },
    ]) {
        await assert.rejects(change(edit), RangeError, String(edit));
    }
    for (const delimiter of ["", "\n", "x".repeat(17)]) {
        await assert.rejects(writeVisualizationAssets(module, system, { delimiter }), RangeError);
    }
}

// The checkpoint of bodies and collision shapes: every shape type, both contact methods.
for (const [contactMethod, name] of [["NSC", "exchange-checkpoint-nsc.txt"], ["SMC", "exchange-checkpoint-smc.txt"]]) {
    const text = await fixture(name);
    const bodies = await readBodyShapesCheckpoint(module, text, { contactMethod });
    assert.equal(bodies.length, 4);
    assert.deepEqual([bodies[0].tag, bodies[0].mass, bodies[0].fixed, bodies[3].fixed], [7, 2.5, false, true]);
    assert.deepEqual(bodies.flatMap(b => b.shapes.map(s => [s.type, ...s.values])), [
        ["sphere", 0.1], ["box", 0.5, 0.25, 0.125], ["ellipsoid", 1, 2, 3], ["roundedBox", 1, 1, 1, 0.05],
        ["cylinder", 0.5, 2], ["capsule", 0.5, 2], ["cone", 0.5, 2], ["roundedCylinder", 0.5, 2, 0.1],
    ]);
    assert.equal(bodies[0].shapes[0].material.staticFriction, Math.fround(contactMethod === "NSC" ? 0.5 : 0.4));
    assert.equal(await writeBodyShapesCheckpoint(module, bodies, { contactMethod }), text);
    // 17 digits keep every bit.
    bodies[1].position = [1 / 3, 2 / 3, -1e-9];
    const exact = await writeBodyShapesCheckpoint(module, bodies, { contactMethod, precision: 17 });
    assert.deepEqual(await readBodyShapesCheckpoint(module, exact, { contactMethod }), bodies);
    const other = contactMethod === "NSC" ? "SMC" : "NSC";
    await assert.rejects(readBodyShapesCheckpoint(module, text, { contactMethod: other }), RangeError);
    await assert.rejects(writeBodyShapesCheckpoint(module, bodies, { contactMethod: other }), RangeError);
    for (const bad of [text.slice(0, -20), text.replace(" 2.5 ", " nan "), "", "2\n"]) {
        await assert.rejects(readBodyShapesCheckpoint(module, bad, { contactMethod }), RangeError);
    }
    for (const edit of [b => { b.tag = 0.5; }, b => { b.fixed = 0; }, b => { b.familyGroup = 40000; }, b => { b.mass = Infinity; },
        b => { b.rotation = [1, 0, 0]; }, b => { b.shapes[0].type = "torus"; }, b => { b.shapes[0].values = [1, 1]; },
        b => { delete b.shapes[0].material.restitution; }, b => { b.shapes[0].material.restitution = 1e300; }]) {
        const copy = structuredClone(bodies);
        edit(copy[0]);
        await assert.rejects(writeBodyShapesCheckpoint(module, copy, { contactMethod }), RangeError, String(edit));
    }
    await assert.rejects(writeBodyShapesCheckpoint(module, bodies, { contactMethod, precision: 18 }), RangeError);
}
assert.deepEqual(await readBodyShapesCheckpoint(module, await writeBodyShapesCheckpoint(module, [])), []);

// The largest accepted calls and one above, with the memory of the instance that holds the data.
{
    const [body] = await readBodyShapesCheckpoint(module, await fixture("exchange-checkpoint-nsc.txt"));
    const third = { ...body, mass: 1 / 3, inertia: [1 / 3, 1 / 3, 1 / 3], position: [1 / 3, 1 / 3, 1 / 3], shapes: [] };
    const most = Math.floor(2 ** 20 / 24);
    let instance;
    const watch = async run => {
        // instantiate() of chrono.mjs takes a module; the wrapper records the instance that it makes.
        const { instantiate } = WebAssembly;
        WebAssembly.instantiate = async (...args) => {
            const made = await instantiate(...args);
            instance = made.instance ?? made;
            return made;
        };
        try {
            return await run();
        } finally {
            WebAssembly.instantiate = instantiate;
        }
    };
    const small = what => {
        const bytes = instance.exports.memory.buffer.byteLength;
        assert.ok(bytes < 96 * 2 ** 20, `${what}: ${bytes} bytes`);
        console.log(`${what}: ${(bytes / 2 ** 20).toFixed(1)} MiB`);
    };
    const text = await watch(() => writeBodyShapesCheckpoint(module, Array(most).fill(third), { precision: 17 }));
    small("largest body checkpoint written");
    await assert.rejects(writeBodyShapesCheckpoint(module, Array(most + 1).fill(third)), RangeError);
    // The largest written text reads back; it has 2^20 - 15 numbers. 16 more are one too many.
    assert.equal(text.split(/\s+/).filter(Boolean).length, 24 * most + 1);
    assert.deepEqual((await watch(() => readBodyShapesCheckpoint(module, text))).at(-1), third);
    small("largest body checkpoint read");
    await assert.rejects(readBodyShapesCheckpoint(module, text + "1 ".repeat(2 ** 20 - 24 * most)), RangeError);
    // Shapes with few numbers in the text make the largest records: 2^20 numbers in rows of 20.
    const shape = "0 0 0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1\n", head = "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n";
    const total = Math.floor((2 ** 20 - 1 - 24) / 20);
    const spheres = await watch(() => readBodyShapesCheckpoint(module, `0\n${head}${total}\n${shape.repeat(total)}`));
    assert.equal(spheres[0].shapes.length, total);
    small("largest shape list read");
    // 32 MiB, padded with spaces, and one byte more.
    const start = `0\n${head}0`, full = start + " ".repeat(32 * 2 ** 20 - start.length);
    assert.equal((await watch(() => readBodyShapesCheckpoint(module, full))).length, 1);
    small("longest body checkpoint read");
    await assert.rejects(readBodyShapesCheckpoint(module, full + " "), RangeError);

    // 2^19 JSON values: 1 + the count of `,`, `:` and `[`. A body without shapes has 14 of them and the document 3 more.
    const plain = { id: 1, active: true, position: [0, 0, 0], rotation: [1, 0, 0, 0], shapes: [] };
    const size = n => JSON.stringify({ bodies: Array(n).fill(plain), links: [] }).match(/[,:[]/g).length + 1;
    const per = size(3) - size(2), count = Math.floor((2 ** 19 - size(1)) / per) + 1;
    assert.ok(size(count) <= 2 ** 19 && size(count + 1) > 2 ** 19);
    await watch(() => writeVisualizationAssets(module, { bodies: Array(count).fill(plain) }));
    small("largest asset document");
    await assert.rejects(writeVisualizationAssets(module, { bodies: Array(count + 1).fill(plain) }), RangeError);
    const named = length => ({ bodies: [{ ...plain, shapes: [{ type: "mesh", position: [0, 0, 0], rotation: [1, 0, 0, 0],
        name: "n".repeat(length) }] }] });
    const room = 8 * 2 ** 20 - 2 - JSON.stringify({ ...named(0), links: [] }).length;
    await watch(() => writeVisualizationAssets(module, named(room)));
    small("longest asset document");
    await assert.rejects(writeVisualizationAssets(module, named(room + 1)), RangeError);
}

// ChOutput::GetFormatAsString, GetModeAsString, Settings and PrintInfo.
const table = (await fixture("exchange-assets-output.txt")).trimEnd().split("\n");
const rows = prefix => {
    const found = table.filter(l => l.startsWith(prefix)).map(l => l.slice(prefix.length));
    assert.ok(found.length > 0, prefix);
    return found;
};
const formats = ["ascii", "hdf5", "none"], modes = ["frames", "series"];
assert.deepEqual(await Promise.all(formats.map(async (f, i) => `${i} ${await outputFormatAsString(module, f)}`)), rows("format "));
assert.deepEqual(await Promise.all(modes.map(async (m, i) => `${i} ${await outputModeAsString(module, m)}`)), rows("mode "));
await assert.rejects(outputFormatAsString(module, "csv"), RangeError);
await assert.rejects(outputModeAsString(module, "none"), RangeError);
const settings = text => {
    const [format, mode, fps] = text.split(" ").map(Number);
    return { format: formats[format], mode: modes[mode], fps };
};
{
    const { info, ...defaults } = await outputSettings(module);
    assert.deepEqual(defaults, settings(rows("settings ")[0]));
    assert.equal(info, "no output\n");
    for (const row of rows("info ")) {
        const [input, text] = row.split("|");
        const s = settings(input);
        assert.deepEqual(await outputSettings(module, s), { ...s, info: text.replaceAll("\\n", "\n") });
    }
    for (const bad of [{ fps: NaN }, { format: "csv" }, { mode: "all" }, { rate: 1 }]) {
        await assert.rejects(outputSettings(module, bad), RangeError);
    }
}

// ChOutput::GetMeshNodeState of the seven node classes.
let worst = 0;
const nodes = await createFeaNodes(module);
for (const row of rows("node ")) {
    const [input, output] = row.split(" | ");
    const [name, ...cells] = input.split(" ");
    const v = cells.map(Number), [supported, rot, slope, ...expected] = output.split(" ").map(Number);
    let node;
    if (name === "xyzrot") {
        node = nodes.frameNode(v.slice(0, 3), v.slice(3, 7));
        node.setPosDt(v.slice(7, 10));
        node.setAngVelLocal(v.slice(10, 13));
    } else {
        const blocks = Array.from({ length: Math.ceil(v.length / 6) }, (_, k) => v.slice(6 * k, 6 * k + 6));
        node = nodes.node(name, blocks.map(b => b.slice(0, 3)));
        if (name !== "xyzP") blocks.forEach((b, k) => node.setRate(k, b.slice(3)));
    }
    const state = await outputNodeState(module, 5, node);
    if (!supported) {
        assert.equal(state, null, name);
        continue;
    }
    assert.deepEqual([state.id, "rot" in state, "slope" in state], [5, rot === 1, slope === 1], name);
    const ours = [...state.values, ...(state.rot ?? []), ...(state.slope ?? [])];
    assert.equal(ours.length, expected.length, name);
    ours.forEach((x, k) => {
        const error = Math.abs(x - expected[k]);
        assert.ok(error <= (name === "xyzrot" && k >= 10 ? 1e-15 : 0), `${name} ${k}: ${x} ${expected[k]}`);
        worst = Math.max(worst, error);
    });
}
await assert.rejects(outputNodeState(module, -1, nodes.node("xyz", [[0, 0, 0]])), RangeError);
await assert.rejects(outputNodeState(module, 1, {}), RangeError);
console.log(`exchange_assets: texts identical to C++; node states within ${worst}`);
