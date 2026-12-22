// Tessellation from cascade-mesh.sh through Wasm: the bounds of
// cascade_mesh.rs (closed mesh, volume within area × deflection of the
// exact BRepGProp volume), the work and size limits, and Wasm memory.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tessellateStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const files = await Promise.all(["assembly.stp", "IRB7600_23_500_m2000_rev1_01_decorated.stp"]
    .map(f => readFile(new URL("../../data/cascade/" + f, import.meta.url), "utf8")));
const rows = (await readFile(new URL("cascade-mesh.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 129);
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
// Each directed edge once, and its reverse once.
function watertight(m) {
    const directed = new Map();
    for (let t = 0; t < m.indices.length; t += 3) {
        for (let k = 0; k < 3; k++) {
            const key = m.indices[t + k] * 4194304 + m.indices[t + (k + 1) % 3];
            directed.set(key, (directed.get(key) ?? 0) + 1);
        }
    }
    for (const [key, n] of directed) {
        const back = (key % 4194304) * 4194304 + Math.floor(key / 4194304);
        if (n !== 1 || directed.get(back) !== 1) return false;
    }
    return true;
}
let worst = 0, largest = 0;
for (const [file, index, deflection, angular, , , , , area, volume] of rows) {
    const m = await tessellateStep(wasm, files[file], index, { deflection, angular });
    assert.ok(m.closed && watertight(m), `${file} ${index} ${deflection}`);
    const error = Math.abs(m.signedVolume - volume) / (area * deflection);
    assert.ok(error <= 1, `${file} ${index} ${deflection} ${error}`);
    worst = Math.max(worst, error);
    largest = Math.max(largest, m.indices.length / 3);
    assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
}
// The whole robot at 0.5 mm and 0.2 rad (a row above, 252,642 triangles
// when measured) is the largest accepted mesh; at 0.2 mm it has 142,314;
// at 0.1 mm it exceeds the vertex or triangle limit (2^18) and is
// refused. Memory stays below 96 MiB throughout.
const whole = await tessellateStep(wasm, files[1], 0, { deflection: 2e-4 });
assert.ok(whole.closed && watertight(whole) && whole.indices.length / 3 > 100000);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
await assert.rejects(tessellateStep(wasm, files[1], 0, { deflection: 1e-4 }), RangeError);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`cascade mesh ok: ${rows.length} rows, worst volume error ${worst.toFixed(3)} of area × deflection, ` +
    `largest ${largest} triangles, ${memory.buffer.byteLength >> 20} MiB`);
