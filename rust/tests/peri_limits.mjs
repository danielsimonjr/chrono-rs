// The largest composite that the Wasm exports accept stays below 96 MiB through removal, checkpoint and restart:
// 100,000 nodes with a horizon, a collision radius and a surface each, 1,000,000 node indices and 999,990 bonds.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { crc32 } from "node:zlib";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const peak = {};
const instance = async name => {
    const x = { ...(await WebAssembly.instantiate(wasm, {})).exports };
    x.measure = () => { peak[name] = Math.max(peak[name] ?? 0, x.memory.buffer.byteLength / 2 ** 20); };
    x.write = data => {
        const offset = x.mesh_values(data.length) >>> 0;  // may grow the memory, so read the buffer after it
        new Float64Array(x.memory.buffer, offset, data.length).set(data);
    };
    x.save = () => {
        const pages = [];
        let size = 0, count;
        do {
            count = x.peri_checkpoint(size);
            assert.ok(count >= 0);
            x.measure();
            pages.push(new Uint8Array(x.memory.buffer, x.checkpoint_buffer() >>> 0, count).slice());
            size += count;
        } while (count === 4 * 2 ** 20);
        assert.equal(x.peri_checkpoint(size), 0);  // past the end
        return Buffer.concat(pages);
    };
    x.load = bytes => {
        const at = x.input_buffer(bytes.length) >>> 0;
        new Uint8Array(x.memory.buffer, at, bytes.length).set(bytes);
        const result = x.checkpoint_load(5);
        x.measure();
        return result;
    };
    return x;
};

// Ten parts hold every node of a chain, 0.9 m apart with horizons of 1 m.
function largest(x, n = 100000, parts = 10) {
    const data = new Float64Array(11 * n + parts * (7 + n));
    for (let i = 0; i < n; ++i) data.set([i * 0.9, 0, 0, 0, 0, 0, 1, 0], 8 * i);
    data.fill(1, 8 * n, 10 * n);
    data.fill(0.5, 10 * n, 11 * n);
    for (let k = 0, at = 11 * n; k < parts; ++k, at += 7 + n) {
        data.set([0, 1, 0, 1, 0, 0, n], at);
        for (let i = 0; i < n; ++i) data[at + 7 + i] = i;
    }
    x.write(data);
    assert.equal(x.peri_new_composite_radii(n, 0, 0, 0, 0), parts * (n - 1));
    x.measure();
    x.write(new Float64Array(n).fill(1));
    assert.equal(x.peri_contact(0.1, 0, 0, 0, 1, 0), 0);
    const surfaces = new Float64Array(6 * parts + n).fill(0.1);
    x.write(surfaces);
    assert.equal(x.peri_surfaces(parts), 0);
    x.measure();
}

// The same buffer builds a network under the rules 0 and 1.
async function fresh(row, name) {
    const x = await instance("small");
    x.write(row);
    const mean = x[`peri_new_composite_${name}`](1, 0, 0, 0, 0);
    x.write(row);
    assert.equal(x[`peri_new_composite_${name}`](1, 0, 0, 0, 1), mean);
    return mean;
}

const full = await instance("built, stepped and saved");
largest(full);
full.mesh_values(0);
assert.equal(full.peri_step(1e-6), 0);
full.measure();
const bytes = full.save();

const removed = await instance("removal");
largest(removed);
assert.equal(removed.peri_remove_node(0, 50000, 0), 999988);
removed.measure();

const resumed = await instance("restart");
assert.equal(resumed.load(bytes), 999990);
resumed.mesh_values(0);
assert.equal(resumed.peri_step(1e-6), 0);
resumed.measure();
assert.equal(full.peri_step(1e-6), 0);
assert.ok(resumed.save().equals(full.save()));

// One above a limit of the raw exports is rejected with the network unchanged.
const small = await instance("small");
largest(small, 20, 2);
const before = small.save();
const unchanged = result => {
    assert.equal(result, -1);
    assert.ok(small.save().equals(before));
};
unchanged(small.peri_remove_node(0, 7, 2));
unchanged(small.peri_remove_node(2, 7, 0));
unchanged(small.peri_remove_node(0, 20, 0));
for (const [name, columns] of [["horizons", 1], ["radii", 2]]) {
    const row = new Float64Array(8 + 1 + columns + 8);
    row.set([0, 0, 0, 0, 0, 0, 1, 0, 1, 1, ...columns === 2 ? [0.5] : [], 0, 1, 0, 1, 0, 0, 1, 0]);
    small.write(row);
    unchanged(small[`peri_new_composite_${name}`](1, 0, 0, 0, 2));
    small.write(row);
    assert.equal((await fresh(row, name)), 0);
}
// The 1,000,000 node indices of the file above, and one more in an eleventh part, with a new checksum.
const parts = 4 + 8 + 4 + 100000 * 57 + 8 + 24 + 1 + 100000 * 8;  // offset of the part count
assert.equal(bytes.readUInt32LE(parts), 10);
const length = 1 + 32 + 1 + 4 + 400000;  // kind, material, no horizon, count and indices
assert.equal(bytes.readUInt32LE(parts + 4 + length - 400004), 100000);
const eleventh = Buffer.concat([bytes.subarray(parts + 4, parts + 4 + 34), Buffer.from([1, 0, 0, 0, 0, 0, 0, 0])]);
const end = parts + 4 + 10 * length;
const more = Buffer.concat([bytes.subarray(0, end), eleventh, bytes.subarray(end)]);
more.writeUInt32LE(11, parts);
more.writeUInt32LE(crc32(more.subarray(0, -4)), more.length - 4);
unchanged(small.load(more));

console.log(`peridynamics limits: ${bytes.length} bytes, MiB`, peak);
assert.ok(Object.values(peak).every(x => x < 96));
