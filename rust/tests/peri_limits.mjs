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

// The file of a system of one brittle law without contact: header, nodes, horizon and gravity, law, no leaks, bonds.
const HEAD = 12, NODE = 57, BOND = 18;
const bondCount = file => HEAD + 4 + file.readUInt32LE(HEAD) * NODE + 8 + 24 + 33 + 4;
const signed = file => {
    file.writeUInt32LE(crc32(file.subarray(0, -4)), file.length - 4);
    return file;
};
// Nodes on a line at the positions `at`, bonded within 1.5 m.
const line = (x, at) => {
    const data = new Float64Array(8 * at.length);
    at.forEach((p, i) => data.set([p, 0, 0, 0, 0, 0, 1, 0], 8 * i));
    x.write(data);
    return x.peri_new(1, 1, 1.5, 0, 1e30, 0, 0, 0);
};
// `cluster` nodes that all bond with one another, then a chain of `chain` nodes 1 m apart, then `free` lone nodes.
const layout = (cluster, chain, free = 0) => [...Array.from({ length: cluster }, (_, i) => i / 1000),
    ...Array.from({ length: chain }, (_, i) => 100 + i), ...Array.from({ length: free }, (_, i) => 2e5 + 2 * i)];

// 1,000,000 bonds, as constructed and as loaded, and not one more.
const dense = await instance("1,000,000 bonds");
assert.equal(line(dense, layout(1414, 1010)), 1e6);
dense.measure();
const million = dense.save();
assert.equal(line(dense, layout(1414, 1011)), -1);
assert.ok(dense.save().equals(million));
const reloaded = await instance("1,000,000 bonds loaded");
assert.equal(reloaded.load(million), 1e6);
{
    // The bond between the nodes at both ends of the last two bonds, in its place in the order.
    const at = bondCount(million) + 4 + BOND * (1e6 - 1);
    const extra = Buffer.from(million.subarray(at - BOND, at));
    extra.writeUInt32LE(2423, 4);
    const above = Buffer.concat([million.subarray(0, at), extra, million.subarray(at)]);
    above.writeUInt32LE(1e6 + 1, bondCount(million));
    assert.equal(reloaded.load(signed(above)), -1);
    assert.ok(reloaded.save().equals(million));
    // The same bond in a file below the limit is valid.
    const tiny = await instance("small");
    assert.equal(line(tiny, layout(0, 4)), 3);
    const file = tiny.save(), end = bondCount(file) + 4 + 2 * BOND;
    const bond = Buffer.from(file.subarray(end - BOND, end));
    bond.writeUInt32LE(3, 4);
    const four = Buffer.concat([file.subarray(0, end), bond, file.subarray(end)]);
    four.writeUInt32LE(4, bondCount(file));
    assert.equal(tiny.load(signed(four)), 4);
}

// 100,000 nodes, as constructed and as loaded, and not one more.
const wide = await instance("100,000 nodes");
assert.equal(line(wide, layout(0, 0, 1e5)), 0);
const lone = wide.save();
assert.equal(line(wide, layout(0, 0, 1e5 + 1)), -1);
{
    const n = 1e5 + 1;
    const columns = { horizons: 1, radii: 2 };
    for (const [name, count] of Object.entries(columns)) {
        const data = new Float64Array((9 + count) * n);
        for (let i = 0; i < n; ++i) data.set([2 * i, 0, 0, 0, 0, 0, 1, 0], 8 * i);
        data.fill(1, 8 * n);
        wide.write(data);
        assert.equal(wide[`peri_new_composite_${name}`](n, 0, 0, 0, 0), -1);
    }
    assert.ok(wide.save().equals(lone));
    // One more value at the end of each array per node: the nodes, volume sizes, accelerations, forces and flags.
    const more = file => {
        const count = file.readUInt32LE(HEAD), nodes = HEAD + 4 + count * NODE;
        const sizes = bondCount(file) + 4 + 1 + 1 + 1 + 1 + 1 + 4 + 1 + 1 + 8 + 1 + 1;
        const pieces = [file.subarray(0, nodes), file.subarray(nodes - NODE, nodes)];
        let from = nodes, to = sizes;
        for (const width of [8, 24, 24, 1]) {
            to += width * count;
            pieces.push(file.subarray(from, to), file.subarray(to - width, to));
            from = to;
        }
        const result = Buffer.concat([...pieces, file.subarray(from)]);
        result.writeUInt32LE(count + 1, HEAD);
        return signed(result);
    };
    assert.equal(wide.load(more(lone)), -1);
    assert.ok(wide.save().equals(lone));
    // The same change of a small file is valid.
    const tiny = await instance("small");
    assert.equal(line(tiny, layout(0, 0, 4)), 0);
    assert.equal(tiny.load(more(tiny.save())), 0);
    assert.equal(tiny.peri_info(), 7);
    assert.equal(new Float64Array(tiny.memory.buffer, tiny.output_buffer() >>> 0, 1)[0], 5);
}

// 100,000 implicit bonds, each a row of the solver, as loaded, and not one more.
for (const [rows, result] of [[1e5, 1e5], [1e5 + 1, -1]]) {
    const x = await instance("implicit rows loaded");
    assert.equal(line(x, layout(440, rows - 440 * 439 / 2 + 1)), rows);
    const file = x.save(), at = bondCount(file) + 4 + BOND * rows;
    assert.equal(file[at], 0);
    const settings = Buffer.alloc(1 + 1 + 8 + 8 + 4);
    settings.writeUInt8(1, 0);
    settings.writeUInt8(1, 1);
    settings.writeDoubleLE(1e30, 2);
    settings.writeDoubleLE(1e-9, 10);
    settings.writeUInt32LE(1000, 18);
    assert.equal(x.load(signed(Buffer.concat([file.subarray(0, at), settings, file.subarray(at + 1)]))), result);
    x.mesh_values(0);
    assert.equal(x.peri_step(1e-6), 0);
    x.measure();
}

// A file next to the network that it replaces: 40,000,000 bytes together, and not one bond more.
{
    // The room of a network: 40,000 bytes, 146 per node and 18 per bond; a file: 122, 114 and 18.
    const held = [99998, 7e5];
    const left = 40e6 - 40000 - 146 * held[0] - BOND * held[1] - 122;
    let nodes = 1e5;
    while ((left - 114 * nodes) % BOND !== 0) --nodes;
    const bonds = (left - 114 * nodes) / BOND;
    // Bonds from a cluster and a chain within these nodes.
    const network = (count, total) => {
        let cluster = Math.floor((1 + Math.sqrt(1 + 8 * total)) / 2);
        while (cluster * (cluster - 1) / 2 > total) --cluster;
        const chain = total - cluster * (cluster - 1) / 2 + 1;
        return layout(cluster, chain, count - cluster - chain);
    };
    for (const [extra, result] of [[0, bonds], [1, -1]]) {
        const file = await instance("small");
        assert.equal(line(file, network(nodes, bonds)), bonds);
        const incoming = file.save();
        assert.equal(incoming.length, 122 + 114 * nodes + BOND * bonds);
        const x = await instance("replaced");
        assert.equal(line(x, network(held[0], held[1] + extra)), held[1] + extra);
        x.measure();
        assert.equal(x.load(incoming), result);
        x.mesh_values(0);
        assert.equal(x.peri_step(1e-6), 0);
        x.measure();
    }
}

// The largest network of each law, built twice in one instance, stepped and restarted.
{
    const grid = new Float64Array(8e5);
    for (let i = 0; i < 1e5; ++i) {
        grid.set([i % 100, Math.floor(i / 100) % 100, Math.floor(i / 1e4), 0, 0, 0, 1, 0], 8 * i);
    }
    const laws = {
        linear: x => x.peri_new_linear(1, 1, 1.5, 0.25, 0, 0, 0),
        springs: x => x.peri_new_springs(1, 1.5, 1, 1, -1, 0, 0, 0, 0),
        liquid: x => x.peri_new_liquid(1, 1.5, 0.01, 1, 0, 0, 0, 0),
    };
    for (const [name, build] of Object.entries(laws)) {
        const x = await instance(name);
        for (let k = 0; k < 2; ++k) {
            x.write(grid);
            assert.equal(build(x), name === "liquid" ? 0 : 840420);
            x.measure();
        }
        x.mesh_values(0);
        assert.equal(x.peri_step(1e-6), 0);
        const file = x.save();
        const y = await instance(name);
        assert.equal(y.load(file), name === "liquid" ? 0 : 840420);
        y.mesh_values(0);
        assert.equal(y.peri_step(1e-6), 0);
        assert.equal(x.peri_step(1e-6), 0);
        assert.ok(y.save().equals(x.save()));
    }
}

console.log(`peridynamics limits: ${bytes.length} bytes, MiB`, peak);
assert.ok(Object.values(peak).every(x => x < 96));
