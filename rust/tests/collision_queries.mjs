import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCollisionSystem, createCollisionSystemArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const load = name => readFile(new URL(name, import.meta.url), "utf8");
const table = (await load("collision-queries.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const rows = kind => table.filter(r => r[0] === kind).map(r => r.slice(1));

// The same table as collision_queries.rs.
const tol = 1e-12;
let worst = 0;
const near = (got, want, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((g, i) => {
        const e = Math.abs(g - want[i]);
        assert.ok(e <= tol, `${what}: ${got} against ${want}`);
        worst = Math.max(worst, e);
    });
};
const bodies = rows(0).map(r => ({position: r.slice(1, 4), rotation: r.slice(4), active: true, collide: true}));
const models = bodies.map((_, body) => ({body, shapes: rows(1).filter(r => r[0] === body).map(r =>
    ({type: r[1], position: r.slice(2, 5), rotation: r.slice(5, 9), params: r.slice(10)}))}));

{
    const system = await createCollisionSystem(module, {}, {compiledQuirks: true});
    assert.throws(() => system.shape(0), RangeError);
    system.add(models);
    const run = system.run(bodies);
    const views = rows(2);
    views.forEach((r, i) => {
        const s = system.shape(i);
        assert.deepEqual([s.type, s.size], [r[1], r[9]]);
        near([...s.position, ...s.rotation], r.slice(2, 9), "pose");
        const sizes = {
            0: () => [s.radius], 1: () => s.semiAxes, 2: () => s.half, 3: () => [...s.half, s.sweep],
            4: () => [s.radius, s.radius, s.halfLength], 5: () => [s.radius, s.radius, s.halfLength, s.sweep],
            6: () => [s.radius, s.halfLength], 7: () => s.points.flat(), 12: () => s.triangle.flat(),
            14: () => [s.radius, s.radius, s.halfHeight],
        }[s.type]();
        near(sizes, r.slice(10), `shape ${i}`);
    });
    assert.throws(() => system.shape(views.length), RangeError);

    const lines = rows(3);
    for (const [name, flag] of [["shapes", 1], ["aabbs", 2], ["contacts", 4]]) {
        const got = system.visualize({[name]: true, normalScale: 0.5});
        const want = lines.filter(r => r[0] === flag);
        assert.equal(got.length, want.length);
        got.forEach((l, i) => near([...l.from, ...l.to, ...l.color], want[i].slice(2), `${name} ${i}`));
    }
    assert.deepEqual(system.visualize(), []);
    assert.throws(() => system.visualize({shapes: true, normalScale: Infinity}), RangeError);

    let bins = 0, shapes = 0;
    for (const r of rows(4)) {
        const out = system.rays([[r.slice(0, 3), r.slice(3, 6)]]);
        assert.deepEqual([out.hits[0] !== null, out.hits[0]?.shape ?? 0], [r[6] !== 0, r[7]]);
        assert.deepEqual([out.binTests - bins, out.shapeTests - shapes], r.slice(8));
        [bins, shapes] = [out.binTests, out.shapeTests];
    }

    const [off, on] = rows(5);
    assert.equal(off[0], 0);
    assert.equal(system.activeBox(), null);
    const activeBox = {min: on.slice(1, 4), max: on.slice(4)};
    assert.deepEqual((await createCollisionSystem(module, {activeBox})).activeBox(), activeBox);
    for (const [body, inverted] of rows(6)) {
        const box = system.modelBox(body);
        assert.equal(box.min.every((x, i) => x > box.max[i]), inverted !== 0);
    }
    assert.throws(() => system.modelBox(2), RangeError);

    const [first, second, third, throws] = rows(7)[0];
    assert.equal(run.contacts.length, first);
    system.setFamily(1, 8, 0);
    assert.equal(system.run(bodies).contacts.length, second);
    system.clear();
    assert.equal(system.run(bodies).contacts.length, third);
    assert.equal(throws, 1);
    assert.throws(() => system.remove(1), RangeError);
    assert.equal(system.run(bodies).contacts.length, third);
    assert.equal(system.type, ["BULLET", "MULTICORE"][rows(9)[0][0]]);
}

// The documented system follows the edits, and its results are dropped.
{
    const system = await createCollisionSystem(module);
    system.add(models);
    const count = system.run(bodies).contacts.length;
    assert.ok(count > 0);
    const box = system.modelBox(1);
    assert.ok(box.min.every((x, i) => x < box.max[i]));
    system.setFamily(1, 8, 0);
    assert.equal(system.run(bodies).contacts.length, 0);
    // Family 5 may meet family 1 and no other, with its bit and mask in this order.
    system.setFamily(1, 16, 1);
    assert.equal(system.run(bodies).contacts.length, count);
    system.setFamily(1, 1, 0x7fff);
    assert.equal(system.run(bodies).contacts.length, count);
    system.remove(1);
    assert.throws(() => system.shape(0), RangeError);
    const left = system.run(bodies);
    assert.deepEqual([left.contacts.length, left.aabbs.length], [0, 5]);
    system.clear();
    assert.throws(() => system.rays([[[0, 0, 3], [0, 0, -3]]]), RangeError);
    assert.equal(system.run(bodies).aabbs.length, 0);
    assert.throws(() => system.remove(0), RangeError);

    // An invalid second model leaves nothing of the first.
    const bad = structuredClone(models);
    bad[1].shapes[0].params[0] = -1;
    assert.throws(() => system.add(bad), RangeError);
    assert.equal(system.run(bodies).aabbs.length, 0);
    system.add([models[1]]);
    const kept = system.run(bodies);
    assert.throws(() => system.run(bodies.slice(0, 1)), RangeError);
    assert.throws(() => system.setFamily(0, 1, 1), RangeError);
    const corner = (name, pick) => [0, 1, 2].map(i => pick(...kept.aabbs.map(a => a[name][i])) + kept.grid.origin[i]);
    const whole = system.modelBox(1);
    near([...whole.min, ...whole.max], [...corner("min", Math.min), ...corner("max", Math.max)], "model box");
}

// The timers: C++ gives zero after a reset, and a clock that counts here.
{
    assert.deepEqual(rows(8)[0], [0, 0, 1]);
    const system = await createCollisionSystem(module);
    system.add(models);
    system.run(bodies);
    assert.deepEqual(system.timers(), {broad: 0, narrow: 0});
    const times = [100, 350, 2350];
    system.setClock(() => times.shift());
    system.run(bodies);
    assert.deepEqual(system.timers(), {broad: 0.25, narrow: 2});
    // A refused run and a clock without a time keep the times; a clock that goes back gives none.
    assert.throws(() => system.run(bodies.slice(0, 1)), RangeError);
    for (const n of [1, 2, 3]) {
        let k = 0;
        system.setClock(() => ++k === n ? NaN : k);
        assert.throws(() => system.run(bodies), RangeError);
    }
    assert.deepEqual(system.timers(), {broad: 0.25, narrow: 2});
    let left = 9;
    system.setClock(() => --left);
    system.run(bodies);
    assert.deepEqual(system.timers(), {broad: 0, narrow: 0});
    system.setClock(() => left += 1000);
    system.run(bodies);
    assert.deepEqual(system.timers(), {broad: 1, narrow: 1});
    system.resetTimers();
    assert.deepEqual(system.timers(), {broad: 0, narrow: 0});
    assert.throws(() => system.setClock(3), RangeError);
}

{
    const archive = await createCollisionSystemArchive(module);
    const strip = text => text.replace(/\s/g, "");
    for (const line of (await load("collision-system-archive.txt")).trim().split("\n")) {
        const at = line.indexOf("\t"), text = line.slice(at + 1);
        const type = archive.parse(text);
        assert.equal(line.slice(0, at).toUpperCase(), `CHCOLLISIONSYSTEM${type}`);
        assert.equal(strip(archive.write(type)), strip(text));
    }
    assert.throws(() => archive.parse('{"collision_system":{}}'), RangeError);
    assert.throws(() => archive.write("OTHER"), RangeError);
}

// Limits: 2^18 lines are drawn, more are refused, below 96 MiB. A rejected
// call leaves DATA unchanged.
{
    const {exports: wasm} = await WebAssembly.instantiate(module);
    const put = values => {
        const offset = wasm.mesh_values(values.length) >>> 0;
        new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
    };
    const data = n => [...new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, n)];
    const settings = [2, 0, 0, 10, 10, 10, 0, 0, 0, 0, 0, 0, 0];
    put(settings);
    assert.equal(wasm.multicore_collision_read(3, 0, 0), -1);
    assert.equal(wasm.multicore_collision_edit(1), 0);
    const most = Math.floor(2 ** 18 / 144);
    for (const [n, size] of [[most, 9 * 144 * most], [most + 1, -1]]) {
        put(settings);
        assert.equal(wasm.multicore_collision_new(0), 1);
        assert.equal(wasm.multicore_collision_run(1), 0);
        const model = [1, 0, 1, 1, n];
        for (let i = 0; i < n; i++) model.push(0, i, 0, 0, 1, 0, 0, 0, 1, 0.1);
        put(model);
        assert.equal(wasm.multicore_collision_edit(0), 1);
        put([1, 0, 0, 0, 1, 0, 0, 0, 1, 1]);
        assert.equal(wasm.multicore_collision_run(0), 1);
        assert.equal(wasm.multicore_collision_run(1), 1);
        put([1, 2, 3]);
        assert.equal(wasm.multicore_collision_read(2, 1, 1), size);
        if (size < 0) assert.deepEqual(data(3), [1, 2, 3]);
    }
    put([1, 2, 3]);
    for (const [kind, index] of [[1, most + 1], [2, 8], [4, 1], [5, 0], [6, 0]]) {
        assert.equal(wasm.multicore_collision_read(kind, index, 1), -1);
        assert.deepEqual(data(3), [1, 2, 3]);
    }
    for (const kind of [0, 1, 2, 4]) assert.equal(wasm.multicore_collision_edit(kind), 0);
    assert.equal(wasm.multicore_collision_run(0), 0);
    assert.equal(wasm.multicore_collision_new(0), 0);
    assert.equal(wasm.multicore_collision_read(3, 0, 0), 7);
    // Rays times shape-bin entries: at most 2^28.
    const rays = n => put([n, ...Array.from({length: n}, () => [-1, 5, 5, 1, 5, 5]).flat()]);
    rays(65536);
    assert.equal(wasm.multicore_collision_read(5, 0, 0), -1);
    assert.deepEqual(data(3), [65536, -1, 5]);
    rays(100);
    assert.equal(wasm.multicore_collision_read(5, 0, 0), 2 + 11 * 100);
    // Repeated runs near the most memory of a result, 52 MiB: with 57,600 bodies, and with 2^19 pairs of which a
    // quarter touch. Then nearly 2^20 shape-bin entries. One result at a time is kept.
    const spheres = (n, bins, at) => {
        put([2, .03, 0, ...bins, 0, 0, 0, 0, 0, 0, 0]);
        assert.equal(wasm.multicore_collision_new(0), 1);
        put([n, ...Array.from({length: n}, (_, i) => [i, 1, 0x7fff, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, at(i)[3]]).flat()]);
        assert.equal(wasm.multicore_collision_edit(0), 1);
        for (let k = 0; k < 3; k++) {
            put([n, ...Array.from({length: n}, (_, i) => [...at(i).slice(0, 3), 1, 0, 0, 0, 1, 1]).flat()]);
            assert.equal(wasm.multicore_collision_run(0), 1);
            if (!wasm.multicore_collision_run(1)) return -1;
            assert.ok(wasm.multicore_collision_read(0, 0, 0) > 0);
            const contacts = data(1)[0];
            assert.equal(wasm.multicore_collision_read(2, 4, 1), 9 * contacts);
            assert.equal(wasm.multicore_collision_read(0, 0, 0) > 0, true);
            assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${n} spheres: ${wasm.memory.buffer.byteLength}`);
        }
        return data(1)[0];
    };
    const sheet = i => [.19 * (i % 240), .19 * Math.floor(i / 240), 0, .1];
    assert.equal(spheres(57600, [64, 64, 1], sheet), 2 * 240 * 239);
    // The same with more shape-bin entries is refused.
    assert.equal(spheres(57600, [256, 256, 1], sheet), -1);
    // The limit itself: 512 spheres in a heap, 130,816 pairs and contacts, and lone spheres, each at the center of its
    // own bin: (300 + 16) bytes for a sphere and 280 for a pair with a contact. One sphere more is refused.
    const cell = [64, 64, 16].map(k => 1.002 * .26 / (k - 1.002 * (k - 1)));
    const lone = i => i < 512 ? [cell[0] / 2 + 7e-6 * (i - 256), cell[1] / 2, cell[2] / 2, .1]
        : [65535 - i + 512].flatMap(k => [k % 64, Math.floor(k / 64) % 64, Math.floor(k / 4096)]).map((x, k) => (x + .5) * cell[k]).concat(.1);
    const room = Math.floor((52 * 2 ** 20 - 280 * 512 * 511 / 2) / 316);
    assert.equal(spheres(room, [64, 64, 16], lone), 512 * 511 / 2);
    assert.equal(data(wasm.multicore_collision_read(0, 0, 0))[1 + 15 * 512 * 511 / 2], room);
    assert.equal(spheres(room + 1, [64, 64, 16], lone), -1);
    // Four heaps of 255 on corners of a cube: the boxes of two heaps overlap, their spheres do not.
    const corners = [[0, 0, 0], [.95, .95, 0], [.95, 0, .95], [0, .95, .95]];
    assert.equal(spheres(1020, [1, 1, 1], i => [...corners[i % 4].map(x => x + 1e-4 * Math.floor(i / 4)), .5]), 4 * 255 * 254 / 2);
    assert.equal(spheres(128, [32, 16, 16], i => [1e-4 * i, 0, 0, 1]), 128 * 127 / 2);
    // A run refused for more than 2^17 contacts, or left between its stages,
    // keeps the last result, also after a change of family.
    put([2, .03, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0]);
    assert.equal(wasm.multicore_collision_new(0), 1);
    const n = 513, heap = d => put([n, ...Array.from({length: n}, (_, i) => [d * i, 0, 0, 1, 0, 0, 0, 1, 1]).flat()]);
    put([n, ...Array.from({length: n}, (_, i) => [i, 1, 0x7fff, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1]).flat()]);
    assert.equal(wasm.multicore_collision_edit(0), 1);
    heap(1);
    assert.equal(wasm.multicore_collision_run(0) && wasm.multicore_collision_run(1), 1);
    const last = () => data(wasm.multicore_collision_read(0, 0, 0));
    const before = last();
    assert.equal(before[0], 2 * n - 3);
    put([5, 8, 0]);
    assert.equal(wasm.multicore_collision_edit(3), 1);
    heap(1e-4);
    assert.equal(wasm.multicore_collision_run(0), 1);
    assert.equal(wasm.multicore_collision_run(1), 1); // without body 5: 512 bodies
    assert.equal(data(wasm.multicore_collision_read(0, 0, 0))[0], 512 * 511 / 2);
    put([5, 1, 0x7fff]);
    assert.equal(wasm.multicore_collision_edit(3), 1);
    heap(1);
    assert.equal(wasm.multicore_collision_run(0) && wasm.multicore_collision_run(1), 1);
    put([5, 8, 0]);
    assert.equal(wasm.multicore_collision_edit(3), 1);
    heap(1);
    assert.equal(wasm.multicore_collision_run(0), 1);
    assert.deepEqual(last(), before);
    assert.equal(wasm.multicore_collision_run(1), 0);
    put([5, 1, 0x7fff]);
    assert.equal(wasm.multicore_collision_edit(3), 1);
    heap(1e-4);
    assert.equal(wasm.multicore_collision_run(0), 1);
    assert.equal(wasm.multicore_collision_run(1), 0);
    assert.deepEqual(last(), before);
    // The most rays of one call, and one more.
    const probe = n => put([n, ...Array.from({length: n}, () => [0, 0, 5, 0, 0, -5]).flat()]);
    probe(65536);
    assert.equal(wasm.multicore_collision_read(5, 0, 0), 2 + 11 * 65536);
    probe(65537);
    assert.equal(wasm.multicore_collision_read(5, 0, 0), -1);
    assert.deepEqual(data(3), [65537, 0, 0]);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
    console.log(`collision_queries.mjs: ${wasm.memory.buffer.byteLength} bytes of memory`);
}
console.log(`collision_queries.mjs: ${table.length} rows, largest difference ${worst}`);
