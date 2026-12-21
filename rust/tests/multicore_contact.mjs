import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createContactProjector } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("multicore-contact.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 24);
const modes = ["normal", "sliding", "spinning"];
for (const row of rows) {
    const [layout, stage, dt, alpha, recoverySpeed, n] = row;
    const mode = modes[layout];
    const contacts = Array.from({ length: n }, (_, i) => {
        const k = 6 + i * 9;
        return { depth: row[k], cohesion: row[k + 1], friction: row.slice(k + 2, k + 5), compliance: row.slice(k + 5, k + 9) };
    });
    const batch = await createContactProjector(module, { mode, dt, alpha, recoverySpeed, contacts });
    const width = n * [1, 3, 6][layout];
    let cursor = 6 + 9 * n;
    const vector = () => row.slice(cursor, cursor += width);
    const gamma = vector(), bias = vector(), diagonal = vector(), expected = vector();
    assert.equal(cursor, row.length);
    const first = batch.project(gamma, modes[stage]);
    assert.deepEqual([...batch.bias], bias);
    assert.deepEqual([...batch.diagonal], diagonal);
    assert.deepEqual([...first], expected);
    batch.project(new Float64Array(width));
    assert.deepEqual([...first], expected);
}

const options = { dt: 0.001, contacts: [{ depth: -0.01, friction: 0.4, cohesion: 1 }] };
const batch = await createContactProjector(module, options);
assert.deepEqual([...batch.project([-3, 0.1, 0.1])], [-1, 0, 0]);
assert.throws(() => batch.project([1, 2, 3], "spinning"));
assert.throws(() => batch.project([1, NaN, 0]));
assert.throws(() => batch.project([1]));
for (const invalid of [{ mode: "unknown" }, { alpha: -1 }, { dt: 0 }, { contacts: [{ friction: -1 }] },
    { contacts: [{ compliance: [1, 2] }] }, { contacts: [{ cohesion: -0.3 }] }]) {
    await assert.rejects(createContactProjector(module, { ...options, ...invalid }));
}
const empty = await createContactProjector(module, { dt: 0.01, contacts: [] });
assert.equal(empty.project([]).length, 0);
