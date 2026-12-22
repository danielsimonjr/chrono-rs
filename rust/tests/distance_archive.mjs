import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSystem, readDistanceArchive, writeDistanceArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sys = await createSystem(source);
const bindings = [[42, 1], [17, 0]];
for (let i = 0; i < 6; ++i) {
    const name = "distance-archive-" + i + ".json";
    const original = await readFile(new URL(name, import.meta.url), "utf8");
    const archive = await readDistanceArchive(source, original);
    assert.deepEqual(archive, {
        objectId: i % 2 ? 1000000001 : null, bodyIds: [17, 42], name: "distance " + i, tag: i - 2,
        time: i * .125, disabled: i === 3, valid: i !== 5, broken: i === 4,
        local: [[.125, -.25, .375], [-.5, .625, 1.25]],
        length: 1.75 + .125 * i, mode: ["rod", "max", "min"][i % 3],
    });
    const output = await writeDistanceArchive(source, archive);
    assert.deepEqual(JSON.parse(output), JSON.parse(original));
    assert.deepEqual(await readDistanceArchive(source, output), archive);
    if (process.env.CHRONO_DISTANCE_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_DISTANCE_REWRITE_DIR, name), output);
    sys.reset();
    sys.addBody({ position: [-.25, .5, .75] });
    sys.addBody({ position: [1, .25, -.125] });
    const before = sys.stateGather();
    if (i < 3) {
        for (const bad of [[[17, 0], [17, 1]], [[17, 0], [42, 0]], [[42, 0], [17, 2]], [[17, 0]]])
            assert.throws(() => sys.addDistanceArchive(original, bad), RangeError);
        const id = sys.addDistanceArchive(output, bindings);
        assert.equal(id, 0);
        const link = sys.distanceLink(id);
        assert.deepEqual(link.bodies, [0, 1]);
        assert.deepEqual(link.local, archive.local);
        assert.deepEqual(link.absolute, [[-.125, .25, 1.125], [.5, .875, 1.125]]);
        assert.equal(link.mode, archive.mode);
        const captured = sys.captureDistanceArchive(id, [17, 42]);
        const snapshot = await readDistanceArchive(source, captured);
        assert.deepEqual(snapshot, { ...archive, objectId: null, name: "", tag: -1, time: 0 });
        assert.deepEqual(await readDistanceArchive(source, await writeDistanceArchive(source, snapshot)), snapshot);
        assert.throws(() => sys.captureDistanceArchive(id, [17, 17]), RangeError);
    } else {
        assert.throws(() => sys.addDistanceArchive(output, bindings), RangeError);
    }
    assert.deepEqual(sys.stateGather(), before);
    if (i !== 1) continue;
    for (const [from, to] of [
        ["UNILATERAL_MAXDISTANCE", "UNKNOWN"], ["ChBody", "ChBodyAuxRef"],
        ["_external_ID", "_reference_ID"], ['"_external_ID":17', '"_external_ID":42'],
        ['"_object_ID":1000000001', '"_object_ID":0'], ['"_version_ChLinkDistance":0', '"_version_ChLinkDistance":1'],
        ['"m_tag":-1', '"m_tag":-1.0'], ['"cameras":[]', '"cameras":[1]'],
        ['"valid":true', '"valid":true,"other":true'],
    ]) {
        const invalid = output.replace(from, to);
        assert.notEqual(invalid, output);
        await assert.rejects(readDistanceArchive(source, invalid), RangeError);
    }
    const named = { ...archive, name: 'joint "π"' };
    assert.deepEqual(await readDistanceArchive(source, await writeDistanceArchive(source, named)), named);
    for (const extra of [{ objectId: 0 }, { bodyIds: [1, 1] }, { name: "a\0b" }, { valid: 1 },
        { tag: 2.5 }, { length: 0 }, { mode: "unknown" }, { extra: true }])
        await assert.rejects(writeDistanceArchive(source, { ...archive, ...extra }), RangeError);
}
console.log("Read and rewrote six external ChLinkDistance archives");
