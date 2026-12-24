import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createArchiveRegistry} from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const {casts} = await createArchiveRegistry(module);
const text = await readFile(new URL("core-casting.csv",import.meta.url),"utf8");
let printed="", count=0;
for (const row of text.trim().split("\n")) {
    const [from,to,kind] = row.split(",");
    if (kind === "0") {
        printed += from + " -> " + to + "\n";
        assert.deepEqual(casts.path(from,to),[from,to]);
    } else {
        assert.equal(kind,"1");
        const object = {tag:from};
        assert.equal(casts.convert(from,to,object),object);
        count++;
    }
}
assert.equal(count,15);
assert.equal(casts.print(),printed);
assert.deepEqual(casts.path("ChSolverPSOR","ChSolver"),
    ["ChSolverPSOR","ChIterativeSolverVI","ChSolverVI","ChSolver"]);
assert.deepEqual(casts.path("ChShaft","ChShaft"),["ChShaft"]);
assert.throws(() => casts.convert("ChBody","ChSolver",{}));
casts.register("Example","ChBodyEasyMesh");
casts.register("Example","ChBodyEasyMesh");
assert.equal(casts.path("Example","ChBodyFrame").length,5);
assert.throws(() => casts.register("ChBody","Example"));
assert.throws(() => casts.register("x","x"));
assert.throws(() => casts.register("bad\0tag","ChBody"));
assert.throws(() => casts.register("bad\n","ChBody"));
assert.equal((await createArchiveRegistry(module)).casts.path("Example","ChBody"),null);
casts.register("Example","ChBodyFrame");
assert.equal(casts.path("Example","ChBodyFrame").length,2);
