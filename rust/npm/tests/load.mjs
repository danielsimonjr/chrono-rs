// node rust/npm/tests/load.mjs RUNTIME_DIR, or node tests/load.mjs @danielsimonjr/chronojs beside node_modules.
// The loader finds chrono_rs.wasm beside the package: from the file system in Node.js and in a worker thread, and
// over HTTP (with and without the application/wasm type) as a browser does.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createServer } from "node:http";
import { join } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";
import { Worker } from "node:worker_threads";
import { importEntry, packageDir } from "./common.mjs";

const arg = process.argv[2];
const dir = packageDir(arg);
const chrono = await importEntry(arg);
const { load, wasmUrl, createSystem } = chrono;
assert.equal(typeof load, "function");
assert.ok(wasmUrl instanceof URL && wasmUrl.pathname.endsWith("/chrono_rs.wasm"));
assert.equal(fileURLToPath(wasmUrl), join(dir, "chrono_rs.wasm"));

const module = await load();
assert.ok(module instanceof WebAssembly.Module);
assert.equal(await load(), module, "the default module is compiled once");
assert.deepEqual(WebAssembly.Module.imports(module), []);

// The create functions keep their first argument: the loaded Module, or the bytes as before.
async function fall(source) {
    const system = await createSystem(source, [0, -10, 0]);
    const id = system.addBody({ mass: 2 });
    system.step(0.1);
    return system.state(id).position[1];
}
assert.ok(Math.abs((await fall(module)) + 0.1) < 1e-12);
assert.equal(await fall(readFileSync(join(dir, "chrono_rs.wasm"))), await fall(module));

// Outside a browser a relative URL names a file of the package folder; it is compiled anew, not cached.
const relative = await load("chrono_rs.wasm");
assert.ok(relative instanceof WebAssembly.Module && relative !== module);

// Rejections leave the cache as it was.
await assert.rejects(load(42), TypeError);
await assert.rejects(load(new URL("missing.wasm", wasmUrl)), /ENOENT/);
assert.equal(await load(), module);

// The browser path: fetch over HTTP, streaming with application/wasm and buffered without it.
const bytes = readFileSync(join(dir, "chrono_rs.wasm"));
const server = createServer((request, response) => {
    if (request.url === "/typed/chrono_rs.wasm") response.writeHead(200, { "content-type": "application/wasm" });
    else if (request.url === "/plain/chrono_rs.wasm") response.writeHead(200, { "content-type": "application/octet-stream" });
    else return response.writeHead(404).end();
    response.end(bytes);
});
await new Promise(done => server.listen(0, "127.0.0.1", done));
const base = `http://127.0.0.1:${server.address().port}`;
try {
    for (const kind of ["typed", "plain"]) {
        const fetched = await load(`${base}/${kind}/chrono_rs.wasm`);
        assert.ok(fetched instanceof WebAssembly.Module);
        assert.notEqual(fetched, module, "an explicit URL is not cached");
        assert.equal(await fall(fetched), await fall(module));
    }
    await assert.rejects(load(`${base}/none/chrono_rs.wasm`), /HTTP 404/);
} finally {
    server.close();
}
assert.equal(await load(), module);

// A worker thread imports the package itself and loads the module on its own.
const entry = pathToFileURL(join(dir, "index.mjs")).href;
const worker = new Worker(`
    const { parentPort } = require("node:worker_threads");
    import(${JSON.stringify(entry)}).then(async ({ load, createSystem }) => {
        const system = await createSystem(await load(), [0, -10, 0]);
        const id = system.addBody({ mass: 2 });
        system.step(0.1);
        parentPort.postMessage(system.state(id).position[1]);
    });
`, { eval: true });
const fromWorker = await new Promise((done, fail) => { worker.once("message", done); worker.once("error", fail); });
await worker.terminate();
assert.equal(fromWorker, await fall(module));
console.log("Package loader passed.");
