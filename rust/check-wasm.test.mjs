// Exercise discovery, arguments, failure aggregation and fail-fast without a Rust build.
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

const root = mkdtempSync(join(tmpdir(), "chrono-replay-"));
const summary = join(root, "summary");
const runtime = "custom package";
const wasm = runtime + "/chrono_rs.wasm";
function run(jobs, ...args) {
    writeFileSync(summary, "");
    const result = spawnSync(process.execPath, ["rust/check-wasm.mjs", ...args], {
        cwd: root, encoding: "utf8", env: { ...process.env, WASM_JOBS: jobs, GITHUB_STEP_SUMMARY: summary },
    });
    assert.ifError(result.error);
    // The runner must wait for all started children on success, aggregation and fail-fast.
    for (const [, pid] of result.stdout.matchAll(/^worker (\d+)$/gm))
        assert.throws(() => process.kill(Number(pid), 0), { code: "ESRCH" });
    return result;
}
try {
    for (const directory of ["rust/tests", "rust/web", runtime]) mkdirSync(join(root, directory), { recursive: true });
    writeFileSync(join(root, "rust/check-wasm.mjs"), readFileSync(new URL("./check-wasm.mjs", import.meta.url)));
    for (const name of ["check-parity", "web/test", "tests/runtime", "tests/boundary_fuzz",
        "tests/checkpoint", "tests/grains", "tests/a", "tests/b", "tests/c", "tests/z"]) {
        writeFileSync(join(root, "rust/" + name + ".mjs"), `
            console.log("worker", process.pid);
            console.log(JSON.stringify([${JSON.stringify(name)}, ...process.argv.slice(2)]));
            process.exitCode = ${["tests/a", "tests/c"].includes(name) ? 23 : 0};
        `);
    }
    assert.equal(run("2", runtime).status, 2);
    assert.match(readFileSync(summary, "utf8"), /Missing WebAssembly build/);
    const manifest = run("1", "--list", runtime);
    assert.equal(manifest.status, 0, manifest.stderr);
    assert.equal(run("2", "--list", runtime).stdout, manifest.stdout);
    for (const invalid of ["0", "33", "not-a-number"]) {
        assert.equal(run(invalid, "--list", runtime).stdout, manifest.stdout);
    }
    writeFileSync(join(root, wasm), "");
    assert.equal(run("0", runtime).status, 2);
    const parallel = run("2", runtime);
    assert.equal(parallel.status, 1, parallel.stderr);
    const expected = [["check-parity"], ["tests/runtime", runtime], ["web/test", wasm],
        ["tests/boundary_fuzz", "--selftest"], ["tests/a", wasm], ["tests/b", wasm],
        ["tests/boundary_fuzz", wasm], ["tests/c", wasm], ["tests/z", wasm]].map(entry => JSON.stringify(entry));
    assert.deepEqual(JSON.parse(manifest.stdout).map(([file, ...args]) =>
        JSON.stringify([file.slice("rust/".length, -".mjs".length), ...args])), expected);
    const calls = result => result.stdout.split("\n").filter(line => line.startsWith('["'));
    assert.deepEqual(calls(parallel).sort(), [...expected].sort());
    assert.deepEqual(readFileSync(summary, "utf8").match(/tests\/\w+.mjs/g), ["tests/a.mjs", "tests/c.mjs"]);
    const serial = run("2", "--fail-fast", runtime);
    assert.equal(serial.status, 1, serial.stderr);
    assert.deepEqual(calls(serial), expected.slice(0, 5));
    assert.deepEqual(readFileSync(summary, "utf8").match(/tests\/\w+.mjs/g), ["tests/a.mjs"]);
    for (const name of ["a", "c"]) {
        writeFileSync(join(root, "rust/tests/" + name + ".mjs"), `console.log("worker", process.pid); console.log(JSON.stringify(["tests/${name}", ...process.argv.slice(2)]));`);
    }
    for (const jobs of ["1", "2"]) {
        const clean = run(jobs, runtime);
        assert.equal(clean.status, 0, clean.stderr);
        assert.deepEqual(calls(clean).sort(), [...expected].sort());
        assert.match(readFileSync(summary, "utf8"), /9 of 9 run, 0 failed/);
    }
} finally {
    rmSync(root, { recursive: true, force: true });
}
