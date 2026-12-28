// A disposable package exercises three independent failure paths without modifying the checkout or its Cargo target.
import assert from "node:assert/strict";
import { spawn, execFileSync } from "node:child_process";
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

const root = mkdtempSync(join(tmpdir(), "chrono-ci-"));
const put = (path, text) => writeFileSync(join(root, path), text);
async function check(lane, ...args) {
    const summary = join(root, lane + ".md");
    const env = { ...process.env, GITHUB_STEP_SUMMARY: summary, WASM_JOBS: "2",
        CARGO_TARGET_DIR: join(root, lane), CARGO_NET_OFFLINE: "true" };
    const child = spawn(process.execPath, args, { cwd: root, env });
    let output = "";
    for (const stream of [child.stdout, child.stderr]) stream.on("data", chunk => output += chunk);
    return new Promise((resolve, reject) => {
        child.on("error", reject);
        child.on("close", (code, signal) => resolve({ summary, code, signal, output }));
    });
}

try {
    for (const dir of ["src", "rust/web", "rust/tests", "dist-runtime"]) mkdirSync(join(root, dir), { recursive: true });
    for (const script of ["check-cargo.mjs", "check-wasm.mjs"])
        copyFileSync(new URL(script, import.meta.url), join(root, "rust", script));
    copyFileSync(new URL("../rust-toolchain.toml", import.meta.url), join(root, "rust-toolchain.toml"));
    put("Cargo.toml", '[package]\nname = "fixture"\nversion = "0.0.0"\nedition = "2021"\n');
    put("src/lib.rs", `
        pub fn has_items(items: &[u8]) -> bool { items.len() > 0 }
        #[test] fn planted_native_failure() { panic!("fixture"); }
    `);
    execFileSync("cargo", ["generate-lockfile", "--offline"], { cwd: root });
    put("dist-runtime/chrono_rs.wasm", "");
    for (const path of ["check-parity", "web/test", "tests/runtime", "tests/boundary_fuzz", "tests/a"])
        put("rust/" + path + ".mjs", "");
    put("rust/tests/zy_late.mjs", "process.exitCode = 17;");
    put("rust/tests/zz_sentinel.mjs", 'console.log("sentinel finished");');

    const [lint, native, wasm] = await Promise.all([
        check("lint", "rust/check-cargo.mjs", "clippy", "--locked", "--all-targets", "--message-format=short", "--", "-D", "warnings"),
        check("native", "rust/check-cargo.mjs", "test", "--locked", "--no-fail-fast"),
        check("wasm", "rust/check-wasm.mjs"),
    ]);
    for (const [run, expected, match] of [
        [lint, 101, /src[/\\]lib\.rs:\d+:\d+: error: .*zero/],
        [native, 101, /planted_native_failure/],
        [wasm, 1, /zy_late\.mjs.*17,/],
    ]) {
        assert.equal(run.signal, null, run.output);
        assert.equal(run.code, expected, run.output);
        const report = readFileSync(run.summary, "utf8");
        assert.match(report, match, run.output);
        console.log("Expected fixture result:", report.split("\n")[0].slice(4));
    }
    assert.match(wasm.output, /sentinel finished/);
    console.log("The three isolated failure reports and the final sentinel were observed.");
} finally {
    rmSync(root, { recursive: true, force: true });
}
