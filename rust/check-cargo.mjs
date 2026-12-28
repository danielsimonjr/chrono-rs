// Preserve Cargo's exit status and stream its diagnostics before writing the Actions job summary.
import { spawn } from "node:child_process";
import { appendFileSync } from "node:fs";
import { createInterface } from "node:readline";

const args = process.argv.slice(2);
const title = args[0] === "test" ? "Native tests" :
    args[0] === "clippy" ? (args.includes("wasm32-unknown-unknown") ? "WebAssembly Clippy" : "Native Clippy") : null;
if (!title) throw new Error("Expected a Cargo test or clippy command");

const started = performance.now();
const diagnostics = new Set();
const tests = new Set();
const cargo = spawn("cargo", args, { stdio: ["ignore", "pipe", "pipe"] });
for (const [input, output] of [[cargo.stdout, process.stdout], [cargo.stderr, process.stderr]]) {
    createInterface({ input, crlfDelay: Infinity }).on("line", line => {
        output.write(line + "\n");
        const test = /^test (.*) \.\.\. FAILED$/.exec(line);
        if (test) tests.add(test[1]);
        // Cargo target failures, rustc errors and Clippy's short diagnostics with file and line.
        if (/^(?:.*:\d+:\d+: )?error(?:\[E\d+\])?: /.test(line)) diagnostics.add(line);
    });
}
cargo.on("error", error => diagnostics.add(error.message));
cargo.on("close", (code, signal) => {
    const elapsed = ((performance.now() - started) / 1000).toFixed(2);
    const status = signal ?? code;
    const result = status === 0 ? "passed" : `failed (${status})`;
    console.log(`${title} ${result} in ${elapsed} s`);
    if (process.env.GITHUB_STEP_SUMMARY) {
        const lines = [`### ${title} ${result} in ${elapsed} s`];
        if (status !== 0) {
            for (const name of [...tests, ...diagnostics]) lines.push("- `" + name.replaceAll("`", "'") + "`");
        }
        appendFileSync(process.env.GITHUB_STEP_SUMMARY, lines.join("\n") + "\n");
    }
    process.exitCode = code === 0 ? 0 : code > 0 ? code : 1;
});
