// Keep each replay in its own process. A trap must not suppress later suites.
import { spawn } from "node:child_process";
import { appendFileSync, closeSync, mkdtempSync, openSync, readFileSync, readdirSync, rmSync, statSync } from "node:fs";
import { availableParallelism, tmpdir } from "node:os";
import { join } from "node:path";

const args = process.argv.slice(2);
const failFast = args[0] === "--fail-fast";
const list = args[0] === "--list";
if (failFast || list) args.shift();
const jobs = failFast || list ? 1 : Number(process.env.WASM_JOBS ?? Math.min(availableParallelism(), 2));
if (args.length > 1 || args[0]?.startsWith("-") || !Number.isInteger(jobs) || jobs < 1 || jobs > 32) {
    console.error("Usage: [WASM_JOBS=1..32] sh rust/check-wasm.sh [--list|--fail-fast] [runtime-directory]");
    process.exit(2);
}
const runtime = args[0] || "dist-runtime";
const wasm = join(runtime, "chrono_rs.wasm");
const suites = [
    ["rust/check-parity.mjs"],
    ["rust/tests/runtime.mjs", runtime],
    ["rust/web/test.mjs", wasm],
    // Detect a trap, a hang and memory growth before testing the real module.
    ["rust/tests/boundary_fuzz.mjs", "--selftest"],
];
for (const file of readdirSync("rust/tests").sort()) {
    // Runtime takes the directory. Checkpoint and grains exchange native fixtures in CI.
    if (!file.endsWith(".mjs") || ["runtime.mjs", "checkpoint.mjs", "grains.mjs"].includes(file)) continue;
    suites.push([`rust/tests/${file}`, wasm]);
}

if (list) {
    console.log(JSON.stringify(suites));
} else if (!statSync(wasm, { throwIfNoEntry: false })?.isFile()) {
    const message = `Missing WebAssembly build: ${wasm}. Run sh rust/package.sh --runtime first.`;
    console.error(message);
    if (process.env.GITHUB_STEP_SUMMARY) appendFileSync(process.env.GITHUB_STEP_SUMMARY, message + "\n");
    process.exitCode = 2;
} else {
    await replay();
}

async function replay() {
    const started = performance.now();
    const logs = mkdtempSync(join(tmpdir(), "chrono-wasm-"));
    const failures = [];
    let next = 0;
    async function worker() {
        while (next < suites.length && !(failFast && failures.length)) {
            const index = next++;
            const command = suites[index];
            const name = command[0] + (command[1] === "--selftest" ? " --selftest" : "");
            const log = join(logs, String(index));
            const fd = openSync(log, "w");
            const start = Date.now();
            const status = await new Promise(resolve => {
                const child = spawn(process.execPath, command, { stdio: ["ignore", fd, fd] });
                closeSync(fd);
                child.on("error", error => resolve(error.message));
                child.on("close", (code, signal) => resolve(signal ?? code));
            });
            const elapsed = Date.now() - start;
            console.log(`[${index + 1}/${suites.length}] ${name} (${elapsed} ms)`);
            process.stdout.write(readFileSync(log));
            rmSync(log);
            if (status !== 0) failures.push({ index, name, status, elapsed });
        }
    }

    try {
        await Promise.all(Array.from({ length: jobs }, worker));
    } finally {
        rmSync(logs, { recursive: true, force: true });
    }
    const elapsed = ((performance.now() - started) / 1000).toFixed(2);
    const result = `WebAssembly: ${next} of ${suites.length} run, ${failures.length} failed in ${elapsed} s (${jobs} workers)`;
    console.log(result);
    failures.sort((a, b) => a.index - b.index);
    const lines = failures.map(({ name, status, elapsed }) => `- \`${name}\` failed (${status}, ${elapsed} ms)`);
    if (process.env.GITHUB_STEP_SUMMARY) {
        appendFileSync(process.env.GITHUB_STEP_SUMMARY, ["### " + result, ...lines].join("\n") + "\n");
    }
    if (failures.length) {
        console.error(lines.join("\n"));
        process.exitCode = 1;
    }
}
