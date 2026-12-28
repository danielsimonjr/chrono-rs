// Match the PARITY.md fixture inventory to the native and Wasm jobs of one Actions run.
import { readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";

export // Each CSV receives one vote. A job log is evidence for a suite, not individual values.
function measure(report, nativeLog, wasmLog) {
    const clean = log => log.replace(/\x1b\[[0-9;]*m/g, "").replace(/^(?:[^\n]*?\t)?\d{4}-\d\d-\d\dT\S+Z /gm, "");
    const native = clean(nativeLog);
    const wasm = clean(wasmLog);
    const revision = log => /git log -1 --format=%H\r?\n([0-9a-f]{40})/i.exec(log)?.[1];
    const sha = revision(native);
    if (!sha || sha !== revision(wasm)) throw Error("Use native and Wasm logs from the same Actions checkout");

    const passed = new Set();
    // Cargo writes target names to stderr and libtest writes results to
    // stdout. Actions can interleave the streams, including the next
    // target's name before the previous summary. Within each stream the
    // targets of one sequential cargo test invocation stay in order.
    const targets = [...native.matchAll(/^\s*(?:Running|Doc-tests) ([^\r\n]+)/gm)];
    const summaries = [...native.matchAll(/^test result: .+$/gm)];
    if (targets.length !== summaries.length) throw Error("Incomplete native replay log");
    const seen = new Set();
    for (const [i, [, target]] of targets.entries()) {
        // Unit tests and doctests consume a summary too.
        const test = /^(tests\/\w+\.rs) /.exec(target)?.[1];
        if (!test) continue;
        if (seen.has(test)) throw Error("Duplicate native target: " + test);
        seen.add(test);
        if (/^test result: ok\. [1-9]\d* passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;/.test(summaries[i][0])) {
            passed.add(test);
        }
    }
    const summary = /WebAssembly: (\d+) of (\d+) run, (\d+) failed/.exec(wasm);
    if (!summary || summary[1] !== summary[2]) throw Error("Incomplete Wasm replay log");
    const runs = [...wasm.matchAll(/^\[(\d+)\/(\d+)\] (\S+)(?: --selftest)? \(\d+ ms\)/gm)];
    if (runs.length !== Number(summary[1]) || new Set(runs.map(m => m[1])).size !== runs.length ||
        runs.some(m => m[2] !== summary[2] || Number(m[1]) < 1 || Number(m[1]) > runs.length)) {
        throw Error("Missing or duplicate Wasm suite results");
    }
    const failed = [...wasm.matchAll(/^- `([^` ]+)(?: --selftest)?` failed \(/gm)];
    if (failed.length !== Number(summary[3])) throw Error("Missing Wasm failure details");
    const ok = new Set(runs.map(m => m[3].replace(/^rust\//, "")));
    for (const [, path] of failed) ok.delete(path.replace(/^rust\//, ""));

    const names = new Set();
    let rust = 0, js = 0, both = 0;
    const missing = [];
    const inventory = report.split("### Reference replays")[1]?.split("## P0 verification")[0];
    if (!inventory) throw Error("Missing Reference replays section");
    for (const line of inventory.split(/\r?\n/)) {
        if (!line.startsWith("| [")) continue;
        const match = /^\| \[([a-z0-9-]+)\]\(tests\/\1\.csv\) \| \d+ × .*\[Rust\]\((tests\/\w+\.rs)\).*\[Wasm\]\((tests\/\w+\.mjs)\)/.exec(line);
        if (!match || names.has(match[1])) throw Error("Invalid or duplicate fixture row: " + line);
        const [, name, rs, mjs] = match;
        names.add(name);
        const r = passed.has(rs), w = ok.has(mjs);
        rust += Number(r);
        js += Number(w);
        if (r && w) both++;
        else missing.push({ name, rust: r, wasm: w });
    }
    if (!names.size || !passed.size) throw Error("Empty fixture inventory or missing native results");
    const result = n => ({ passed: n, total: names.size, percent: (100 * n / names.size).toFixed(2) + "%" });
    return { sha, rust: result(rust), wasm: result(js), both: result(both), missing };
}

if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url) {
    const [native, wasm, report] = process.argv.slice(2);
    if (!report || process.argv.length !== 5) {
        console.error("Usage: node rust/reference-results.mjs native.log wasm.log PARITY.md");
        process.exit(2);
    }
    const read = path => readFileSync(path, "utf8");
    const results = measure(read(report), read(native), read(wasm));
    console.log(JSON.stringify(results, null, 2));
    if (results.missing.length) process.exitCode = 1;
}
