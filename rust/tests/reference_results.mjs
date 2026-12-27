import assert from "node:assert/strict";
import { measure } from "../reference-results.mjs";

const header = "git log -1 --format=%H\n" + "a".repeat(40) + "\n";
const report = `### Reference replays
| [a](tests/a.csv) | 200 × 4 | [Rust](tests/shared.rs) · [Wasm](tests/a.mjs) |
| [b](tests/b.csv) | 1 × 1 | [Rust](tests/shared.rs) · [Wasm](tests/b.mjs) |
## P0 verification`;
const native = header + `
    Running tests/shared.rs (target/debug/deps/shared)
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.10s
`;
const wasm = header + `
[2/2] rust/tests/b.mjs (3 ms)
[1/2] rust/tests/a.mjs (6 ms)
WebAssembly: 2 of 2 run, 0 failed
`;
assert.deepEqual(measure(report, native, wasm).both, { passed: 2, total: 2, percent: "100.00%" });
const failed = wasm.replace("0 failed", "1 failed") + "- `rust/tests/a.mjs` failed (1, 6 ms)\n";
const partial = measure(report, native, failed);
assert.equal(partial.both.percent, "50.00%");
assert.deepEqual(partial.missing, [{ name: "a", rust: true, wasm: false }]);
const extra = native.replace("shared.rs", "other.rs");
assert.equal(measure(report, extra, wasm).rust.percent, "0.00%");
assert.equal(measure(report, native.replace("0 ignored", "1 ignored") + extra, wasm).both.passed, 0);
assert.throws(() => measure(report, native, wasm.replace("aa", "bb")), /same Actions checkout/);
assert.throws(() => measure(report, native, wasm.replace("2 of", "1 of")), /Incomplete/);
assert.throws(() => measure(report, native, wasm.replace("2/2", "1/2")), /duplicate/);
assert.throws(() => measure(report, native, wasm.replace("0 failed", "1 failed")), /failure details/);
assert.throws(() => measure(report.replaceAll("b.csv", "a.csv"), native, wasm), /fixture row/);
