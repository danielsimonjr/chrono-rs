// Exercise the inventory checker without depending on a full C++ checkout.
import assert from "node:assert/strict";
import { csv, sourceIndex } from "../parity-index.mjs";

const inventory = new Map([
    ["core, functions", { track: "Core", status: "Partial P0" }],
    ["other", { track: "Core", status: "Missing P2" }],
]);
const files = new Set(["src/chrono/Ch.cpp", "rust/src/function.rs", "rust/tests/test.rs",
    "rust/tests/test.mjs", "src/demos/demo.cpp"]);
const read = text => sourceIndex(text, inventory, path => files.has(path));
const partial = '| core, functions<br>Partial P1 | [Ch.cpp](../src/chrono/Ch.cpp)<br>[function.rs](src/function.rs) | ' +
    '[Native](tests/test.rs)<br>[Wasm](tests/test.mjs) | [demo.cpp](../src/demos/demo.cpp)<br>Check "A", then B. |';
const missing = '| other<br>Missing P2 | [Ch.cpp](../src/chrono/Ch.cpp)<br>— | —<br>— | [demo.cpp](../src/demos/demo.cpp)<br>Test. |';
const input = ["## Core", partial, missing].join("\n");
const { text, rows } = read(input);
assert.equal(text, input.replace("Partial P1", "Partial P0"));
assert.deepEqual(read(text), { text, rows });
assert.deepEqual(rows[0], ["P0", "Partial", "Core", "core, functions", "src/chrono/Ch.cpp",
    "rust/src/function.rs", "rust/tests/test.rs", "rust/tests/test.mjs", "src/demos/demo.cpp", 'Check "A", then B.']);
assert.deepEqual(rows[1], ["P2", "Missing", "Core", "other", "src/chrono/Ch.cpp",
    "", "", "", "src/demos/demo.cpp", "Test."]);
assert.ok(csv(rows).includes('"core, functions","src/chrono/Ch.cpp"'));
assert.ok(csv(rows).includes('"Check ""A"", then B."\r\n'));
assert.throws(() => read(input.replace(missing, "")), /Missing source index entry/);
assert.throws(() => read(input + "\n" + partial), /repeated area/);
assert.throws(() => read(input.replace("## Core", "## Exchange")), /Unexpected/);
assert.throws(() => read(input.replace("src/function.rs", "src/absent.rs")), /Missing file/);
assert.throws(() => read(input.replace("[function.rs](src/function.rs)", "—")), /Rust coverage/);
assert.throws(() => read(input.replace("[Native]", "[Wasm]")), /Incorrect label/);
assert.throws(() => read(input.replace("tests/test.mjs", "tests/test.rs")), /Invalid source link/);
assert.throws(() => read(input.replace("—<br>—", "[Native](tests/test.rs)<br>—")), /Unexpected tests/);
assert.throws(() => read(input.replace("Test.", "")), /Missing source or proposed check/);
assert.throws(() => read(input.replace("src/chrono/", "src/../chrono/")), /Missing file/);
