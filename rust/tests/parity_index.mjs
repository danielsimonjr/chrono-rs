// Exercise the inventory checker without depending on a full C++ checkout.
import assert from "node:assert/strict";
import { declarationRows, fileRows, reviewSummary, sourceArea } from "../parity-files.mjs";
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

assert.equal(sourceArea("src/chrono/physics/ChShaftsClutch.h"), "physics, shafts and hydraulics");
assert.equal(sourceArea("src/chrono/physics/ChContactNSC.h"), "collision, physics contact");
assert.equal(sourceArea("src/chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.cpp"), "chrono_vehicle, tires and terrain");
assert.equal(sourceArea("src/chrono_vehicle/fmi/ChVehicleFMI.h"), "chrono_fmi, chrono_vehicle/fmi");
assert.equal(sourceArea("src/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.cpp"), "chrono_fsi/tdpf");
const path = "src/chrono/core/ChValue.h";
const mapped = new Map([[path, [{ name: "core-a", rust: "rust/src/math.rs" },
    { name: "core-b", rust: "rust/src/math.rs" }]]]);
const audit = "name\tline\trust\tjs\tevidence\nangle()\t1\trust/src/function.rs\tangle\tmissing\n";
const count = header => declarationRows(audit, header, p => files.has(p)).length;
assert.equal(count("double angle() const;"), 1);
assert.equal(count(undefined), 1);
assert.throws(() => count("double value() const;"), /Check declaration/);
assert.throws(() => declarationRows(audit, undefined, () => false), /Check paths/);
const audits = new Map([[path, { file: "a.tsv", count: 1 }]]);
const list = paths => fileRows(paths, inventory, mapped, audits);
assert.deepEqual(list(["src/chrono/CMakeLists.txt", path]), [[path, "P0", "Partial", "Core",
    "core, functions", "rust/src/math.rs", "core-a core-b", "a.tsv", "1"]]);
assert.throws(() => list([path, path]), /Duplicate file/);
assert.throws(() => list([]), /absent from Git index/);
assert.throws(() => list(["src/chrono_new/ChValue.cpp"]), /No PARITY.md/);
assert.deepEqual(declarationRows(audit, undefined, () => true)[0],
    ["angle()", "1", "rust/src/function.rs", "angle", "missing"]);
assert.throws(() => declarationRows(audit + audit.split("\n")[1], undefined, () => true), /repeated declaration/);
assert.throws(() => declarationRows(audit.replace("angle()", ""), undefined, () => true), /Incomplete/);

const entry = declarationRows(audit, undefined, () => true);
const summary = reviewSummary(new Map([[path, { file: "rust/audits/a.tsv", rows: entry }]]));
assert.ok(summary.includes("| [ChValue.h](a.tsv) | 1 | 0 | 0 | 1 |"));
assert.ok(summary.includes("| **All reviewed declarations** | 1 | 0 | 0 | 1 |"));
assert.throws(() => declarationRows(audit.replace("angle()", "}"), "};", () => true), /named declaration/);
