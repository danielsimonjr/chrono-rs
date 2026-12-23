// Exercise the inventory checker without depending on a full C++ checkout.
import assert from "node:assert/strict";
import { csv, declarationRows, fileRows, reviewSummary, sourceArea } from "../parity-files.mjs";

const inventory = new Map([
    ["core, functions", { track: "Core", status: "Partial P0" }],
    ["other", { track: "Core", status: "Missing P2" }],
]);
const files = new Set(["rust/src/function.rs"]);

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

assert.equal(csv([["a", 'say "b"']], ["x", "y"]), '"x","y"\r\n"a","say ""b"""\r\n');
