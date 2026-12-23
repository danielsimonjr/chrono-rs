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
assert.ok(summary.includes("| [ChValue.h](a.tsv) | 1 | 0 | 0 | 1 | 0 |"));
assert.ok(summary.includes("| **All reviewed declarations** | 1 | 0 | 0 | 1 | 0 |"));
const indirect = reviewSummary(new Map([[path, { file: "rust/audits/a.tsv",
    rows: [["angle()", "1", "missing", "missing", "rust/tests/a.rs (not named) — Through a step."]] }]]));
assert.ok(indirect.includes("| [ChValue.h](a.tsv) | 1 | 1 | 1 | 0 | 1 |"));
assert.throws(() => declarationRows(audit.replace("angle()", "}"), "};", () => true), /named declaration/);

assert.equal(csv([["a", 'say "b"']], ["x", "y"]), '"x","y"\r\n"a","say ""b"""\r\n');

// Each kind of wrong row must be found, and the correct row must pass.
{
    const { auditFindings } = await import("../audit-rows.mjs");
    const rust = new Map([
        ["rust/src/math.rs", "pub struct Frame { pub pos: f64 }\nimpl Frame {\n    pub const fn new() -> Self { Frame { pos: 0.0 } }\n}\n"],
        ["rust/src/math/ops.rs", "impl Frame {\n    pub fn inverse(&self) -> Self { *self }\n}\n#[derive(Clone)]\npub struct Pose;\n"],
        ["rust/src/other.rs", "pub fn far() {}\npub struct Body;\nimpl Body { pub fn far_member(&self) {} pub fn new() -> Self { Body } }\n"],
    ]);
    const web = new Map([["rust/web/chrono.mjs",
        "export async function createFrameOps() { return { inverse(a) { return a; }, compose: (a) => a }; }\n"]]);
    const tests = new Map([
        ["rust/tests/frame.rs", "#[path = \"common/helper.rs\"]\nmod helper;\nfn t() { Frame::new(); }\n"],
        ["rust/tests/common/helper.rs", "fn h(f: Frame) { f.inverse(); }\n"],
        ["rust/tests/frame.mjs", "import { run } from \"./common/run.mjs\";\n"],
        ["rust/tests/common/run.mjs", "export const run = ops => ops.inverse([]);\n"],
        ["rust/tests/other.rs", "fn t() { Pose; }\n"],
    ]);
    const row = (rustField, js, evidence, name = "Inverse()") => ["src/chrono/core/ChFrame.h", "9", name, rustField, js, evidence];
    const good = row("rust/src/math.rs Frame::inverse", "createFrameOps.inverse", "rust/tests/frame.rs + rust/tests/frame.mjs — Inverse.");
    const kinds = rows => auditFindings(rows, rust, web, p => tests.get(p)).map(f => f.kind);
    assert.deepEqual(kinds([good]), []);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::new", "createFrameOps.compose", "rust/tests/frame.rs — Through a helper.")]), []);
    assert.deepEqual(kinds([row("rust/src/math.rs Pose::clone", "missing", "missing")]), []);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::invert", "missing", "missing")]), ["rust-member"]);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::far_member", "missing", "missing")]), ["rust-member-elsewhere"]);
    assert.deepEqual(kinds([row("rust/src/math.rs Fram::inverse", "missing", "missing")]), ["rust-item"]);
    assert.deepEqual(kinds([row("rust/src/math.rs Body", "missing", "missing")]), ["rust-elsewhere"]);
    assert.deepEqual(kinds([row("rust/src/math.rs keeps the pose", "missing", "missing")]), ["rust-prose"]);
    assert.deepEqual(kinds([row("rust/src/absent.rs Frame", "missing", "missing")]), ["rust-file"]);
    assert.deepEqual(kinds([row("missing", "createFrameOp.inverse", "missing")]), ["js-export"]);
    assert.deepEqual(kinds([row("missing", "createFrameOps.invert", "missing")]), ["js-name"]);
    assert.deepEqual(kinds([row("missing", "missing", "rust/tests/absent.rs — No file.")]), ["test-file"]);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "missing", "rust/tests/other.rs — Unrelated.")]), ["test-unnamed"]);
    assert.deepEqual(kinds([row("missing", "createFrameOps.compose", "rust/tests/frame.mjs — Unrelated.")]), ["test-unnamed"]);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "missing", "rust/tests/other.rs (not named) — Runs a step.")]), []);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "missing", "rust/tests/absent.rs (not named) — No file.")]), ["test-file"]);
    // A generic member needs the type in the test too.
    assert.deepEqual(kinds([row("rust/src/other.rs Body::new", "missing", "rust/tests/frame.rs — Other type.")]), ["test-unnamed"]);
    // Evidence that starts with missing claims no test; a destructor may use prose.
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "dropped by the caller", "missing — No test.", "~ChFrame()")]), []);
}
