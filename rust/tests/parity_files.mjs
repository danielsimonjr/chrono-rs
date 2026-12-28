// Exercise the inventory checker without depending on a full C++ checkout.
import assert from "node:assert/strict";
import { auditCounts, auditProgress, auditRegistry, auditTotals, declarationSource, cellState, checkCompleteAreas, closedShare, csv, declarationRows, entryStates, fileRows, folderRows, openListing,
    reviewSummary, rowState, sourceArea } from "../parity-files.mjs";

assert.equal(closedShare({ open: 0, closed: 0 }), "—");
assert.equal(closedShare({ open: 0, closed: 1 }), "100.0%");
assert.equal(closedShare({ open: 1, closed: 2967 }), "99.97%");
assert.equal(closedShare({ open: 1, closed: 28095 }), "99.996%");
assert.equal(closedShare({ open: 1, closed: 999999 }), "<100%");

{
    const row = { open: 24, closed: 28100, na: 5610 };
    const report = auditProgress({ row, rust: { open: 1, closed: 28095 }, js: { open: 0, closed: 42 } });
    assert.ok(report.includes("99.91%** (28,100 of 28,124 applicable entries)"));
    assert.ok(report.includes("24 open and 5,610 inapplicable"));
    assert.ok(report.includes("Rust covers **99.996%**"));
    assert.ok(report.includes("JavaScript covers **100.0%**"));
}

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
const coverage = auditTotals(new Map(["A.hpp", "B.h", "K.cu", "K.cuh", "bullet/(folder)"].map(name =>
    ["src/chrono/" + name, { rows: entry }])));
assert.ok(coverage.includes("Individual audits cover 2 headers and 2 CUDA files. Other source audits: 0. Embedded library folder audits: 1."));
const summary = reviewSummary(new Map([[path, { file: "rust/audits/a.tsv", rows: entry }]]));
assert.ok(summary.includes("| [ChValue.h](a.tsv) | 1 | 1 | 0 | 0 | 0 / 0 / 1 | 0 / 0 / 1 | 1 / 0 / 0 | 100.0% | 100.0% | 0.0% |"));
assert.ok(summary.includes("| **All reviewed declarations** | 1 | 1 | 0 | 0 |"));
assert.ok(summary.includes("| src/chrono/core | 1 | 1 | 1 | 0 | 0 | 0.0% |"));
// A test marked (not named) leaves the test column open.
const indirect = reviewSummary(new Map([[path, { file: "rust/audits/a.tsv",
    rows: [["angle()", "1", "missing", "missing", "rust/tests/a.rs (not named) — Through a step."]] }]]));
assert.ok(indirect.includes("| [ChValue.h](a.tsv) | 1 | 1 | 0 | 0 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0.0% | 0.0% | 0.0% |"));

// Not applicable cells: the exact form with a reason, and nothing else.
const na = "missing — n/a: destructor";
assert.equal(cellState(na), "na");
assert.equal(cellState("missing"), "open");
assert.equal(cellState("missing — not compared"), "open");
assert.equal(cellState("rust/src/math.rs Frame"), "closed");
for (const broken of ["missing — n/a:", "missing — n/a:  . ", "missing — n/a: not ported", "missing — n/a: No port of the class",
    "missing — n/a: no getter", "missing - n/a: destructor", "missing — N/A: destructor", "missing — n/a destructor",
    "n/a: destructor", "missing: n/a: destructor"]) {
    assert.throws(() => cellState(broken), /n\/a|reason/, broken);
}
assert.equal(cellState("missing — n/a: a solver hook; rust/src/solver.rs Solver::solve does its work"), "na");
// A reason that cites a file of the port must name an existing one.
const naAudit = `name\tline\trust\tjs\tevidence\n~ChValue()\t1\t${na}; rust/src/gone.rs\t${na}\t${na}\n`;
assert.throws(() => declarationRows(naAudit, undefined, p => p !== "rust/src/gone.rs"), /Check paths/);
assert.equal(declarationRows(naAudit, undefined, () => true).length, 1);
assert.throws(() => declarationRows(naAudit.replaceAll(na, "missing — n/a: not ported"), undefined, () => true), /no reason/);
// Row states: open beats n/a and closed; all n/a is n/a.
const named = "rust/tests/a.rs + rust/tests/a.mjs";
assert.deepEqual(entryStates(["x", "1", na, na, na]), ["na", "na", "na"]);
assert.deepEqual(entryStates(["x", "1", "rust/src/a.rs A", "createA", named]), ["closed", "closed", "closed"]);
assert.deepEqual(entryStates(["x", "1", "rust/src/a.rs A", "createA", "rust/tests/a.rs (not named) + rust/tests/a.mjs"]),
    ["closed", "closed", "closed"]);
assert.deepEqual(entryStates(["x", "1", "rust/src/a.rs A", "createA", named], new Set(["rust", "tests"])), ["open", "closed", "open"]);
assert.equal(rowState(["na", "na", "na"]), "na");
assert.equal(rowState(["closed", "na", "closed"]), "closed");
assert.equal(rowState(["closed", "na", "open"]), "open");
{
    const rows = [["a", "1", na, na, na], ["b", "2", "rust/src/a.rs A", na, named], ["c", "3", "rust/src/a.rs A", "missing", named]];
    const audits = new Map([[path, { file: "rust/audits/a.tsv", rows }]]);
    const { total } = auditCounts(audits, new Map([[`${path}:2`, new Set(["rust"])]]));
    assert.deepEqual(total.row, { open: 2, na: 1, closed: 0 });
    assert.deepEqual(total.js, { open: 1, na: 2, closed: 0 });
    assert.deepEqual(auditCounts(audits).total.row, { open: 1, na: 1, closed: 1 });
    const totals = auditTotals(audits);
    assert.ok(totals.includes("| Entries | 1 | 1 | 1 | 50.0% |"));
    assert.ok(totals.includes("| JavaScript items | 1 | 2 | 0 | 0.0% |"));
    // Complete in both directions: a closed area must read Complete, and a
    // Complete area needs an audit without open entries for each header.
    const areas = status => new Map([["core, functions", { status }], ["chrono_thirdparty", { status: "External" }]]);
    const closedAudits = new Map([[path, { file: "rust/audits/a.tsv", rows: rows.slice(0, 2) }]]);
    const headers = [path, "src/chrono_thirdparty/x.h"];
    assert.throws(() => checkCompleteAreas(areas("Partial P0"), headers, auditCounts(closedAudits)), /mark it Complete/);
    checkCompleteAreas(areas("Complete P0"), headers, auditCounts(closedAudits));
    assert.throws(() => checkCompleteAreas(areas("Complete P0"), headers, auditCounts(audits)), /open entries/);
    assert.throws(() => checkCompleteAreas(areas("Complete P0"), [...headers, "src/chrono/core/ChNew.h"],
        auditCounts(closedAudits)), /no audit for src\/chrono\/core\/ChNew.h/);
    assert.throws(() => checkCompleteAreas(areas("Complete P0"), [], auditCounts(closedAudits)), /no headers/);
    checkCompleteAreas(areas("Partial P0"), headers, auditCounts(audits));
    // The open listing: whole path segments, open columns and folder totals.
    const two = new Map([...audits, ["src/chrono/coreX/ChOther.h", { file: "rust/audits/b.tsv", rows: rows.slice(2) }]]);
    const listing = openListing(two, new Map([[`${path}:2`, new Set(["tests"])]]), "src/chrono/core/");
    assert.deepEqual(listing.slice(0, 3), [`${path} (2 of 3 open)`, "  2\tb\topen: tests", "  3\tc\topen: js"]);
    assert.ok(!listing.some(l => l.includes("coreX")));
    assert.ok(listing.includes("| src/chrono/core | 1 | 2 | 3 |"));
    assert.ok(openListing(two).includes("| **All** | 2 | 2 | 4 |"));
    assert.throws(() => openListing(two, new Map(), "src/chrono/cor"), /No audited header/);
}
assert.throws(() => declarationRows(audit.replace("angle()", "}"), "};", () => true), /named declaration/);

assert.equal(csv([["a", 'say "b"']], ["x", "y"]), '"x","y"\r\n"a","say ""b"""\r\n');

// A folder audit: one entry for each class, located by relative path and line.
{
    const head = "name\tsource\trust\tjs\tevidence\n";
    const good = "cbtBox\tShapes/cbtBox.h:2\trust/src/function.rs Box\tcreateBox\trust/tests/a.rs — A box.\n";
    const headers = new Map([["src/x/Shapes/cbtBox.h", "// box\nclass cbtBox {\n"]]);
    const rows = text => folderRows(head + text, "src/x", p => headers.get(p), p => p === "rust/src/function.rs" || p === "rust/tests/a.rs");
    assert.deepEqual(rows(good)[0].slice(0, 2), ["cbtBox", "Shapes/cbtBox.h:2"]);
    assert.throws(() => rows(good.replace(":2", ":1")), /Check class/);
    assert.throws(() => rows(good.replace("Shapes/cbtBox.h:2", "Shapes/cbtBox.h")), /relative\/path/);
    assert.throws(() => rows(good.replace("Shapes/", "../")), /relative\/path/);
    assert.throws(() => rows(good.replace("cbtBox.h:2", "cbtGone.h:2")), /No header/);
    assert.throws(() => rows(good + good), /new named class/);
    assert.throws(() => rows(good.replace("rust/tests/a.rs", "rust/tests/b.rs")), /Check paths/);
    assert.throws(() => rows(good.replace("createBox", "missing — n/a: not ported")), /no reason/);
    assert.throws(() => folderRows(head, "src/x", undefined, () => true), /Empty folder audit/);
    assert.equal(folderRows(head + good, "src/x", undefined, () => true).length, 1);
}

// Each kind of wrong row must be found, and the correct row must pass.
{
    const { auditFindings, rustReferenceKind } = await import("../audit-rows.mjs");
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
        ["rust/gpu/tests/frame.rs", "fn t() { Frame::new().inverse(); }\n"],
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
    // File presence does not establish a symbol. A module-wide claim can cite
    // several files, but must state why no individual item applies.
    const bare = "rust/src/math.rs";
    const mixed = "rust/src/math.rs Frame::inverse + rust/src/other.rs";
    const reason = " — module-wide: the namespace spans both public modules";
    for (const join of ["and", "or"]) {
        const pair = `${bare} ${join} rust/src/other.rs`;
        assert.equal(rustReferenceKind(pair), "moduleOnly");
        assert.equal(rustReferenceKind(pair + " Body"), "mixed");
        assert.deepEqual(kinds([row(pair + reason, good[4], good[5])]), []);
    }
    for (const field of [bare, mixed]) {
        assert.deepEqual(kinds([row(field, good[4], good[5])]), ["rust-module"]);
        assert.deepEqual(kinds([row(field + reason, good[4], good[5])]), []);
    }
    for (const invalid of ["", "  ", " . "]) {
        assert.deepEqual(kinds([row(bare + " — module-wide: " + invalid, good[4], good[5])]), ["rust-module"]);
    }
    assert.deepEqual(kinds([row("rust/src/absent.rs" + reason, good[4], good[5])]), ["rust-file"]);
    assert.deepEqual(kinds([row(mixed.replace("inverse", "absent") + reason, good[4], good[5])]), ["rust-member"]);

    const folder = "src/chrono/collision/bullet/(folder)";
    const folderText = "name\tsource\trust\tjs\tevidence\ncbtBox\tcbtBox.h:2\t" +
        mixed + reason + "\t" + good[4] + "\t" + good[5] + "\n";
    const refs = new Map([
        [path, { file: "a.tsv", rows: [
            ["bare", "1", bare, good[4], good[5]],
            ["module", "2", bare + ", rust/src/other.rs" + reason, good[4], good[5]],
            ["named", "3", good[3] + " + rust/src/other.rs Body", good[4], good[5]],
            ["open", "4", "missing", good[4], good[5]],
            ["other", "5", "rust/gpu/src/scm.rs contact", good[4], good[5]],
            ["na", "6", na, na, na],
        ] }],
        [folder, { file: "bullet.folder.tsv", rows: folderRows(folderText, folder, undefined, () => true) }],
    ]);
    const flags = new Map([[`${path}:1`, new Set(["rust"])]]);
    const { total, headers } = auditCounts(refs, flags);
    assert.deepEqual(total.references, { named: 1, moduleOnly: 2, mixed: 1, external: 1 });
    assert.deepEqual(total.row, { closed: 4, open: 2, na: 1 });
    assert.equal(headers.get(folder).references.mixed, 1);
    const report = reviewSummary(refs, flags);
    assert.ok(report.includes("| 1 | 2 | 1 | 1 |"));
    assert.ok(report.includes("| 1 | Modules only | **Missing rationale** |"));
    assert.ok(report.includes("| cbtBox.h:2 | Mixed | the namespace spans both public modules |"));
    assert.ok(auditProgress(total).includes("2 module-only and 1 mixed"));
    assert.ok(auditProgress(total).includes("4 of 6 applicable entries"));

    // Tests of the GPU crate must name the item too.
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "missing", "rust/gpu/tests/frame.rs — On a GPU.")]), []);
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::far_member", "missing", "missing")]), ["rust-member-elsewhere"]);
    assert.deepEqual(kinds([row("rust/src/other.rs Body::far_member", "missing", "rust/gpu/tests/frame.rs — Other.")]), ["test-unnamed"]);
    assert.deepEqual(kinds([row("rust/src/other.rs Body::far_member", "missing", "rust/gpu/tests/frame.rs (not named) — Runs.")]), []);
    assert.deepEqual(kinds([row("missing", "missing", "rust/gpu/tests/absent.rs — No file.")]), ["test-file"]);
    // A generic member needs the type in the test too.
    assert.deepEqual(kinds([row("rust/src/other.rs Body::new", "missing", "rust/tests/frame.rs — Other type.")]), ["test-unnamed"]);
    // Evidence that starts with missing claims no test; a destructor may use prose.
    assert.deepEqual(kinds([row("rust/src/math.rs Frame::inverse", "dropped by the caller", "missing — No test.", "~ChFrame()")]), []);
}

// New files in a partial area must fail even if no existing count changes.
// Exercise the same classifier and registry used for the actual checkout.
{
    const first = "src/chrono/core/ChValue.h";
    const catalog = new Set(["ChValue.h.tsv"]);
    const headers = paths => {
        const byName = new Map();
        for (const path of paths) {
            const name = path.split("/").at(-1);
            if (declarationSource(name)) byName.set(name, [...(byName.get(name) ?? []), path]);
        }
        return byName;
    };
    const baseline = headers([first, "src/chrono_thirdparty/foo.h", "src/chrono/collision/bullet/bullet.h",
        "src/tests/fixture.h", "src/chrono/core/ChValue.cpp"]);
    const expected = new Map([[first, "rust/audits/ChValue.h.tsv"]]);
    assert.deepEqual(auditRegistry([first], baseline, catalog), expected);
    const swig = "src/chrono_swig/interface/core/ChSystem.i";
    const mixed = new Map([[first, { rows: [] }], [swig, { rows: [] }]]);
    assert.ok(auditTotals(mixed).includes("1 headers and 0 CUDA files. Other source audits: 1."));
    assert.equal(auditRegistry([swig], headers([swig]), new Set(["ChSystem.i.tsv"])).size, 1);
    assert.deepEqual(auditRegistry([first], undefined, catalog), expected);
    for (const ext of ["h", "hpp", "hh", "hxx", "inl", "ipp", "tpp", "tcc", "cu", "cuh"]) {
        const path = `src/chrono_dem/gpu/ChFresh.${ext}`;
        assert.throws(() => auditRegistry([first], headers([first, path]), catalog),
            error => error.message.includes("Add an audit for " + path));
    }
    assert.throws(() => auditRegistry([first, first], baseline, catalog), /Repeated audit/);
    assert.throws(() => auditRegistry([first], new Map(), catalog), /Stale audit/);
    for (const sources of [baseline, undefined])
        assert.throws(() => auditRegistry([first], sources, new Set()), /Missing audit/);
    const second = "src/chrono/fea/ChValue.h";
    const distinct = new Set(["core.ChValue.h.tsv", "fea.ChValue.h.tsv"]);
    assert.equal(auditRegistry([first, second], headers([first, second]), distinct).size, 2);
    assert.throws(() => auditRegistry([first, second], undefined, catalog), /Shared audit/);
    assert.throws(() => auditRegistry([first], undefined, new Set([...catalog, ...distinct])), /Ambiguous audit/);
}
