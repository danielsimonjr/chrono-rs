// Keep the migration summary and its reference links in sync with the inventory.
// Run with --write to refresh the counts, --csv to export the inventory or
// --rows to list the audit rows that name absent items or tests, or
// --open [FOLDER] to list the open audit entries by C++ folder and header.
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { auditFindings } from "./audit-rows.mjs";
import { auditCounts, auditTotals, checkCompleteAreas, closedShare, csv, declarationRows, fileRows, findingColumn,
    folderRows, openListing, reviewSummary } from "./parity-files.mjs";
import { existsSync, readFileSync, readdirSync, writeFileSync } from "node:fs";

const root = new URL("../", import.meta.url);
const file = path => new URL(path, root);
const read = path => readFileSync(file(path), "utf8");
const report = read("rust/PARITY.md");
const full = existsSync(file("src/chrono"));
const section = (start, end) => {
    const i = report.indexOf(start), j = report.indexOf(end, i + start.length);
    assert.ok(i >= 0 && j > i, `Missing section between ${start} and ${end}`);
    return report.slice(i, j);
};
const inventory = new Map();
const tracks = new Map();
for (const line of section("### Work by dependency", "### Reference replays").split("\n")) {
    if (!line.startsWith("| ") || line.startsWith("| Track") || line.startsWith("| ---")) continue;
    const track = line.split("|")[1].trim();
    assert.ok(track && !tracks.has(track), `Duplicate or empty track in ${line}`);
    tracks.set(track, []);
}
const totals = ["P0", "P1", "P2", "All"].map(priority =>
    ({ priority, partial: 0, missing: 0, complete: 0 }));
let external = 0;
for (const row of section("## Core library", "## Maintaining the inventory").split("\n")) {
    if (!row.startsWith("| ") || row.startsWith("| ---") || row.startsWith("| C++ area")) continue;
    const [, area, status, track, evidence, next] = row.split("|").map(x => x.trim());
    assert.ok(area && !inventory.has(area), `Duplicate or blank area in ${row}`);
    inventory.set(area, { status, track, evidence, next });
    assert.ok(tracks.has(track) && evidence && next, `Missing track, evidence or next check in ${row}`);
    if (!status.startsWith("Complete ")) tracks.get(track).push({ area, status, next });
    if (status === "External") {
        external++;
        continue;
    }
    const match = /^(Partial|Missing|Complete) (P[012])$/.exec(status);
    assert.ok(match, `Unknown status in ${row}`);
    for (const group of totals) {
        if (group.priority === "All" || group.priority === match[2]) group[match[1].toLowerCase()]++;
    }
}
assert.ok(inventory.size > 0);
if (full) {
    const covered = new Set([...inventory.keys()].flatMap(area => area.split(", ").map(s => s.split(/[ /]/)[0])));
    for (const dir of ["src", "src/chrono"]) {
        for (const entry of readdirSync(file(dir), { withFileTypes: true })) {
            if (!entry.isDirectory() || (dir === "src" && !entry.name.startsWith("chrono_"))) continue;
            assert.ok(covered.has(entry.name), `Missing area for ${dir}/${entry.name}`);
        }
    }
}

const milestones = section("### Reference replays", "## P0 verification");
const fixtures = new Set();
for (const line of milestones.split("\n").filter(line => line.startsWith("| ["))) {
    const [, name, rows, columns] = /\[([a-z0-9-]+)\]\(tests\/\1\.csv\) \| (\d+) × (\d+(?:\/\d+)*) \|/.exec(line) ?? [];
    assert.ok(name && !fixtures.has(name), `Malformed or duplicate fixture entry in ${line}`);
    fixtures.add(name);
    const csv = read(`rust/tests/${name}.csv`).trimEnd().split("\n");
    assert.equal(csv.length, Number(rows), `Row count for ${name}`);
    if (name === "models-feda-tire-corrected") {
        // Zero-filled placeholders can pass the general numeric check. The
        // corrected rig must produce every wrench for the original inputs.
        assert.ok(csv.every(row => row.split(",")[10] === "1"), "Nonfinite Pac02 wrench");
        const old = read("rust/tests/models-feda-tire.csv").trimEnd().split("\n");
        const input = row => row.split(",").slice(0, 10);
        assert.deepEqual(csv.slice(0, old.length).map(input), old.map(input), "Pac02 input sweep changed");
    }
    const widths = new Set();
    for (const row of csv) {
        const fields = row.split(",");
        widths.add(fields.length);
        if (name === "core-data-path") {
            const [prefix, file, fullPath, output, test] = fields;
            assert.ok(fullPath === prefix + file && output && test && !row.includes("\0"),
                "Invalid Chrono data path concatenation");
            continue;
        }
        if (name === "models-wrapper-shapes" || name === "models-wrapper-rigid") {
            const own = name.endsWith("shapes") ? fields.slice(1) : fields;
            const [wrapper, ...values] = own;
            // The first size of a mesh (kind 2, shape 2) is the name of its file.
            const text = fields[0] === "2" && fields[5] === "2" ? fields[13] : null;
            assert.ok(/^[A-Z][A-Za-z0-9_]+( walking beam)?$/.test(wrapper) || /^[a-z]+_[A-Za-z]+$/.test(wrapper), "Invalid wrapper name");
            assert.ok(values.every(v => v === text ? /^[A-Za-z0-9_-]+$/.test(v) : v !== "" && Number.isFinite(Number(v))),
                `Invalid value in ${name}: ${row}`);
            continue;
        }
        if (name === "core-members") {
            const [tag, item, initial, edited] = fields;
            const isTag = value => /^-?\d+$/.test(value) && Number(value) >= -2147483648 && Number(value) <= 2147483647;
            assert.ok(/^Ch[A-Za-z0-9_]+$/.test(tag) && /^_obj_\d+$/.test(item) &&
                isTag(initial) && isTag(edited), "Invalid archive item");
            continue;
        }
        if (name === "core-rebind-defaults") {
            const [tag, ...numbers] = fields;
            assert.ok(/^ChFunction[A-Za-z0-9_]+$/.test(tag) && numbers.length === 3 &&
                numbers.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid scalar constructor sample");
            continue;
        }
        if (name === "synchrono-messages") {
            const [label, index, kind] = fields;
            assert.ok(/^[a-z0-9_]+$/.test(label) && /^\d+$/.test(index) && /^[a-z_]+$/.test(kind),
                "Invalid SynChrono message row");
            continue;
        }
        if (name === "synchrono-approach") {
            // A case label, then the index, the factory flag and finite numbers.
            const [label, ...numbers] = fields;
            assert.ok(/^approach_[a-z]+$/.test(label) && numbers.every(x => x.trim() && Number.isFinite(Number(x))),
                "Invalid SynChrono approach row");
            continue;
        }
        if (name === "synchrono-controller") {
            // A label, then numbers; NaN is the C++ result for a degenerate line or triangle.
            const [label, ...numbers] = fields;
            assert.ok(/^(line|box|bary|quad|approach|map|spat)$/.test(label) &&
                numbers.every(x => /^-?nan$/.test(x) || (x.trim() && Number.isFinite(Number(x)))),
                "Invalid SynChrono controller row");
            continue;
        }
        if (name === "terrain-scm-report") {
            // Lines of the compiled text, or a label and finite numbers.
            const [label, ...values] = fields;
            assert.ok(label === "text" ? /^ \s*[A-Z][A-Za-z ()]+:(\s+[\d.e-]+)?/.test(values.join(",")) :
                /^(backend|gpu|available|force|timers|nodes)$/.test(label) &&
                values.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid SCMTerrain report row");
            continue;
        }
        if (name === "terrain-road-ground") {
            // The case, the kind of row, then finite numbers.
            const [test, label, ...values] = fields;
            assert.ok(/^[0-7]$/.test(test) && /^(shape|visual|knot|vertex|face|sphere|contact)$/.test(label) &&
                values.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid road ground row");
            continue;
        }
        if (name === "synchrono-gps") {
            const [label, ...numbers] = fields;
            assert.ok(/^(point|count|curve|radians)$/.test(label) && numbers.every(x => x.trim() && Number.isFinite(Number(x))),
                "Invalid SynGPSTools row");
            continue;
        }
        if (name === "synchrono-zombies") {
            // body rows carry the mesh names (file stems joined by ;) before the frames.
            const [label, ...rest] = fields;
            const numbers = label === "body" ? [...rest.slice(0, 3), ...rest.slice(4)] : rest;
            assert.ok(/^(body|null)$/.test(label) && (label === "null" || /^[A-Za-z0-9_.;-]*$/.test(rest[3])) &&
                numbers.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid SynChrono zombie row");
            continue;
        }
        if (name === "parser-output") {
            // Case, getter or call, then a number or a text with \n for a line break and \c for a comma.
            assert.ok(/^[a-z0-9_]+$/.test(fields[0]) && /^[A-Za-z0-9_.()]+$/.test(fields[1]), "Invalid parser row");
            continue;
        }
        if (name === "parser-fsi-yaml") {
            // File, then a call with its number and argument, a getter or an output name, then a number or a text.
            const [file, path, ...value] = fields;
            assert.ok(/^((data\/yaml|rust\/tests)\/[A-Za-z0-9_\/.-]+|scenes\/[a-z_]+)\.yaml$/.test(file) &&
                /^(type|(calls|get|output)\.[A-Za-z0-9_\/.: \[\]()-]+)$/.test(path) && value.length > 0, "Invalid parser call row");
            continue;
        }
        if (name === "rig-crm-yaml") {
            // File, then a member of the CRM terrain, or a refusal with its text.
            const [file, path, ...value] = fields;
            assert.ok(/^(data\/yaml\/[a-z_\/]+|scenes\/rig_[a-z_]+)\.yaml$/.test(file) &&
                /^(error|without_crm|rig\.[A-Za-z0-9_.]+)$/.test(path) && value.length > 0, "Invalid CRM terrain row");
            continue;
        }
        if (name === "parser-mbs-yaml" || name === "parser-fluid-yaml") {
            const [file, path, ...value] = fields;
            assert.ok(/^(data\/yaml|rust\/tests)\/[A-Za-z0-9_\/.-]+\.yaml$/.test(file) &&
                (path === "error" ? value.join(",") === "1" : /^[A-Za-z0-9_.\[\]-]+$/.test(path)),
                "Invalid description row");
            continue;
        }
        if (name === "fmi-description") {
            // Model, row kind, then description text (names, descriptions and quoted starts).
            const [model, kind] = fields;
            assert.ok(/^[A-Za-z0-9_-]+$/.test(model) && /^(model|unit|var|output|derivative|unknown|reject)$/.test(kind),
                "Invalid model description row");
            continue;
        }
        if (name === "fmi-units") {
            const [kind, ...numbers] = fields;
            assert.ok(/^(cs|cs2|me)$/.test(kind) && numbers.every(x => x.trim() && Number.isFinite(Number(x))),
                "Invalid FMU unit row");
            continue;
        }
        if (name === "fmi-external") {
            // Row kind, FMI version, then a list or check kind with a variable name, or numbers.
            const [kind, version, ...rest] = fields;
            const number = x => x.trim() && Number.isFinite(Number(x));
            const variable = /^[A-Za-z()]+$/;
            assert.ok(/^[23]$/.test(version) && (
                (kind === "list" && /^(states|real|int|inputs)$/.test(rest[0]) && variable.test(rest[1]) && rest.length === 2) ||
                (kind === "check" && /^(state|input|real|int|string)$/.test(rest[0]) && variable.test(rest[1]) && /^[01]$/.test(rest[2])) ||
                (/^(num|step|reject)$/.test(kind) && rest.every(number))), "Invalid external FMU row");
            continue;
        }
        if (name === "vehicle-cosim-terrain-types") {
            // N code,name / S name,code / F source,code,length,width; the source is a data path or hex text.
            const [kind, a, b, ...rest] = fields;
            const name = /^[A-Za-z_ ]*$/, number = x => x.trim() && Number.isFinite(Number(x));
            assert.ok((kind === "N" && number(a) && name.test(b) && !rest.length) ||
                (kind === "S" && name.test(a) && number(b) && !rest.length) ||
                (kind === "F" && /^(data\/[A-Za-z0-9_\/.-]+\.json|hex:[0-9a-f]*)$/.test(a) && [b, ...rest].length === 3 &&
                    [b, ...rest].every(number)), "Invalid terrain type row");
            continue;
        }
        if (name === "wheel-test-rig") {
            // I (setup), S (step) and F (function) rows of numbers; -1e300 marks a missing motor.
            const [kind, ...numbers] = fields;
            assert.ok(/^[ISF]$/.test(kind) && numbers.every(x => x.trim() && Number.isFinite(Number(x))),
                "Invalid wheel test rig row");
            continue;
        }
        if (name === "vehicle-cosim-base") {
            // Row kind, then numbers and printable text: names, paths and progress bars (an empty text included).
            const [kind, ...values] = fields;
            assert.ok(/^[A-Z]$/.test(kind) && (/^[TODPYZS]$/.test(kind) ? values.every(x => /^[\x20-\x7e]*$/.test(x)) :
                values.every(x => x.trim() && Number.isFinite(Number(x)))), "Invalid co-simulation base row");
            continue;
        }
        if (name.startsWith("vehicle-cosim-")) {
            // Row kind, then numbers; C++ prints NaN and infinite speeds of a zero radius,
            // and the A rows hold actuation names, the empty name included; a J row is a case
            // number and the bytes of a specification file in hex, a K, L or V row those of an output file, a Q row the name and the bytes of one (the empty file included); a W row holds the words of a text line.
            const [kind, ...values] = fields;
            assert.ok(/^[A-Z]$/.test(kind) && values.every((x, i) => (kind === "A" && /^[A-Za-z_]*$/.test(x)) ||
                (/^[JKLV]$/.test(kind) && i === 1 && /^[0-9a-f]+$/.test(x)) ||
                (kind === "W" && /^[\x21-\x2b\x2d-\x7e]+$/.test(x)) ||
                (kind === "Q" && name.endsWith("-sph") && (i === 1 ? /^[A-Za-z_]+[0-9]*\.csv$/ : /^[0-9a-f]*$/).test(x)) ||
                (x.trim() && (Number.isFinite(Number(x)) || /^-?(nan|inf)$/.test(x)))), "Invalid co-simulation row");
            continue;
        }
        if (name === "smc-physical" || name === "shafts-loads" || name === "vehicle-steering-limits" || name === "fsi-sph-render" || name === "terrain-crg" ||
            name === "field-elements" || name === "field-extractors" || name === "field-visual" || name === "field-properties") {
            // Rejected and degenerate inputs: C++ prints the NaN and infinite coefficients it was given, the
            // NaN loads of a zero gear ratio and the NaN steering angle estimate of a too small turning radius, the NaN spacings given to EstimateFsiSphRenderCount and
            // the NaN heights of OpenCRG roads with missing grid values; field-properties and field-elements print NaN for a getter that a class lacks and field-extractors for an extractor that returns nothing, field-visual for the √ of a negative eigenvalue.
            assert.ok(fields.every(x => x.trim() && (Number.isFinite(Number(x)) || /^-?(nan|inf)$/.test(x))),
                `Invalid data in ${name}`);
            continue;
        }
        if (name === "suspension-queries") {
            // Case, row kind, then numbers; kind 0 names the template, kind 2 a spring-damper and kind 5 a hardpoint.
            const [, kind] = fields;
            const label = { 0: 2, 2: 4, 5: 2 }[kind];
            assert.ok(/^\d+$/.test(fields[0]) && /^[0-5]$/.test(kind) && fields.every((x, i) =>
                i === label ? /^[A-Za-z0-9_ ]+$/.test(x) : x.trim() && Number.isFinite(Number(x))), "Invalid suspension query row");
            continue;
        }
        if (name === "driveline-sync" || name === "driveline-simple") {
            // Variant and GetTemplateName, then the numeric rows of the variant.
            assert.ok(/^\d+$/.test(fields[0]) && (fields.length === 2 ? /^(ShaftsDriveline[2468]WD|SimpleDriveline(XWD)?)$/.test(fields[1])
                : fields.every(x => x.trim() && Number.isFinite(Number(x)))), "Invalid driveline row");
            continue;
        }
        if (name === "generic-suspension") {
            // Case and kind, then the template, element names and joint types among numbers.
            const labels = { 0: [2], 1: [2], 3: [3], 4: [3], 12: [3, 4] }[fields[1]] ?? [];
            assert.ok(/^\d+$/.test(fields[0]) && /^\d+$/.test(fields[1]) && fields.every((x, i) =>
                labels.includes(i) ? /^[A-Za-z ]+$/.test(x) : x.trim() && Number.isFinite(Number(x))), "Invalid generic suspension row");
            continue;
        }
        if (name === "subsystem-reports") {
            // Case and kind, then the joint label (kind 6) in column 3 among numbers.
            assert.ok(/^\d+$/.test(fields[0]) && /^[0-7]$/.test(fields[1]) && fields.every((x, i) => i === 2 && fields[1] === "6"
                ? /^[A-Za-z ()-]+$/.test(x) : x.trim() && Number.isFinite(Number(x))), "Invalid subsystem report row");
            continue;
        }
        if (name === "suspension-logs") {
            // Case and kind, then the joint label (kind 0) or hardpoint name (kind 1) in column 4 among numbers.
            const label = fields[1] === "0" || fields[1] === "1" ? 3 : -1;
            assert.ok(/^\d+$/.test(fields[0]) && /^[0-5]$/.test(fields[1]) && fields.every((x, i) =>
                i === label ? /^[A-Za-z_ -]+$/.test(x) : x.trim() && Number.isFinite(Number(x))), "Invalid suspension log row");
            continue;
        }
        if (/^models-truck-(hardpoints|placement|queries|violations)$/.test(name)) {
            // The vehicle class, then the point name (column 3) or joint label (column 4) among numbers.
            const label = { "models-truck-hardpoints": 2, "models-truck-violations": 3 }[name] ?? 0;
            assert.ok(/^[A-Za-z0-9_]+$/.test(fields[0]) && fields.every((x, i) => i === 0 ||
                (i === label ? /^[A-Za-z_ ]+$/.test(x) : x.trim() && Number.isFinite(Number(x)))), "Invalid truck log row");
            continue;
        }
        if (/^models-truck-wrappers-(choices|defaults)$/.test(name)) {
            // Wrapper, option and class names, "-" for a member that the wrapper lacks, then numbers.
            const words = name.endsWith("choices") ? 13 : 10;
            assert.ok(fields.every((x, i) => i < words ? /^[A-Za-z0-9_|-]+$/.test(x) : x.trim() && Number.isFinite(Number(x))),
                "Invalid truck wrapper row");
            continue;
        }
        const words = /^models-car-wrappers-(choices|defaults|fixed)$/.exec(name);
        if (words) {
            // The wrapper, then option and class names ("-" for a member that the wrapper lacks) or numbers.
            const named = { choices: 14, defaults: 12, fixed: 1 }[words[1]];
            assert.ok(fields.every((x, i) => i < named ? /^[A-Za-z0-9_|.-]+$/.test(x) : x.trim() && Number.isFinite(Number(x))),
                "Invalid car wrapper row");
            continue;
        }
        if (name === "suspension-getters") {
            // Case, C++ getter name, then numbers or "none" for an empty functor or bushing pointer.
            const [index, getter, ...values] = fields;
            assert.ok(/^\d+$/.test(index) && /^(get|Use)[A-Za-z]+$/.test(getter) && values.length &&
                (values.join() === "none" || values.every(x => x.trim() && Number.isFinite(Number(x)))),
                "Invalid suspension getter row");
            continue;
        }
        if (name === "ros-cdr") {
            // A row kind and a case, then a size and hexadecimal bytes, a value read, or an error text.
            assert.ok(/^(write|read|error)$/.test(fields[0]) && /^[a-z-]+$/.test(fields[1]) && fields.length >= 4,
                "Invalid CDR row");
            continue;
        }
        if (name === "ros-message") {
            // A row kind and a case, then descriptions, call lists, hexadecimal bytes, values and texts.
            assert.ok(/^(schema|text|blob|lookup|build|fail|read|got)$/.test(fields[0]) && /^[A-Za-z0-9-]+$/.test(fields[1]) &&
                fields.length >= 3 && fields.length <= 5, "Invalid ROS message row");
            continue;
        }
        if (name === "ros-handlers") {
            const [label, index, size] = fields;
            assert.ok(/^[a-z0-9_]+$/.test(label) && /^\d+$/.test(index) && /^\d+$/.test(size),
                "Invalid chrono_ros handler row");
            continue;
        }
        if (name === "core-casting") {
            const [from, to, kind] = fields;
            const tag = x => /^Ch[A-Za-z0-9_]+(?:<double>)?$/.test(x);
            assert.ok(fields.length === 3 && tag(from) && tag(to) && (kind === "0" || kind === "1"),
                "Invalid class conversion");
            continue;
        }
        if (name === "class-factory") {
            // A row kind, then names, flags, a line of an archive, hexadecimal bytes or a text.
            assert.ok(/^(class|step|refused|cast|upcast|json|binary|ascii|input|read)$/.test(fields[0]) && fields.length >= 3,
                "Invalid class factory row");
            continue;
        }
        if (name === "core-factory") {
            const [tag, version, ...traits] = fields;
            assert.ok(/^Ch[A-Za-z0-9_]+$/.test(tag) && /^\d+$/.test(version) &&
                traits.every(t => t === "0" || t === "1"), "Invalid Chrono class metadata");
            continue;
        }
        if (name === "collision-pair") {
            // Cases 8 and 9 store the infinite float distance of finite points far apart (columns 12 and 24).
            assert.ok(fields.every((x, k) => (x.trim() && Number.isFinite(Number(x))) ||
                (["8", "9"].includes(fields[0]) && [12, 24].includes(k) && /^-?inf$/.test(x))), "Invalid collision pair row");
            continue;
        }
        if (name === "sensor-formulas") {
            // The gamma curve of the physics-based camera has no finite value for a dark pixel.
            assert.ok(fields.every(x => (x.trim() && Number.isFinite(Number(x))) || (fields[0] === "8" && x === "inf")),
                "Invalid sensor filter row");
            continue;
        }
        if (name === "phys-camera") {
            // The gamma curve of the physics-based camera has no finite value for a dark pixel.
            assert.ok(fields.every(x => (x.trim() && Number.isFinite(Number(x))) || (fields[0] === "2" && x === "-nan")),
                "Invalid physics-based camera row");
            continue;
        }
        if (name === "sensor-dynamics") {
            // The compiled magnetometer divides by zero at the magnetic pole (sensor 8).
            assert.ok(fields.every(x => (x.trim() && Number.isFinite(Number(x))) ||
                (fields[0] === "1" && fields[3] === "8" && x === "-nan")), "Invalid dynamic sensor row");
            continue;
        }
        if (name === "sensor-save") {
            // Case, file name, size and the bytes of the file in hexadecimal.
            const [id, file, size, bytes] = fields;
            assert.ok(fields.length === 4 && /^\d$/.test(id) && /^[a-z_0-9]+\.(?:png|bin|csv)$/.test(file) &&
                /^(?:[0-9a-f]{2})+$/.test(bytes) && bytes.length === 2 * Number(size), "Invalid saved file row");
            continue;
        }
        if (name === "exchange-output-program") {
            // ChOutputASCII item states: a kind, its text fields, then finite numbers.
            const texts = { assembly: 0, write: 0, channel: 2, couple: 4, node: 2 }[fields[0]] ?? 2;
            assert.ok(/^(assembly|write|channel|body|shaft|joint|couple|bushing|tsda|rsda|lin_motor|rot_motor|mesh|node)$/.test(fields[0]) &&
                fields.slice(texts + 1).every(x => x.trim() && Number.isFinite(Number(x))), "Invalid output program row");
            continue;
        }
        if (name === "precice-output" || name === "precice-mbs-yaml" || name === "precice-cable") {
            // Case and code, then numbers, or for codes 50 and 51 one text line in hexadecimal.
            assert.ok(/^\d$/.test(fields[0]) && (/^5[01]$/.test(fields[1]) ? fields.length === 3 && /^(?:[0-9a-f]{2})*$/.test(fields[2])
                : fields.every(x => x.trim() && Number.isFinite(Number(x)))), "Invalid preCICE output row");
            continue;
        }
        if (name === "parser-opensim-standin") {
            // A deck, a row kind and an index, then names, joint types and numbers.
            assert.ok(/^[0-8]$/.test(fields[0]) && /^(body|joint|force|mass)$/.test(fields[1]) && /^\d+$/.test(fields[2]),
                "Invalid OpenSim stand-in row");
            continue;
        }
        if (name === "archive-in") {
            // A row kind and a case, then a document, settings, dump text, an exception or the reader state.
            assert.ok(/^(doc|set|result|state|reject)$/.test(fields[0]) && fields.length >= 3 ||
                fields[0] === "binary" && /^[01]$/.test(fields[1]), "Invalid archive reader row");
            continue;
        }
        if (name === "archive-in-binary") {
            // A row kind and a case, then a stream in hexadecimal, settings, dump text, an exception or the reader state.
            assert.ok(/^(doc|set|result|state|reject|damaged)$/.test(fields[0]) && fields.length >= 3, "Invalid binary archive reader row");
            continue;
        }
        if (name === "archive-heads") {
            // A row kind and a case, then a JSON line, or a stream or text in hexadecimal.
            assert.ok(fields[0] === "json" && /^[01]$/.test(fields[2]) || fields[0] === "binary" && /^[0-9a-f]+$/.test(fields[2]) ||
                fields[0] === "text" && /^[0-9a-f]+$/.test(fields[3]), "Invalid archive head row");
            continue;
        }
        if (/^archive-(laws|graphs|position-laws|rotation-laws)$/.test(name)) {
            // A row kind and a case, then a JSON line, a stream in hexadecimal, an outcome, a refusal or samples.
            const kind = /^(json|binary|write|read|sample|knots|refused)$/.test(fields[0]);
            const samples = fields[0] !== "sample" || (fields.length > 4 && fields.slice(2).every(v => /nan$/.test(v) || Number.isFinite(Number(v))));
            assert.ok(kind && samples && fields.length >= 3, "Invalid function archive row");
            continue;
        }
        if (name === "archive-in-xml") {
            // The base document, then a row kind and a case with a change of it, settings, changed dump
            // lines and their count, an exception or the reader state.
            assert.ok(/^(doc|set|result|lines|state|reject)$/.test(fields[0]) && fields.length >= 3 ||
                fields[0] === "base" && fields.length === 2, "Invalid XML archive reader row");
            continue;
        }
        if (name === "archive-model") {
            // A row kind and a case, a search path or a label, then dump text, names, typeid names or numbers.
            assert.ok(/^(ascii|ascii-reject|ascii-crash|fetch|isobject|reuse|subfetch|pointermap|tags)$/.test(fields[0]) &&
                fields.length >= 3, "Invalid archive model row");
            continue;
        }
        if (name === "fmi2-visual-shapes") {
            // A case and a row kind, then description fields, names, shape classes or numbers.
            assert.ok(/^(archive|archive-integer|visual|visual-real|visual-unversioned|members)$/.test(fields[0]) &&
                /^(item|shape|var|move|value|get|reject|member)$/.test(fields[1]), "Invalid FMI 2 output row");
            continue;
        }
        if (name === "gnuplot-script") {
            // Script line number and its bytes in hexadecimal.
            assert.ok(fields.length === 2 && /^\d+$/.test(fields[0]) && /^(?:[0-9a-f]{2})*$/.test(fields[1]), "Invalid script line row");
            continue;
        }
        if (name === "blender-names") {
            // Scene, kind and a path in hexadecimal; or "3,show,size" and "4,equal".
            assert.ok((fields.length === 3 && /^[01]$/.test(fields[0]) && /^[012]$/.test(fields[1]) && /^(?:[0-9a-f]{2})+$/.test(fields[2])) ||
                (fields[0] === "3" && fields.length === 3 && fields.slice(1).every(x => Number.isFinite(Number(x)))) ||
                (fields[0] === "4" && fields.length === 2 && /^[01]$/.test(fields[1])), "Invalid Blender name row");
            continue;
        }
        if (name === "parser-adams-shapes") {
            // Case, row kind, then numbers; report and console rows end in text, lookups name an item.
            assert.ok(/^\d+$/.test(fields[0]) && /^(shape|lists|getbody|getjoint|report|console)$/.test(fields[1]) &&
                (/^(report|console)$/.test(fields[1]) || (/^get/.test(fields[1]) ? fields.length === 4 && /^-?\d+$/.test(fields[3]) :
                    fields.slice(2).every(x => x.trim() && Number.isFinite(Number(x))))), "Invalid ADAMS shape row");
            continue;
        }
        if (name === "parser-opensim-shapes") {
            // Case, row kind, then numbers; report, console and mesh rows end in text.
            assert.ok(/^\d$/.test(fields[0]) && /^(body|collision|material|sphere|cylinder|mesh|report|console)$/.test(fields[1]) &&
                (/^(report|console)$/.test(fields[1]) || (fields[1] === "mesh" ? /^\d+$/.test(fields[2]) :
                    fields.slice(2).every(x => x.trim() && Number.isFinite(Number(x))))), "Invalid OpenSim shape row");
            continue;
        }
        if (name === "parser-urdf-step") {
            // Row kind, case, then numbers with the names of a body, a link or its two ends.
            const names = { case: [], body: [2], link: [2, 4, 5], step: [3], motor: [] }[fields[0]];
            assert.ok(names?.every(i => /^[a-z]+$/.test(fields[i])) && fields.slice(1).every((x, i) => names.includes(i + 1) ||
                (x.trim() && Number.isFinite(Number(x)))), "Invalid URDF step row");
            continue;
        }
        if (name === "parser-urdf-shapes") {
            // Row kind, case, then printed text, or the name of a link or joint and numbers; a visual ends in file names.
            assert.ok(/^\d$/.test(fields[1]) && ((fields[0] === "text" && /^\d$/.test(fields[2]) && fields.length > 3) || /^(case|aabb)$/.test(fields[0]) ||
                (/^(visual|collision|point|bounds|geometry|gbox|gpoint|query|ends)$/.test(fields[0]) && /^\w+$/.test(fields[2]))) &&
                (/^(text|visual)$/.test(fields[0]) || fields.slice(1).every((x, i) => (i === 1 && !/^(case|aabb)$/.test(fields[0])) ||
                    (x.trim() && Number.isFinite(Number(x))))), "Invalid URDF shape row");
            continue;
        }
        if (name === "parser-urdf") {
            // Case, row kind, then printed text or the names and numbers of a record; a missing name is a dash.
            assert.ok(/^\d$/.test(fields[0]) && (/^(xml|names|tree|bodies|joints|joints1)$/.test(fields[1]) ||
                (/^(material|link|visual|collision|joint)$/.test(fields[1]) && fields.slice(2).every(x => x.trim()) &&
                    fields.slice(-3).some(x => Number.isFinite(Number(x))))), "Invalid URDF model row");
            continue;
        }
        if (name === "gnuplot-run") {
            // Scene, part (file name, arguments, script), line number and its bytes in hexadecimal.
            assert.ok(fields.length === 4 && fields.slice(0, 3).every(x => /^\d+$/.test(x)) && /^(?:[0-9a-f]{2})*$/.test(fields[3]),
                "Invalid gnuplot run row");
            continue;
        }
        if (name === "blender-commands") {
            // File, owner before the custom line (-1 for none), its key and its number.
            const [script, owner, key, value] = fields;
            assert.ok(fields.length === 4 && /^\d$/.test(script) && /^-?\d$/.test(owner) && /^[a-z0-9]+$/.test(key) &&
                value.trim() && Number.isFinite(Number(value)), "Invalid Blender command row");
            continue;
        }
        if (name === "exchange-povray-program" || name === "exchange-povray-names-program") {
            // ChPovRay scene rows: a keyword; geometry, camera and contact rows are all numbers.
            assert.ok(/^(set|items|item|material|shape|vertex|normal|color|uv|face|nface|uvface|camera|commands|contact|script|data|get|end)$/.test(fields[0]) &&
                (!/^(vertex|normal|color|uv|face|nface|uvface|camera|contact)$/.test(fields[0]) ||
                    fields.slice(1).every(x => x.trim() && Number.isFinite(Number(x)))), "Invalid PovRay program row");
            continue;
        }
        if (name === "powertrain-queries") {
            // Record 0 names the engine and transmission templates (GetTemplateName) in fields 2 and 3.
            assert.ok(fields.every((x, i) => (fields[0] === "0" && (i === 2 || i === 3) ? /^[A-Za-z]+$/.test(x) :
                x.trim() && Number.isFinite(Number(x)))), "Invalid powertrain query row");
            continue;
        }
        if (name === "vehicle-record" || name === "tracked-record") {
            // Case, table, key and a value: a number, a quoted string, a flag, null, an empty list or a checkpoint line.
            assert.ok(/^\d$/.test(fields[0]) && /^[a-z]+$/.test(fields[1]) && fields[2] &&
                (/^(true|false|null|\[\]|\{\}|"[^"]*"|COMPONENT)$/.test(fields[3]) ||
                    fields[3].trim().split(/\s+/).every(x => x && Number.isFinite(Number(x)))), "Invalid vehicle record row");
            continue;
        }
        if (name === "sensor-names") {
            // Enum kind, ordinal and the text of the ChSensorUtils function.
            assert.ok(fields.length === 3 && fields.slice(0, 2).every(x => /^[0-9]+$/.test(x)) && /^[A-Za-z_ ]+$/.test(fields[2]),
                "Invalid enum name row");
            continue;
        }
        if (name === "models-generic-suspension" || name === "models-feda-suspension") {
            // Variant, row kind and, for a getter, its C++ name; a force of the closed air spring is NaN.
            const [variant, kind, ...values] = fields;
            if (kind === "G") assert.ok(/^get[A-Za-z]+$/.test(values.shift()), "Invalid getter row");
            assert.ok(/^[0-9]+$/.test(variant) && /^[TBCLDG]$/.test(kind) && values.length > 0 &&
                values.every(x => x.trim() && (Number.isFinite(Number(x)) || (kind === "G" && x === "-nan"))), "Invalid suspension row");
            continue;
        }
        if (name === "models-two-axle") {
            // Variant and row kind; rows of classes, hardpoints, joints, elements, tires and powertrains hold names.
            const [variant, kind, ...values] = fields;
            assert.ok(/^[0-9]+$/.test(variant) && /^[OKQCBDWSFVHTPR]$/.test(kind) && values.length > 0 && values.every(x => x.trim() &&
                (Number.isFinite(Number(x)) || (/[KVHFTPR]/.test(kind) && /^[A-Za-z][\w ().,/-]*$/.test(x) && !/^(nan|inf)$/i.test(x)))),
                "Invalid two-axle vehicle row");
            continue;
        }
        if (name === "models-tire-plots") {
            // Tire index, then the path of the file or a line of it.
            assert.ok(/^[0-9]$/.test(fields[0]) && !fields.some(x => /nan|inf/.test(x)), "Invalid plot row");
            continue;
        }
        if (name === "models-tracked-visual") {
            // Ten numbers of a body shape, then the name of a mesh shape (empty for other shapes).
            assert.ok(fields.length === 11 && fields.slice(0, 10).every(x => x.trim() && Number.isFinite(Number(x))) &&
                /^[A-Za-z0-9_]*$/.test(fields[10]), "Invalid tracked visual row");
            continue;
        }
        if (name === "track-outputs") {
            // A row kind; kinds 6, 7, 8, 10 and 11 hold lines of text, the others numbers.
            const [kind, ...values] = fields;
            assert.ok(/^(6|7|8|10|11)$/.test(kind) ? values.length > 0 : /^\d$/.test(kind) &&
                values.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid track output row");
            continue;
        }
        if (name === "robot-shapes") {
            // Robot and case, body and layer; a shape row then has its kind, 14 numbers and the mesh file (empty for other shapes); layer 3 holds the part name.
            const [robot, body, layer, ...rest] = fields;
            if (layer === "3") {
                assert.ok(/^[a-z0-9-]+$/.test(robot) && /^\d+$/.test(body) && rest.length === 1 && /^[A-Za-z_ ]+$/.test(rest[0]), "Invalid robot part row");
                continue;
            }
            const numbers = layer === "2" ? rest : rest.slice(1, -1);
            assert.ok(/^[a-z0-9-]+$/.test(robot) && /^\d+$/.test(body) && /^[012]$/.test(layer) &&
                numbers.length === (layer === "2" ? 3 : 14) && numbers.every(x => x.trim() && Number.isFinite(Number(x))) &&
                (layer === "2" || (/^[a-z]+$/.test(rest[0]) && /^[A-Za-z0-9_./-]*$/.test(rest.at(-1)))), "Invalid robot shape row");
            continue;
        }
        if (name === "sensor-image-ops") {
            // Images with values that are not finite.
            assert.ok(fields.every(x => x.trim() && (/^-?(nan|inf)$/.test(x) || Number.isFinite(Number(x)))), "Invalid image row");
            continue;
        }
        if (name === "sensor-settings") {
            // Class, case, step and state, the class:name of each filter, then the values of the getters.
            const list = fields[8];
            assert.ok(fields.filter((_, i) => i !== 8).every(x => x.trim() && Number.isFinite(Number(x))) &&
                (list === "" || list.split(";").every(f => /^[A-Za-z0-9]+:[A-Za-z0-9() ]*$/.test(f))), "Invalid sensor state row");
            continue;
        }
        if (name === "sensor-defaults") {
            // Filter code and default name; the image operations of the CUDA build have no name.
            assert.ok(/^\d+$/.test(fields[0]) && /^[A-Za-z0-9 ]*$/.test(fields[1]), "Invalid default name row");
            continue;
        }
        if (name === "sensor-save-paths") {
            // Filter, path, changed path or "-", then the three files.
            assert.ok(/^[01]$/.test(fields[0]) && fields.slice(1, 3).every(x => /^[a-z_/-]*$/.test(x)) &&
                fields.slice(3).every(x => /^([a-z_]+\/)*[a-z_]*frame_[012]\.(png|csv)$/.test(x)), "Invalid save path row");
            continue;
        }
        if (name === "utils-validation-state") {
            // A row kind; file, path, norm and header rows hold text, the others numbers.
            const [kind, ...values] = fields;
            assert.ok(["file", "path", "norm", "header"].includes(kind) || (["empty", "size", "data"].includes(kind) &&
                values.every(x => x.trim() && Number.isFinite(Number(x)))), "Invalid validation state row");
            continue;
        }
        if (name === "models-man-hardpoints" || name === "models-man-debug-log") {
            // The printed names among the numbers: the point, or the axle title, side and spring-damper.
            const [from, to] = name.endsWith("log") ? [2, 5] : [3, 4];
            assert.ok(fields.every((x, i) => i >= from && i < to ? /^[A-Za-z_]+$/.test(x)
                : x.trim() && Number.isFinite(Number(x))), `Invalid data in ${name}`);
            continue;
        }
        if (name === "models-cars3-vehicles") {
            // Rows of kind 3 and 4 name a hardpoint and a joint in their fourth field.
            const text = ["3", "4"].includes(fields[1]) ? 3 : -1;
            assert.ok(fields.every((x, i) => i === text ? /^[A-Za-z_ -]+$/.test(x) : x.trim() && Number.isFinite(Number(x))),
                "Invalid vehicle row");
            continue;
        }
        if (name === "sensor-graph") {
            // Class, filter, input and result; an update filter error (-4) carries its C++ text, \n for a line break.
            const [c, k, input, result, ...text] = fields;
            assert.ok([c, k, input, result].every(x => x.trim() && Number.isFinite(Number(x))) &&
                (result === "-4" ? text.length === 1 && /^[A-Za-z ]+(\\n)?$/.test(text[0]) : text.length === 0),
                "Invalid filter graph row");
            continue;
        }
        if (name.startsWith("optix-") || name === "sensor-scene") {
            const [kind, ...numbers] = fields;
            assert.ok(/^[a-z]$/.test(kind) && numbers.length > 0 &&
                numbers.every(x => x.trim() && Number.isFinite(Number(x))), "Invalid ray tracing record");
            continue;
        }
        assert.ok(fields.every(x => x.trim() && Number.isFinite(Number(x))), `Invalid data in ${name}`);
    }
    assert.equal([...widths].sort((a, b) => a - b).join("/"), columns, `Column counts for ${name}`);
    // Multiple traces can share one C++ generator and replay pair.
    const [, generator] = /\[Generator\]\(\.\.\/src\/tests\/rust\/([a-z0-9-]+)\.sh\)/.exec(line) ?? [];
    if (line.includes("[Generator]")) assert.ok(generator, `Invalid generator link for ${name}`);
    if (full) assert.ok(existsSync(file(`src/tests/rust/${generator ?? name}.sh`)), `Missing generator for ${name}`);
    // A Rust integration test can cover multiple smaller Wasm scripts.
    const [, native] = /\[Rust\]\((tests\/[a-z0-9_]+\.rs)\)/.exec(line) ?? [];
    const [, wasm] = /\[Wasm\]\((tests\/[a-z0-9_]+\.mjs)\)/.exec(line) ?? [];
    for (const [target, test] of [["Rust", native], ["Wasm", wasm]]) {
        assert.ok(test, `Missing ${target} replay for ${name}`);
        assert.ok(read(`rust/${test}`).includes(`${name}.csv`),
            `Missing CSV reference in ${test} for ${name}`);
    }
}
assert.ok(fixtures.size > 0);
if (full) {
    // A table without a reference row must name its generator in the map, so that a fresh run can check it.
    const mapped = new Set(read("src/tests/rust/regen-map.tsv").split(/\r?\n/).map(line => line.split("\t")[0]));
    for (const table of readdirSync(file("rust/tests")).filter(name => name.endsWith(".csv"))) {
        assert.ok(fixtures.has(table.slice(0, -4)) || mapped.has(table),
            `Add a reference row or a regen-map line for ${table}`);
    }
}

// Every core and robot replay has a source mapping in the developer guide. Check the
// user-facing entry point as well as the Rust source in standalone archives.
const api = read("rust/web/chrono.mjs");
const library = read("rust/src/lib.rs");
const sources = section("### Core source map", "### Component checkpoint exchange");
const maps = new Map();
function checkMap(prefix, directory, sources) {
    const mapped = new Set();
    const cppFiles = new Set();
    let samples = 0;
    for (const line of sources.split("\n").filter(line => line.startsWith("| ["))) {
        const [, cpp, rust, entry, ref] = line.split("|").map(value => value.trim());
        const mappedSources = [];
        for (const link of cpp.split(" · ")) {
            const path = /\(\.\.\/(src\/(?:chrono|chrono_models\/robot(?:\/industrial)?)\/[\w/]+\.(?:cpp|h))\)/.exec(link)?.[1];
            assert.ok(path?.startsWith(directory) && (!full || existsSync(file(path))), `Invalid C++ source in ${line}`);
            cppFiles.add(path);
            mappedSources.push(path);
        }
        const module = /\[([a-z_][a-z0-9_]*)\]\(src\/\1\.rs\)/.exec(rust)?.[1];
        const name = /\[((?:core|robot)-[a-z0-9-]+)\]\(tests\/\1\.csv\)/.exec(ref)?.[1];
        assert.ok(module && existsSync(file(`rust/src/${module}.rs`)) && library.includes(`pub mod ${module};`),
            `Invalid public Rust module in ${line}`);
        for (const name of entry.split(" · ")) {
            const fn = /^`(\w+)`$/.exec(name)?.[1];
            assert.ok(fn && api.includes(`export async function ${fn}(`), `Missing JavaScript function in ${line}`);
        }
        assert.ok(fixtures.has(name) && !mapped.has(name), `Missing or duplicate replay in ${line}`);
        samples += read(`rust/tests/${name}.csv`).trimEnd().split("\n").length;
        mapped.add(name);
        for (const path of mappedSources) {
            if (!maps.has(path)) maps.set(path, []);
            maps.get(path).push({ name, rust: `rust/src/${module}.rs` });
        }
    }
    assert.deepEqual(mapped, new Set([...fixtures].filter(name => name.startsWith(prefix + "-"))));
    assert.ok(report.includes(`[${prefix} reference tables](#reference-replays) contain ${samples} samples`),
        `Update the ${prefix} sample count to ${samples}`);
    return { cppFiles, samples };
}

const { cppFiles, samples } = checkMap("core", "src/chrono/", sources);
const robots = checkMap("robot", "src/chrono_models/robot/",
    section("## Industrial robot comparisons", "## Mesh-pair reference check"));

// A mapped source has a paired regression for at least one operation.
// Require a new comparison when a C++ function implementation is added.
const functionDir = "src/chrono/functions";
const functionFiles = [...cppFiles].filter(path => path.startsWith(functionDir + "/") && path.endsWith(".cpp"));
if (full) {
    const implementations = readdirSync(file(functionDir)).filter(f => f.endsWith(".cpp"));
    for (const f of implementations) {
        assert.ok(cppFiles.has(`${functionDir}/${f}`), `Add a paired regression and mapping for ${f}`);
    }
}
assert.ok(sources.includes(`All ${functionFiles.length} implementation files`),
    "Update the mapped function count in PARITY.md");
const summary = [
    "<!-- inventory:start -->",
    "| Priority | Partial | Missing | Complete |",
    "| --- | ---: | ---: | ---: |",
    ...totals.map(t => `| ${t.priority} | ${t.partial} | ${t.missing} | ${t.complete} |`),
    "",
    `The inventory has ${inventory.size} rows, including ${external} external dependency group${external === 1 ? "" : "s"} outside these totals.`,
    "",
].join("\n");
const current = section("<!-- inventory:start -->", "<!-- inventory:end -->");
// rust/PARITY.md is written once, with the audit totals below.
let parityText = report.replace(current, summary);
if (process.argv[2] !== "--write") {
    assert.equal(current, summary, "Refresh the inventory with node rust/check-parity.mjs --write");
}
// Headers of src/ by file name, without hidden folders such as test stubs.
const headerPaths = new Map();
if (full) {
    const walk = dir => {
        for (const entry of readdirSync(file(dir), { withFileTypes: true })) {
            if (entry.name.startsWith(".")) continue;
            const path = `${dir}/${entry.name}`;
            if (entry.isDirectory()) walk(path);
            else if (/\.(?:h|hh|hpp|hxx|cuh?)$/.test(entry.name)) {
                headerPaths.set(entry.name, [...(headerPaths.get(entry.name) ?? []), path]);
            }
        }
    };
    walk("src");
}
// The audit of a header is rust/audits/<name>.tsv. When another header of src/ has the same
// name, it is rust/audits/<folder>.<name>.tsv, with a folder of this path that no other header
// of that name has. A missing or ambiguous audit is an error.
function auditFile(path) {
    const parts = path.split("/");
    const name = parts.at(-1);
    const others = (headerPaths.get(name) ?? []).filter(p => p !== path).map(p => p.split("/").slice(0, -1));
    const folders = parts.slice(1, -1).filter(f => !others.some(o => o.includes(f)));
    // Without src/ the other headers are unknown: accept the one audit present.
    const candidates = !full ? [`${name}.tsv`, ...folders.map(f => `${f}.${name}.tsv`)]
        : others.length ? folders.map(f => `${f}.${name}.tsv`) : [`${name}.tsv`];
    const found = [...new Set(candidates)].filter(f => existsSync(file(`rust/audits/${f}`)));
    assert.ok(found.length === 1, `${found.length ? "Ambiguous" : "Missing"} audit for ${path}: ` +
        `expected one of ${candidates.join(", ") || "(no distinguishing folder)"}`);
    return `rust/audits/${found[0]}`;
}
const audits = new Map();
const declarations = [];
for (const path of [
    "src/chrono_models/vehicle/jeep/Cherokee.h",
    "src/chrono_models/vehicle/jeep/Cherokee_AutomaticTransmissionStafts.h",
    "src/chrono_models/vehicle/jeep/Cherokee_EngineShafts.h",
    "src/chrono_models/vehicle/jeep/Cherokee_SolidAxleFront.h",
    "src/chrono_models/vehicle/jeep/Cherokee_SolidAxleRear.h",
    "src/chrono_models/vehicle/jeep/Cherokee_Vehicle.h",
    "src/chrono_models/vehicle/gator/Gator.h",
    "src/chrono_models/vehicle/gator/Gator_RigidSuspension.h",
    "src/chrono_models/vehicle/gator/Gator_SimpleDriveline.h",
    "src/chrono_models/vehicle/gator/Gator_SingleWishbone.h",
    "src/chrono_models/vehicle/gator/Gator_Vehicle.h",
    "src/chrono_models/vehicle/feda/FEDA.h",
    "src/chrono_models/vehicle/feda/FEDA_AntirollBarRSD.h",
    "src/chrono_models/vehicle/feda/FEDA_DoubleWishbone.h",
    "src/chrono_models/vehicle/feda/FEDA_Pac02Tire.h",
    "src/chrono_models/vehicle/feda/FEDA_Vehicle.h",
    "src/chrono_models/vehicle/bmw/BMW_E90.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_AntiRollBarFront.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_AntiRollBarRear.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_MacPhersonStrut.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_Vehicle.h",
    "src/chrono_models/vehicle/sedan/Sedan.h",
    "src/chrono_models/vehicle/sedan/Sedan_AIDriver.h",
    "src/chrono_models/vehicle/sedan/Sedan_BrakeShafts.h",
    "src/chrono_models/vehicle/sedan/Sedan_Vehicle.h",
    "src/chrono_models/vehicle/gclass/G500.h",
    "src/chrono_models/vehicle/gclass/G500_FrontAxle.h",
    "src/chrono_models/vehicle/gclass/G500_RearAxle.h",
    "src/chrono_models/vehicle/gclass/G500_Vehicle.h",
    "src/chrono_models/vehicle/generic/Generic_AntirollBarRSD.h",
    "src/chrono_models/vehicle/generic/Generic_Vehicle.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_EngineShafts.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_ManualTransmissionShafts.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_DoubleWishboneReduced.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_HendricksonPRIMAXX.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_MacPhersonStrut.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_RigidPinnedAxle.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_RigidSuspension.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_SolidAxle.h",
    "src/chrono_models/vehicle/artcar/ARTcar.h",
    "src/chrono_models/vehicle/artcar/ARTcar_DoubleWishbone.h",
    "src/chrono_models/vehicle/artcar/ARTcar_Vehicle.h",
    "src/chrono_irrlicht/ChApiIrr.h",
    "src/chrono_vsg/ChApiVSG.h",
    "src/chrono_irrlicht/ChIrrEffects.h",
    "src/chrono_irrlicht/ChIrrGUI.h",
    "src/chrono_irrlicht/ChIrrMacOS.h",
    "src/chrono_irrlicht/ChIrrMeshTools.h",
    "src/chrono_irrlicht/ChIrrNodeModel.h",
    "src/chrono_irrlicht/ChIrrSkyBoxSceneNode.h",
    "src/chrono_irrlicht/ChIrrTools.h",
    "src/chrono_irrlicht/ChVisualSystemIrrlicht.h",
    "src/chrono_irrlicht/ChModalVisualSystemIrrlicht.h",
    "src/chrono_vsg/ChEventHandlerVSG.h",
    "src/chrono_vsg/ChGuiComponentVSG.h",
    "src/chrono_vsg/ChVisualSystemVSG.h",
    "src/chrono_vsg/impl/BaseEventHandlers.h",
    "src/chrono_vsg/impl/BaseGuiComponents.h",
    "src/chrono_vsg/impl/VSGnodes.h",
    "src/chrono_vsg/impl/VSGvisitors.h",
    "src/chrono_vsg/impl/cubemapShaders.h",
    "src/chrono_vsg/impl/pcShader_frag.h",
    "src/chrono_vsg/impl/pcShader_vert.h",
    "src/chrono_vsg/impl/pcShaders.h",
    "src/chrono_vsg/impl/quadmapShaders.h",
    "src/chrono_vsg/utils/ChDataUtilsVSG.h",
    "src/chrono_vsg/utils/ChInstancedShapesVSG.h",
    "src/chrono_vsg/utils/ChShaderUtilsVSG.h",
    "src/chrono_vehicle/visualization/ChScmVisualizationVSG.h",
    "src/chrono_vehicle/visualization/ChVehicleVisualSystemIrrlicht.h",
    "src/chrono_vehicle/visualization/ChVehicleVisualSystemVSG.h",
    "src/chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemIrrlicht.h",
    "src/chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemVSG.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigVisualSystemIRR.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigVisualSystemVSG.h",
    "src/chrono_parsers/urdf/ChParserURDFVisualizationVSG.h",
    "src/chrono_parsers/ChParserAdams.h",
    "src/chrono_parsers/urdf/ChParserURDF.h",
    "src/chrono_parsers/ChParserPython.h",
    "src/chrono_parsers/ChSwigutils.h",
    "src/chrono_parsers/yaml/ChParserCfdYAML.h",
    "src/chrono_swig/chrono_csharp/ChChronoCsharp.h",
    "src/chrono/ChCorePCH.h",
    "src/chrono_synchrono/communication/dds/SynDDSCommunicator.h",
    "src/chrono_synchrono/communication/dds/SynDDSListener.h",
    "src/chrono_synchrono/communication/dds/SynDDSPublisher.h",
    "src/chrono_synchrono/communication/dds/SynDDSSubscriber.h",
    "src/chrono_synchrono/communication/dds/SynDDSTopic.h",
    "src/chrono_synchrono/communication/dds/idl/SynDDSMessage.h",
    "src/chrono_synchrono/communication/dds/idl/SynDDSMessagePubSubTypes.h",
    "src/chrono/core/ChQuaternion.h",
    "src/chrono/core/ChVector2.h",
    "src/chrono/core/ChVector3.h",
    "src/chrono/core/ChFrame.h",
    "src/chrono/core/ChFrameMoving.h",
    "src/chrono/solver/ChSolverADMM.h",
    "src/chrono_fsi/sph/physics/SphGeneral.cuh",
    "src/chrono_fsi/sph/physics/SphForceWCSPH.cu",
    "src/chrono_fsi/sph/physics/SphForceISPH.cu",
    "src/chrono_fsi/sph/math/SphExactLinearSolvers.cuh",
    "src/chrono_fsi/sph/physics/SphFluidDynamics.cu",
    "src/chrono_fsi/sph/ChFsiFluidSystemSPH.h",
    "src/chrono_fsi/sph/ChFsiProblemSPH.h",
    "src/chrono_fsi/sph/ChFsiSplashsurfSPH.h",
    "src/chrono_fsi/sph/visualization/ChSphVisualizationVSG.h",
    "src/chrono_fsi/ChApiFsi.h",
    "src/chrono_fsi/ChFsiDefinitions.h",
    "src/chrono_fsi/ChFsiFluidSystem.h",
    "src/chrono_fsi/sph/ChFsiDataTypesSPH.h",
    "src/chrono_fsi/sph/ChFsiDefinitionsSPH.h",
    "src/chrono_fsi/sph/ChFsiParamsSPH.h",
    "src/chrono_fsi/sph/math/SphLinearSolver.h",
    "src/chrono_fsi/sph/math/SphLinearSolverBiCGStab.h",
    "src/chrono_fsi/sph/math/SphLinearSolverGMRES.h",
    "src/chrono_vehicle/terrain/CRMTerrain.h",
    "src/chrono_fsi/ChFsiSystem.h",
    "src/chrono_fsi/ChFsiInterface.h",
    "src/chrono_fsi/sph/ChFsiSystemSPH.h",
    "src/chrono_fsi/sph/ChFsiInterfaceSPH.h",
    "src/chrono_fsi/ChFsiBenchmark.h",
    "src/chrono_fsi/sph/ChFsiPrintUtilsSPH.h",
    "src/chrono_vehicle/terrain/GranularTerrain.h",
    "src/chrono_vehicle/terrain/FEATerrain.h",
    "src/chrono_vehicle/terrain/CRGTerrain.h",
    "src/chrono_vehicle/terrain/SCMGpuTypes.h",
    "src/chrono_vehicle/terrain/SCMGpu.h",
    "src/chrono_vehicle/terrain/SCMRaycastGpuTypes.h",
    "src/chrono_vehicle/terrain/SCMRaycastGpu.h",
    "src/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h",
    "src/chrono_fsi/tdpf/ChFsiInterfaceTDPF.h",
    "src/chrono_fsi/tdpf/ChFsiSystemTDPF.h",
    "src/chrono_fsi/tdpf/ChFsiTdpfTypes.h",
    "src/chrono_fsi/tdpf/visualization/ChTdpfVisualizationVSG.h",
    "src/chrono_fsi/tdpf/impl/ChFsiFluidSystemTDPF_impl.h",
    "src/chrono_fsi/sph/physics/SphCollisionSystem.cu",
    "src/chrono_fsi/sph/physics/SphParticleRelocator.cuh",
    "src/chrono_fsi/sph/utils/SphUtilsLogging.cuh",
    "src/chrono_fsi/sph/utils/SphUtilsPrint.cuh",
    "src/chrono_fsi/sph/physics/SphBceManager.cu",
    "src/chrono_fsi/sph/math/SphCustomMath.cuh",
    "src/chrono_fsi/sph/physics/SphBceManager.cuh",
    "src/chrono_fsi/sph/physics/SphCollisionSystem.cuh",
    "src/chrono_fsi/sph/physics/SphDataManager.cu",
    "src/chrono_fsi/sph/physics/SphDataManager.cuh",
    "src/chrono_fsi/sph/physics/SphFluidDynamics.cuh",
    "src/chrono_fsi/sph/physics/SphForce.cu",
    "src/chrono_fsi/sph/physics/SphForce.cuh",
    "src/chrono_fsi/sph/physics/SphForceISPH.cuh",
    "src/chrono_fsi/sph/physics/SphForceWCSPH.cuh",
    "src/chrono_fsi/sph/physics/SphFsiInterface.cu",
    "src/chrono_fsi/sph/physics/SphFsiInterface.cuh",
    "src/chrono_fsi/sph/physics/SphGeneral.cu",
    "src/chrono_fsi/sph/physics/SphMarkerType.cuh",
    "src/chrono_fsi/sph/physics/SphParticleRelocator.cu",
    "src/chrono_fsi/sph/utils/SphUtilsDevice.cu",
    "src/chrono_fsi/sph/utils/SphUtilsDevice.cuh",
    "src/chrono_fsi/sph/utils/SphUtilsPrint.cu",
    "src/chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh",
    "src/chrono/physics/ChShaftsClutch.h",
    "src/chrono/physics/ChShaftsLoads.h",
    "src/chrono/physics/ChContactForcePhysicalSMC.h",
    "src/chrono/physics/ChBodyEasy.h",
    "src/chrono/physics/ChBodyFrame.h",
    "src/chrono/physics/ChForce.h",
    "src/chrono/physics/ChLoad.h",
    "src/chrono/physics/ChLoadContainer.h",
    "src/chrono/physics/ChLoadHydrodynamics.h",
    "src/chrono/physics/ChLoadable.h",
    "src/chrono/physics/ChLoadsBody.h",
    "src/chrono/physics/ChLoadsNodeXYZ.h",
    "src/chrono/physics/ChNodeBase.h",
    "src/chrono/physics/ChNodeXYZ.h",
    "src/chrono/physics/ChObject.h",
    "src/chrono/physics/ChPhysicsItem.h",
    "src/chrono/physics/ChUpdateFlags.h",
    "src/chrono/physics/ChIndexedNodes.h",
    "src/chrono/physics/ChIndexedParticles.h",
    "src/chrono/physics/ChParticleCloud.h",
    "src/chrono/physics/ChMassProperties.h",
    "src/chrono/gpu/ChGpuPrimitives.h",
    "src/chrono/gpu/ChGpuRuntime.h",
    "src/chrono/physics/ChConveyor.h",
    "src/chrono/physics/ChFeeder.h",
    "src/chrono/physics/ChExternalDynamicsDAE.h",
    "src/chrono/physics/ChExternalDynamicsODE.h",
    "src/chrono/physics/ChHydraulicCircuit.h",
    "src/chrono/physics/ChModalAnalysis.h",
    "src/chrono/physics/ChModalAnalysisDamped.h",
    "src/chrono/physics/ChModalAnalysisUndamped.h",
    "src/chrono/physics/ChShaftsFreewheel.h",
    "src/chrono_models/robot/industrial/IndustrialKinematics.h",
    "src/chrono_models/robot/industrial/IndustrialKinematics6dofSpherical.h",
    "src/chrono_models/robot/industrial/IndustrialKinematicsNdofNumerical.h",
    "src/chrono_models/robot/industrial/IndustrialKinematicsSCARA.h",
    "src/chrono_models/robot/industrial/IndustrialRobot.h",
    "src/chrono_models/robot/industrial/IndustrialRobot6dof.h",
    "src/chrono_models/robot/industrial/IndustrialRobot6dofCAD.h",
    "src/chrono_models/robot/industrial/IndustrialRobotSCARA.h",
    "src/chrono_models/robot/industrial/IndustrialRobotSCARA_CAD.h",
    "src/chrono_models/robot/industrial/TrajectoryInterpolator.h",
    "src/chrono/physics/ChJoint.h",
    "src/chrono/physics/ChLinkBase.h",
    "src/chrono/physics/ChLinkBushing.h",
    "src/chrono/physics/ChLinkLockBrake.h",
    "src/chrono/physics/ChLinkMask.h",
    "src/chrono/physics/ChLinkMotor.h",
    "src/chrono/physics/ChLinkMotorAll.h",
    "src/chrono/physics/ChLinkMotorLinear.h",
    "src/chrono/physics/ChLinkMotorLinearSpeed.h",
    "src/chrono/physics/ChLinkMotorRotation.h",
    "src/chrono/physics/ChLinkMotorRotationAngle.h",
    "src/chrono/physics/ChLinkRevoluteSpherical.h",
    "src/chrono/physics/ChLinkUniversal.h",
    "src/chrono/physics/ChLinksAll.h",
    "src/chrono/physics/ChContact.h",
    "src/chrono/physics/ChContactContainer.h",
    "src/chrono/physics/ChContactContainerNSC.h",
    "src/chrono/physics/ChContactContainerSMC.h",
    "src/chrono/physics/ChContactMaterial.h",
    "src/chrono/physics/ChContactMaterialNSC.h",
    "src/chrono/physics/ChContactMaterialSMC.h",
    "src/chrono/physics/ChContactNSC.h",
    "src/chrono/physics/ChContactNSCrolling.h",
    "src/chrono/physics/ChContactSMC.h",
    "src/chrono/physics/ChContactable.h",
    "src/chrono/fea/ChElementTetraCorot_4.h",
    "src/chrono/fea/multiphysics/ChMaterial.h",
    "src/chrono/fea/multiphysics/ChMaterial3DDensity.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStress.h",
    "src/chrono/fea/multiphysics/ChMaterial3DHyperelastic.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressStVenant.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressOgden.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressViscoLinear.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h",
    "src/chrono/fea/multiphysics/ChMaterial3DStressParallel.h",
    "src/chrono/fea/multiphysics/ChMaterialPoisson.h",
    "src/chrono/fea/multiphysics/ChMaterial3DThermal.h",
    "src/chrono/fea/multiphysics/ChMaterial3DThermalLinear.h",
    "src/chrono/fea/multiphysics/ChMaterial3DThermalNonlinear.h",
    "src/chrono/fea/multiphysics/ChMaterial3DThermalStress.h",
    "src/chrono/fea/ChContinuumPoisson3D.h",
    "src/chrono/fea/ChContinuumThermal.h",
    "src/chrono/fea/ChContinuumElectrostatics.h",
    "src/chrono/fea/multiphysics/ChLoaderHeatFlux.h",
    "src/chrono/fea/multiphysics/ChLoaderHeatConvection.h",
    "src/chrono/fea/multiphysics/ChLoaderHeatRadiation.h",
    "src/chrono/fea/multiphysics/ChLoaderHeatVolumetricSource.h",
    "src/chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h",
    "src/chrono/fea/multiphysics/ChFieldElementTetrahedron4.h",
    "src/chrono/fea/multiphysics/ChFieldElementHexahedron8.h",
    "src/chrono/fea/multiphysics/ChFEModelDeformation.h",
    "src/chrono/fea/multiphysics/ChBuilderVolume.h",
    "src/chrono/fea/ChContinuumMaterial.h",
    "src/chrono/fea/multiphysics/ChDrawer.h",
    "src/chrono/fea/multiphysics/ChFEModel.h",
    "src/chrono/fea/multiphysics/ChFEModelThermal.h",
    "src/chrono/fea/multiphysics/ChFEModelThermoDeformation.h",
    "src/chrono/fea/multiphysics/ChField.h",
    "src/chrono/fea/multiphysics/ChFieldData.h",
    "src/chrono/fea/multiphysics/ChFieldElement.h",
    "src/chrono/fea/multiphysics/ChFieldElementHexahedron8Face.h",
    "src/chrono/fea/multiphysics/ChFieldElementLoadableSurface.h",
    "src/chrono/fea/multiphysics/ChFieldElementLoadableVolume.h",
    "src/chrono/fea/multiphysics/ChLinkFieldNode.h",
    "src/chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h",
    "src/chrono/fea/multiphysics/ChSurfaceOfModel.h",
    "src/chrono/fea/multiphysics/ChVisualDataExtractor.h",
    "src/chrono/core/ChCoordsys.h",
    "src/chrono/physics/ChShaftsGearbox.h",
    "src/chrono/physics/ChShaftsGearboxAngled.h",
    "src/chrono/core/ChQuadrature.h",
    "src/chrono/core/ChRotation.h",
    "src/chrono/core/ChMatrix33.h",
    "src/chrono/core/ChCubicSpline.h",
    "src/chrono/core/ChRandom.h",
    "src/chrono/geometry/ChTriangleMeshConnected.h",
    "src/chrono_cascade/ChCascadeDoc.h",
    "src/chrono_cascade/ChCascadeMeshTools.h",
    "src/chrono_cascade/ChCascadeTriangulate.h",
    "src/chrono_cascade/ChVisualShapeCascade.h",
    "src/chrono_cascade/ChCascadeIrrMeshTools.h",
    "src/chrono_cascade/ChBodyEasyCascade.h",
    "src/chrono_cascade/ChApiCASCADE.h",
    "src/chrono/physics/ChShaft.h",
    "src/chrono/solver/ChSolverBB.h",
    "src/chrono/core/ChBezierCurve.h",
    "src/chrono/core/ChMatrixMBD.h",
    "src/chrono/core/ChTensors.h",
    "src/chrono/physics/ChShaftsGear.h",
    "src/chrono/physics/ChShaftsPlanetary.h",
    "src/chrono/functions/ChFunctionBase.h",
    "src/chrono/core/ChMatrix.h",
    "src/chrono/core/ChMatrixEigenExtensions.h",
    "src/chrono/core/ChSparsityPatternLearner.h",
    "src/chrono/core/ChSparseMatrixEigenExtensions.h",
    "src/chrono/physics/ChShaftsCouple.h",
    "src/chrono/physics/ChShaftsTorsionSpring.h",
    "src/chrono/physics/ChShaftsTorque.h",
    "src/chrono/physics/ChShaftsAppliedTorque.h",
    "src/chrono/solver/ChSolverAPGD.h",
    "src/chrono/functions/ChFunctionSequence.h",
    "src/chrono/core/ChClassFactory.h",
    "src/chrono/physics/ChShaftsMotor.h",
    "src/chrono/physics/ChShaftsMotorLoad.h",
    "src/chrono/physics/ChShaftsMotorPosition.h",
    "src/chrono/physics/ChShaftsMotorSpeed.h",
    "src/chrono/solver/ChSolverPJacobi.h",
    "src/chrono/solver/ChSolverPSOR.h",
    "src/chrono/solver/ChVariables.h",
    "src/chrono/solver/ChVariablesGeneric.h",
    "src/chrono/solver/ChVariablesGenericDiagonalMass.h",
    "src/chrono/core/ChTimer.h",
    "src/chrono/core/ChRealtimeStep.h",
    "src/chrono/physics/ChShaftsTorqueConverter.h",
    "src/chrono/physics/ChShaftsThermalEngine.h",
    "src/chrono/core/ChDataPath.h",
    "src/chrono/functions/ChFunctionDerivative.h",
    "src/chrono/functions/ChFunctionIntegral.h",
    "src/chrono/functions/ChFunction.h",
    "src/chrono/functions/ChFunctionBSpline.h",
    "src/chrono/functions/ChFunctionConst.h",
    "src/chrono/functions/ChFunctionConstAcc.h",
    "src/chrono/functions/ChFunctionConstJerk.h",
    "src/chrono/functions/ChFunctionCycloidal.h",
    "src/chrono/functions/ChFunctionFillet3.h",
    "src/chrono/functions/ChFunctionInterp.h",
    "src/chrono/functions/ChFunctionLambda.h",
    "src/chrono/functions/ChFunctionMirror.h",
    "src/chrono/functions/ChFunctionOperator.h",
    "src/chrono/functions/ChFunctionPoly.h",
    "src/chrono/functions/ChFunctionPoly23.h",
    "src/chrono/functions/ChFunctionPoly345.h",
    "src/chrono/functions/ChFunctionPosition.h",
    "src/chrono/functions/ChFunctionPositionLine.h",
    "src/chrono/functions/ChFunctionPositionSetpoint.h",
    "src/chrono/functions/ChFunctionPositionXYZFunctions.h",
    "src/chrono/functions/ChFunctionRamp.h",
    "src/chrono/functions/ChFunctionRepeat.h",
    "src/chrono/functions/ChFunctionRotation.h",
    "src/chrono/functions/ChFunctionRotationABCFunctions.h",
    "src/chrono/functions/ChFunctionRotationAxis.h",
    "src/chrono/functions/ChFunctionRotationBSpline.h",
    "src/chrono/functions/ChFunctionRotationSQUAD.h",
    "src/chrono/functions/ChFunctionRotationSetpoint.h",
    "src/chrono/functions/ChFunctionSetpoint.h",
    "src/chrono/functions/ChFunctionSine.h",
    "src/chrono/functions/ChFunctionSineStep.h",
    "src/chrono/solver/ChSystemDescriptor.h",
    "src/chrono/solver/ChKRMBlock.h",
    "src/chrono/solver/ChSolverLumped.h",
    "src/chrono/solver/ChSolverLumpedPSOR.h",
    "src/chrono/core/ChAlignedAllocator.h",
    "src/chrono/core/ChApiCE.h",
    "src/chrono/core/ChChrono.h",
    "src/chrono/core/ChPlatform.h",
    "src/chrono/core/ChTemplateExpressions.h",
    "src/chrono/core/ChTypes.h",
    "src/chrono/physics/ChShaftBodyConstraint.h",
    "src/chrono/timestepper/ChTimestepper.h",
    "src/chrono/timestepper/ChTimestepperHHT.h",
    "src/chrono/particlefactory/ChParticleEmitter.h",
    "src/chrono/particlefactory/ChParticleProcessor.h",
    "src/chrono/particlefactory/ChParticleRemover.h",
    "src/chrono/particlefactory/ChParticleEventTrigger.h",
    "src/chrono/particlefactory/ChParticleProcessEvent.h",
    "src/chrono/particlefactory/ChRandomParticleAlignment.h",
    "src/chrono/particlefactory/ChRandomParticlePosition.h",
    "src/chrono/particlefactory/ChRandomParticleVelocity.h",
    "src/chrono/particlefactory/ChRandomShapeCreator.h",
    "src/chrono/timestepper/ChTimestepperImplicit.h",
    "src/chrono_parsers/yaml/ChParserFsiYAML.h",
    "src/chrono_parsers/yaml/ChParserMbsYAML.h",
    "src/chrono_parsers/yaml/ChParserSphYAML.h",
    "src/chrono_parsers/yaml/ChParserTdpfYAML.h",
    "src/chrono_parsers/yaml/ChParserVehicleYAML.h",
    "src/chrono_parsers/yaml/ChParserWheelRigYAML.h",
    "src/chrono_postprocess/ChBlender.h",
    "src/chrono/utils/ChProfiler.h",
    "src/chrono_swig/interface/core/ChSystem.i",
    "src/chrono_mumps/ChMumpsEngine.h",
    "src/chrono_pardisomkl/ChSolverPardisoMKL.h",
    "src/chrono_mumps/ChSolverMumps.h",
    "src/chrono_mumps/ChApiMumps.h",
    "src/chrono_pardisomkl/ChApiPardisoMKL.h",
    "src/chrono/solver/ChModalProblem.h",
    "src/chrono/solver/ChRigidBodyModes.h",
    "src/chrono/solver/ChKrylovSchurEig.h",
    "src/chrono/solver/ChGeneralizedEigenSolver.h",
    "src/chrono/solver/ChGeneralizedEigenSolverSym.h",
    "src/chrono_modal/ChCmsAssembly.h",
    "src/chrono_modal/ChCmsDamping.h",
    "src/chrono_modal/ChApiModal.h",
    "src/chrono_peridynamics/ChApiPeridynamics.h",
    "src/chrono_peridynamics/ChNodePeri.h",
    "src/chrono_peridynamics/ChPeridynamics.h",
    "src/chrono_peridynamics/ChMatterPeridynamics.h",
    "src/chrono_peridynamics/ChMatterPeriBB.h",
    "src/chrono_peridynamics/ChMatterPeriBBimplicit.h",
    "src/chrono_peridynamics/ChMatterPeriLinearElastic.h",
    "src/chrono_peridynamics/ChMatterPeriLiquid.h",
    "src/chrono_peridynamics/ChMatterPeriSprings.h",
    "src/chrono_precice/ChApiPrecice.h",
    "src/chrono_precice/ChPreciceAdapter.h",
    "src/chrono_precice/ChPreciceAdapterMbs.h",
    "src/chrono_precice/ChPreciceAdapterSph.h",
    "src/chrono_precice/ChPreciceAdapterTdpf.h",
    "src/chrono/solver/ChDirectSolverLScomplex.h",
    "src/chrono/solver/ChDirectSolverLS.h",
    "src/chrono/solver/ChIterativeSolverLS.h",
    "src/chrono/solver/ChConstraint.h",
    "src/chrono/solver/ChConstraintContactNormal.h",
    "src/chrono/solver/ChConstraintContactTangential.h",
    "src/chrono/solver/ChConstraintNgeneric.h",
    "src/chrono/solver/ChConstraintRollingNormal.h",
    "src/chrono/solver/ChConstraintRollingTangential.h",
    "src/chrono/solver/ChConstraintThree.h",
    "src/chrono/solver/ChConstraintThreeBBShaft.h",
    "src/chrono/solver/ChConstraintThreeGeneric.h",
    "src/chrono/solver/ChConstraintTuple.h",
    "src/chrono/solver/ChConstraintTwo.h",
    "src/chrono/solver/ChConstraintTwoBodies.h",
    "src/chrono/solver/ChConstraintTwoGeneric.h",
    "src/chrono/solver/ChConstraintTwoGenericBoxed.h",
    "src/chrono/solver/ChConstraintTwoTuples.h",
    "src/chrono/solver/ChGeneralizedEigenSolverBase.h",
    "src/chrono/solver/ChIterativeSolver.h",
    "src/chrono/solver/ChNlsolver.h",
    "src/chrono/solver/ChSolver.h",
    "src/chrono/solver/ChSolverLS.h",
    "src/chrono/solver/ChSolverVI.h",
    "src/chrono/solver/ChVariablesBody.h",
    "src/chrono/solver/ChVariablesBodyOwnMass.h",
    "src/chrono/solver/ChVariablesBodySharedMass.h",
    "src/chrono/solver/ChVariablesNode.h",
    "src/chrono/solver/ChVariablesShaft.h",
    "src/chrono/solver/ChModeSearch.h",
    "src/chrono_vehicle/wheeled_vehicle/ChSpindle.h",
    "src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle/FMU_WheeledVehicle.h",
    "src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle_ptrain/FMU_WheeledVehiclePtrain.h",
    "src/chrono_vehicle/fmi/cosim/fmu2_path_follower_driver/FMU_PathFollowerDriver.h",
    "src/chrono_vehicle/fmi/cosim/fmu2_powertrain/FMU_Powertrain.h",
    "src/chrono_vehicle/fmi/cosim/fmu2_force_element_tire/FMU_ForceElementTire.h",
    "src/chrono_fmi/fmi3/ChFmuForgeExport.h",
    "src/chrono_fmi/fmi3/ChFmuForgeImport.h",
    "src/chrono_fmi/fmi2/ChFmuForgeExport.h",
    "src/chrono_fmi/fmi2/ChFmuForgeImport.h",
    "src/chrono_vehicle/fmi/modex/fmu2_path_follower_driver/FMU_PathFollowerDriver.h",
    "src/chrono_fmi/ChApiFMI.h",
    "src/chrono_fmi/ChExternalFmu.h",
    "src/chrono/utils/ChOpenMP.h",
    "src/chrono/timestepper/ChTimestepperExplicit.h",
    "src/chrono/fea/ChElementBeamEuler.h",
    "src/chrono/timestepper/ChIntegrable.h",
    "src/chrono/fea/ChBeamSectionEuler.h",
    "src/chrono/fea/ChLoadsBeam.h",
    "src/chrono/timestepper/ChAssemblyAnalysis.h",
    "src/chrono/fea/ChBuilderBeam.h",
    "src/chrono/physics/ChLoader.h",
    "src/chrono/physics/ChLoaderU.h",
    "src/chrono/physics/ChLoaderUV.h",
    "src/chrono/physics/ChLoaderUVW.h",
    "src/chrono/fea/ChLoaderGravity.h",
    "src/chrono/fea/ChLoaderPressure.h",
    "src/chrono/fea/ChLinkNodeNode.h",
    "src/chrono/fea/ChLinkNodeFrame.h",
    "src/chrono/fea/ChLinkNodeFace.h",
    "src/chrono/fea/ChLinkNodeSlopeFrame.h",
    "src/chrono/fea/ChLoadsNodeXYZRot.h",
    "src/chrono/fea/ChRotUtils.h",
    "src/chrono/fea/ChUtilsFEA.h",
    "src/chrono/fea/ChFfrfRotation.h",
    "src/chrono/fea/ChFfrfTolerances.h",
    "src/chrono/fea/ChMaterialFEA.h",
    "src/chrono/fea/ChElementANCF.h",
    "src/chrono/fea/ChElementTetrahedron.h",
    "src/chrono/fea/ChElementCorotational.h",
    "src/chrono/fea/ChElementBeam.h",
    "src/chrono/fea/ChElementShell.h",
    "src/chrono/fea/ChNodeFEAbase.h",
    "src/chrono/fea/ChElementBase.h",
    "src/chrono/fea/ChElementGeneric.h",
    "src/chrono/fea/ChNodeFEAxyz.h",
    "src/chrono/fea/ChNodeFEAxyzrot.h",
    "src/chrono/fea/ChNodeFEAxyzP.h",
    "src/chrono/fea/ChNodeFEAxyzD.h",
    "src/chrono/fea/ChNodeFEAxyzDD.h",
    "src/chrono/fea/ChNodeFEAxyzDDD.h",
    "src/chrono/fea/ChNodeFEAcurv.h",
    "src/chrono/fea/ChTetrahedronFace.h",
    "src/chrono/fea/ChMeshSurface.h",
    "src/chrono/fea/ChMeshExporter.h",
    "src/chrono/fea/ChMeshFileLoader.h",
    "src/chrono/fea/ChFfrfHistoryWriter.h",
    "src/chrono/fea/ChFfrfNastranLoader.h",
    "src/chrono/fea/ChBeamSection.h",
    "src/chrono/fea/ChBeamSectionShape.h",
    "src/chrono/fea/ChMesh.h",
    "src/chrono/fea/ChMaterialShellKirchhoff.h",
    "src/chrono/fea/ChElementShellBST.h",
    "src/chrono/fea/ChContactSurfaceMesh.h",
    "src/chrono/fea/ChContactSurfaceNodeCloud.h",
    "src/chrono/fea/ChContactSurfaceSegmentSet.h",
    "src/chrono/fea/ChFfrfBody.h",
    "src/chrono/fea/ChFfrfReduction.h",
    "src/chrono/fea/ChFfrfSurface.h",
    "src/chrono/fea/ChLinkBeamIGAFrame.h",
    "src/chrono/fea/ChLoadContactSurfaceMesh.h",
    "src/chrono/fea/ChContactSurface.h",
    "src/chrono/physics/ChSystem.h",
    "src/chrono/geometry/ChDelaunay2D.h",
    "src/chrono/physics/ChLinkMate.h",
    "src/chrono/physics/ChBody.h",
    "src/chrono/geometry/ChTriangle.h",
    "src/chrono/physics/ChLink.h",
    "src/chrono/physics/ChHydraulicActuator.h",
    "src/chrono/physics/ChLinkRSDA.h",
    "src/chrono/timestepper/ChStaticAnalysis.h",
    "src/chrono/collision/ChCollisionShapeConvexHull.h",
    "src/chrono/physics/ChLinkMotorRotationSpeed.h",
    "src/chrono/physics/ChLinkLockGear.h",
    "src/chrono/physics/ChLinkMotorRotationTorque.h",
    "src/chrono/fea/ChBeamSectionCosserat.h",
    "src/chrono/physics/ChLinkTSDA.h",
    "src/chrono/collision/bullet/ChCollisionUtilsBullet.h",
    "src/chrono/collision/ChCollisionSystem.h",
    "src/chrono/collision/multicore/ChNarrowphase.h",
    "src/chrono/collision/bullet/ChCollisionSystemBullet.h",
    "src/chrono/collision/multicore/ChCollisionData.h",
    "src/chrono/collision/multicore/ChCollisionModelMulticore.h",
    "src/chrono/collision/multicore/ChCollisionSystemMulticore.h",
    "src/chrono/collision/multicore/ChCollisionUtils.h",
    "src/chrono/collision/multicore/ChRayTest.h",
    "src/chrono_multicore/collision/ChCollisionSystemChronoMulticore.h",
    "src/chrono_multicore/collision/ChContactContainerMulticore.h",
    "src/chrono_multicore/collision/ChContactContainerMulticoreNSC.h",
    "src/chrono_multicore/collision/ChContactContainerMulticoreSMC.h",
    "src/chrono_multicore/solver/ChIterativeSolverMulticore.h",
    "src/chrono_multicore/solver/ChSolverMulticore.h",
    "src/chrono_multicore/ChSettings.h",
    "src/chrono_multicore/ChMeasures.h",
    "src/chrono_multicore/ChApiMulticore.h",
    "src/chrono_multicore/ChDataManager.h",
    "src/chrono_multicore/ChMulticoreDefines.h",
    "src/chrono_multicore/ChTimerMulticore.h",
    "src/chrono_multicore/visualization/ChMulticoreVisualizationVSG.h",
    "src/chrono_multicore/physics/ChFluidKernels.h",
    "src/chrono_multicore/physics/Ch3DOFContainer.h",
    "src/chrono_multicore/constraints/ChConstraintBilateral.h",
    "src/chrono_multicore/constraints/ChConstraintRigidRigid.h",
    "src/chrono_multicore/constraints/ChConstraintUtils.h",
    "src/chrono_multicore/physics/ChSystemMulticore.h",
    "src/chrono/collision/ChCollisionInfo.h",
    "src/chrono/collision/ChCollisionModel.h",
    "src/chrono/collision/ChCollisionPair.h",
    "src/chrono/collision/ChCollisionShape.h",
    "src/chrono/collision/ChCollisionShapeArc2D.h",
    "src/chrono/collision/ChCollisionShapeBarrel.h",
    "src/chrono/collision/ChCollisionShapeBox.h",
    "src/chrono/collision/ChCollisionShapeCapsule.h",
    "src/chrono/collision/ChCollisionShapeCone.h",
    "src/chrono/collision/ChCollisionShapeConnectedTriangle.h",
    "src/chrono/collision/ChCollisionShapeCylinder.h",
    "src/chrono/collision/ChCollisionShapeEllipsoid.h",
    "src/chrono/collision/ChCollisionShapePath2D.h",
    "src/chrono/collision/ChCollisionShapePoint.h",
    "src/chrono/collision/ChCollisionShapeRoundedBox.h",
    "src/chrono/collision/ChCollisionShapeRoundedCylinder.h",
    "src/chrono/collision/ChCollisionShapeSegment.h",
    "src/chrono/collision/ChCollisionShapeSegment2D.h",
    "src/chrono/collision/ChCollisionShapeSphere.h",
    "src/chrono/collision/ChCollisionShapeTriangle.h",
    "src/chrono/collision/ChCollisionShapeTriangleMesh.h",
    "src/chrono/collision/ChCollisionShapes.h",
    "src/chrono/collision/ChConvexDecomposition.h",
    "src/chrono/collision/multicore/ChConvexShape.h",
    "src/chrono/collision/multicore/ChBroadphase.h",
    "src/chrono/assets/ChCamera.h",
    "src/chrono/assets/ChColor.h",
    "src/chrono/assets/ChColormap.h",
    "src/chrono/assets/ChTexture.h",
    "src/chrono/assets/ChVisualBSDFType.h",
    "src/chrono/assets/ChVisualMaterial.h",
    "src/chrono/assets/ChVisualModel.h",
    "src/chrono/assets/ChVisualShape.h",
    "src/chrono/assets/ChVisualShapeBarrel.h",
    "src/chrono/assets/ChVisualShapeBox.h",
    "src/chrono/assets/ChVisualShapeCapsule.h",
    "src/chrono/assets/ChVisualShapeCone.h",
    "src/chrono/assets/ChVisualShapeCylinder.h",
    "src/chrono/assets/ChVisualShapeEllipsoid.h",
    "src/chrono/assets/ChVisualShapeModelFile.h",
    "src/chrono/assets/ChVisualShapePointPoint.h",
    "src/chrono/assets/ChVisualShapeRoundedBox.h",
    "src/chrono/assets/ChVisualShapeRoundedCylinder.h",
    "src/chrono/assets/ChVisualShapeSphere.h",
    "src/chrono/assets/ChVisualShapes.h",
    "src/chrono/assets/ChVisualSystem.h",
    "src/chrono/timestepper/ChState.h",
    "src/chrono/physics/ChSystemSMC.h",
    "src/chrono_dem/physics/ChSystemDem_impl.h",
    "src/chrono_dem/gpu/ChDemSMC.cuh",
    "src/chrono_dem/gpu/ChDemHelpers.cuh",
    "src/chrono_dem/utils/ChDemJsonParser.h",
    "src/chrono/physics/ChProximityContainer.h",
    "src/chrono/physics/ChBodyAuxRef.h",
    "src/chrono/fea/ChElementBeamIGA.h",
    "src/chrono/geometry/ChTriangleMeshSoup.h",
    "src/chrono/geometry/ChRoundedBox.h",
    "src/chrono/geometry/ChRoundedCylinder.h",
    "src/chrono/physics/ChMarker.h",
    "src/chrono/geometry/ChCone.h",
    "src/chrono/geometry/ChEllipsoid.h",
    "src/chrono/physics/ChLinkRevolute.h",
    "src/chrono/physics/ChLinkMarkers.h",
    "src/chrono/physics/ChLinkDistance.h",
    "src/chrono/geometry/ChLinePoly.h",
    "src/chrono/assets/ChVisualShapeSurface.h",
    "src/chrono/physics/ChLinkLock.h",
    "src/chrono/geometry/ChSurface.h",
    "src/chrono/geometry/ChSurfaceNurbs.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackAssembly.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeSinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketSinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/suspension/ChRotationalDamperSuspension.h",
    "src/chrono_vehicle/tracked_vehicle/suspension/ChTranslationalDamperSuspension.h",
    "src/chrono_vehicle/tracked_vehicle/suspension/RotationalDamperSuspension.h",
    "src/chrono_vehicle/tracked_vehicle/suspension/TranslationalDamperSuspension.h",
    "src/chrono_vehicle/tracked_vehicle/idler/ChDistanceIdler.h",
    "src/chrono_vehicle/tracked_vehicle/idler/ChTranslationalIdler.h",
    "src/chrono_vehicle/tracked_vehicle/idler/DistanceIdler.h",
    "src/chrono_vehicle/tracked_vehicle/idler/TranslationalIdler.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeSinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/SprocketSinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/SprocketDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblySinglePin.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/SprocketBand.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeSegmented.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblyBand.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblyBandBushing.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblyBandANCF.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDriver.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigInteractiveDriver.h",
    "src/chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h",
    "src/chrono_vehicle/tracked_vehicle/driveline/SimpleTrackDriveline.h",
    "src/chrono_vehicle/tracked_vehicle/driveline/TrackDrivelineBDS.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackContactManager.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackedVehicleVisualSystemIrrlicht.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackedVehicleVisualSystemVSG.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigVisualSystemIRR.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigVisualSystemVSG.h",
    "src/chrono_vehicle/tracked_vehicle/ChIdler.h",
    "src/chrono_vehicle/tracked_vehicle/ChSprocket.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackShoe.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackSuspension.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h",
    "src/chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigRoadDriver.h",
    "src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketBand.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBand.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandBushing.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandBushing.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandANCF.h",
    "src/chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandANCF.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandBushing.h",
    "src/chrono_vehicle/tracked_vehicle/brake/TrackBrakeSimple.h",
    "src/chrono_vehicle/tracked_vehicle/brake/TrackBrakeShafts.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackWheel.h",
    "src/chrono_vehicle/tracked_vehicle/track_wheel/ChDoubleTrackWheel.h",
    "src/chrono_vehicle/tracked_vehicle/track_wheel/ChSingleTrackWheel.h",
    "src/chrono_vehicle/tracked_vehicle/track_wheel/DoubleTrackWheel.h",
    "src/chrono_vehicle/tracked_vehicle/track_wheel/SingleTrackWheel.h",
    "src/chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblyDoublePin.h",
    "src/chrono_vehicle/tracked_vehicle/ChDrivelineTV.h",
    "src/chrono_vehicle/tracked_vehicle/driveline/ChSimpleTrackDriveline.h",
    "src/chrono_vehicle/tracked_vehicle/brake/ChTrackBrakeSimple.h",
    "src/chrono_models/vehicle/m113/M113_BrakeSimple.h",
    "src/chrono_models/vehicle/m113/driveline/M113_SimpleDriveline.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackBrake.h",
    "src/chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.h",
    "src/chrono_vehicle/tracked_vehicle/brake/ChTrackBrakeShafts.h",
    "src/chrono_models/vehicle/m113/M113_BrakeShafts.h",
    "src/chrono_models/vehicle/m113/driveline/M113_DrivelineBDS.h",
    "src/chrono_models/vehicle/m113/M113.h",
    "src/chrono_models/vehicle/m113/M113_Chassis.h",
    "src/chrono_models/vehicle/m113/M113_Idler.h",
    "src/chrono_models/vehicle/m113/M113_IdlerWheel.h",
    "src/chrono_models/vehicle/m113/M113_RoadWheel.h",
    "src/chrono_models/vehicle/m113/sprocket/M113_SprocketBand.h",
    "src/chrono_models/vehicle/m113/sprocket/M113_SprocketDoublePin.h",
    "src/chrono_models/vehicle/m113/sprocket/M113_SprocketSinglePin.h",
    "src/chrono_models/vehicle/m113/M113_Suspension.h",
    "src/chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandANCF.h",
    "src/chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandBushing.h",
    "src/chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyDoublePin.h",
    "src/chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblySinglePin.h",
    "src/chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandANCF.h",
    "src/chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandBushing.h",
    "src/chrono_models/vehicle/m113/track_shoe/M113_TrackShoeDoublePin.h",
    "src/chrono_models/vehicle/m113/track_shoe/M113_TrackShoeSinglePin.h",
    "src/chrono_models/vehicle/m113/M113_Vehicle.h",
    "src/chrono_models/vehicle/marder/Marder.h",
    "src/chrono_models/vehicle/marder/Marder_BrakeShafts.h",
    "src/chrono_models/vehicle/marder/Marder_BrakeSimple.h",
    "src/chrono_models/vehicle/marder/Marder_Chassis.h",
    "src/chrono_models/vehicle/marder/Marder_Idler.h",
    "src/chrono_models/vehicle/marder/Marder_IdlerWheel.h",
    "src/chrono_models/vehicle/marder/Marder_RoadWheel.h",
    "src/chrono_models/vehicle/marder/Marder_SimpleDriveline.h",
    "src/chrono_models/vehicle/marder/Marder_SprocketSinglePin.h",
    "src/chrono_models/vehicle/marder/Marder_SupportRoller.h",
    "src/chrono_models/vehicle/marder/Marder_Suspension.h",
    "src/chrono_models/vehicle/marder/Marder_TrackAssemblySinglePin.h",
    "src/chrono_models/vehicle/marder/Marder_TrackShoeSinglePin.h",
    "src/chrono_models/vehicle/marder/Marder_Vehicle.h",
    "src/chrono/solver/ChIterativeSolverVI.h",
    "src/chrono/fea/ChBeamSectionTaperedTimoshenkoFPM.h",
    "src/chrono/fea/ChElementBeamTaperedTimoshenkoFPM.h",
    "src/chrono/geometry/ChLineBezier.h",
    "src/chrono/geometry/ChLine.h",
    "src/chrono/geometry/ChLineArc.h",
    "src/chrono/geometry/ChLineSegment.h",
    "src/chrono/geometry/ChLinePath.h",
    "src/chrono/geometry/ChLineBSpline.h",
    "src/chrono/geometry/ChLineNurbs.h",
    "src/chrono/geometry/ChBasisToolsBSpline.h",
    "src/chrono/geometry/ChBasisToolsNurbs.h",
    "src/chrono/geometry/ChBox.h",
    "src/chrono/geometry/ChSphere.h",
    "src/chrono/geometry/ChCylinder.h",
    "src/chrono/geometry/ChCapsule.h",
    "src/chrono/geometry/ChAABB.h",
    "src/chrono/geometry/ChGeometry.h",
    "src/chrono/geometry/ChVolume.h",
    "src/chrono/geometry/ChLineCam.h",
    "src/chrono/geometry/ChTriangleMesh.h",
    "src/chrono/geometry/ChProperty.h",
    "src/chrono/assets/ChVisualShapeLine.h",
    "src/chrono/assets/ChVisualShapePath.h",
    "src/chrono/physics/ChAssembly.h",
    "src/chrono/fea/ChElementBeamTaperedTimoshenko.h",
    "src/chrono/fea/ChElementHexaCorot_8.h",
    "src/chrono/fea/ChElementHexaCorot_20.h",
    "src/chrono/fea/ChElementHexahedron.h",
    "src/chrono/fea/ChHexahedronFace.h",
    "src/chrono/fea/ChElementSpring.h",
    "src/chrono/fea/ChPolarDecomposition.h",
    "src/chrono/fea/ChBeamSectionCableANCF.h",
    "src/chrono/fea/ChElementCableANCF.h",
    "src/chrono/fea/ChElementBar.h",
    "src/chrono/fea/ChElementTetraCorot_10.h",
    "src/chrono/fea/ChGaussIntegrationRule.h",
    "src/chrono/fea/ChGaussPoint.h",
    "src/chrono/fea/ChMatrixCorotation.h",
    "src/chrono/fea/ChMaterialHexaANCF.h",
    "src/chrono/fea/ChMaterialShellReissner.h",
    "src/chrono/fea/ChElementShellReissner4.h",
    "src/chrono/fea/ChMaterialShellANCF.h",
    "src/chrono/fea/ChElementShellANCF_3423.h",
    "src/chrono/fea/ChElementShellANCF_3443.h",
    "src/chrono/fea/ChElementShellANCF_3833.h",
    "src/chrono/fea/ChMaterialBeamANCF.h",
    "src/chrono/fea/ChElementBeamANCF_3243.h",
    "src/chrono/fea/ChElementBeamANCF_3333.h",
    "src/chrono/fea/ChElementHexaANCF_3813.h",
    "src/chrono/fea/ChElementHexaANCF_3813_9.h",
    "src/chrono/fea/ChElementHexaANCF_3843.h",
    "src/chrono/fea/ChBeamSectionTaperedTimoshenko.h",
    "src/chrono/assets/ChGlyphs.h",
    "src/chrono/serialization/ChArchiveXML.h",
    "src/chrono/serialization/ChArchiveBinary.h",
    "src/chrono/serialization/ChArchive.h",
    "src/chrono/serialization/ChArchiveASCII.h",
    "src/chrono/serialization/ChArchiveJSON.h",
    "src/chrono/serialization/ChArchiveUtils.h",
    "src/chrono/serialization/ChObjectExplorer.h",
    "src/chrono/input_output/ChWriterCSV.h",
    "src/chrono/input_output/ChUtilsInputOutput.h",
    "src/chrono/input_output/ChOutput.h",
    "src/chrono/input_output/ChOutputASCII.h",
    "src/chrono/input_output/ChCheckpoint.h",
    "src/chrono/input_output/ChCheckpointASCII.h",
    "src/chrono/input_output/ChCheckpointBlock.h",
    "src/chrono/input_output/ChUtilsJSON.h",
    "src/chrono/input_output/ChUtilsYAML.h",
    "src/chrono/input_output/ChUtilsHDF5.h",
    "src/chrono/input_output/ChOutputHDF5.h",
    "src/chrono_postprocess/ChGnuPlot.h",
    "src/chrono_postprocess/ChPostProcessBase.h",
    "src/chrono_postprocess/ChApiPostProcess.h",
    "src/chrono_postprocess/ChPovRay.h",
    "src/chrono_models/robot/ChRobotActuation.h",
    "src/chrono_models/robot/turtlebot/Turtlebot.h",
    "src/chrono_models/robot/curiosity/Curiosity.h",
    "src/chrono_models/robot/viper/Viper.h",
    "src/chrono_models/robot/copters/Copter.h",
    "src/chrono_models/robot/copters/Little_Hexy.h",
    "src/chrono_models/robot/robosimian/RoboSimian.h",
    "src/chrono_models/robot/robosimian/RoboSimianURDF.h",
    "src/chrono_parsers/ChParserOpenSim.h",
    "src/chrono/assets/ChVisualShapeTriangleMesh.h",
    "src/chrono_irrlicht/ChIrrNodeShape.h",
    "src/chrono_vsg/utils/ChShapeBuilderVSG.h",
    "src/chrono/utils/ChUtilsChaseCamera.h",
    "src/chrono/assets/ChVisualShapeFEA.h",
    "src/chrono_irrlicht/ChIrrCamera.h",
    "src/chrono_vsg/plugins/ChForceNetworkVSG.h",
    "src/chrono_vsg/plugins/ChModalVisualizationVSG.h",
    "src/chrono_vsg/plugins/ChFfrfVisualizationVSG.h",
    "src/chrono_vehicle/ChPowertrainAssembly.h",
    "src/chrono_vehicle/ChApiVehicle.h",
    "src/chrono_models/ChApiModels.h",
    "src/chrono_vehicle/ChSubsysDefs.h",
    "src/chrono_vehicle/ChPart.h",
    "src/chrono_vehicle/ChWorldFrame.h",
    "src/chrono_vehicle/ChTerrain.h",
    "src/chrono_vehicle/ChTransmission.h",
    "src/chrono_vehicle/ChEngine.h",
    "src/chrono_vehicle/ChDriveline.h",
    "src/chrono_vehicle/ChChassis.h",
    "src/chrono_vehicle/ChVehicle.h",
    "src/chrono_vehicle/ChDriver.h",
    "src/chrono_vehicle/ChVehicleOutput.h",
    "src/chrono_vehicle/ChVehicleDataPath.h",
    "src/chrono_vehicle/ChVehicleVisualSystem.h",
    "src/chrono_vehicle/tracked_vehicle/ChTrackedVehicle.h",
    "src/chrono_vehicle/powertrain/ChEngineSimple.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_EngineSimple.h",
    "src/chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_EngineShafts.h",
    "src/chrono_models/vehicle/m113/powertrain/M113_EngineSimpleMap.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_EngineShafts.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_EngineSimple.h",
    "src/chrono_models/vehicle/marder/powertrain/Marder_EngineSimpleMap.h",
    "src/chrono_vehicle/wheeled_vehicle/ChSuspension.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChRigidSuspension.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChRigidPinnedAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishboneReduced.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChMacPhersonStrut.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSolidAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSolidThreeLinkAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSolidBellcrankThreeLinkAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChLeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChToeBarLeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSAELeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSAEToeBarLeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChDeDionAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChToeBarDeDionAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChPushPipeAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChToeBarPushPipeAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChRigidPanhardAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChToeBarRigidPanhardAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChHendricksonPRIMAXX.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChGenericWheeledSuspension.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChMultiLink.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSemiTrailingArm.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChSingleWishbone.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ChThreeLinkIRS.h",
    "src/chrono_vehicle/wheeled_vehicle/ChAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/ChDrivelineWV.h",
    "src/chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h",
    "src/chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline2WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline6WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline8WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChSimpleDriveline.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ChSimpleDrivelineXWD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ShaftsDriveline2WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/ShaftsDriveline4WD.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/SimpleDriveline.h",
    "src/chrono_vehicle/wheeled_vehicle/driveline/SimpleDrivelineXWD.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/DeDionAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/DoubleWishbone.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/DoubleWishboneReduced.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/GenericWheeledSuspension.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/HendricksonPRIMAXX.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/LeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/MacPhersonStrut.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/MultiLink.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/PushPipeAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/RigidPanhardAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/RigidPinnedAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/RigidSuspension.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SAELeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SAEToeBarLeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SemiTrailingArm.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SingleWishbone.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SolidAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SolidBellcrankThreeLinkAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/SolidThreeLinkAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ThreeLinkIRS.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ToeBarDeDionAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ToeBarLeafspringAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ToeBarPushPipeAxle.h",
    "src/chrono_vehicle/wheeled_vehicle/suspension/ToeBarRigidPanhardAxle.h",
    "src/chrono/physics/ChLinkLimit.h",
    "src/chrono/utils/ChFilters.h",
    "src/chrono/utils/ChConstants.h",
    "src/chrono/utils/ChControllers.h",
    "src/chrono/utils/ChConvexHull.h",
    "src/chrono/utils/ChUtils.h",
    "src/chrono/utils/ChUtilsGeometry.h",
    "src/chrono/utils/ChUtilsGenerators.h",
    "src/chrono/utils/ChUtilsSamplers.h",
    "src/chrono/utils/ChValidation.h",
    "src/chrono/utils/ChBenchmark.h",
    "src/chrono/utils/ChBodyGeometry.h",
    "src/chrono/utils/ChForceFunctors.h",
    "src/chrono/utils/ChSocket.h",
    "src/chrono/utils/ChSocketCommunication.h",
    "src/chrono/utils/ChUtilsCreators.h",
    "src/chrono_vehicle/utils/ChSteeringController.h",
    "src/chrono_vehicle/utils/ChAdaptiveSpeedController.h",
    "src/chrono_vehicle/driver/ChPathFollowerACCDriver.h",
    "src/chrono_vehicle/driver/ChAIDriver.h",
    "src/chrono_vehicle/driver/ChHumanDriver.h",
    "src/chrono_vehicle/driver/ChInteractiveDriver.h",
    "src/chrono_vehicle/driver/AIDriver.h",
    "src/chrono_vehicle/utils/ChVehicleUtilsJSON.h",
    "src/chrono/physics/ChLinkForce.h",
    "src/chrono/physics/ChLinkMotorLinearForce.h",
    "src/chrono/physics/ChLinkMotorLinearPosition.h",
    "src/chrono/physics/ChLoadBodyMesh.h",
    "src/chrono_synchrono/flatbuffer/message/SynMessageUtils.h",
    "src/chrono_synchrono/flatbuffer/message/SynMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynWheeledVehicleMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynTrackedVehicleMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynCopterMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynSCMMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynSPATMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynApproachMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynMAPMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynEnvironmentMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynSimulationMessage.h",
    "src/chrono_synchrono/flatbuffer/message/SynMessageFactory.h",
    "src/chrono_synchrono/flatbuffer/SynFlatBuffersManager.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimBaseNode.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimWheeledMBSNode.h",
    "src/chrono_vehicle/cosim/mbs/ChVehicleCosimWheeledVehicleNode.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimTrackedMBSNode.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimTireNode.h",
    "src/chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeBypass.h",
    "src/chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeFlexible.h",
    "src/chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeRigid.h",
    "src/chrono_vehicle/cosim/mbs/ChVehicleCosimRigNode.h",
    "src/chrono_vehicle/cosim/mbs/ChVehicleCosimViperNode.h",
    "src/chrono_vehicle/cosim/mbs/ChVehicleCosimCuriosityNode.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeChrono.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeSCM.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularDEM.h",
    "src/chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.h",
    "src/chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimTerrainNode.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimOtherNode.h",
    "src/chrono_vehicle/cosim/ChVehicleCosimDBPRig.h",
    "src/chrono_synchrono/controller/SynControllerFunctions.h",
    "src/chrono_synchrono/agent/SynEnvironmentAgent.h",
    "src/chrono_synchrono/agent/SynAgentFactory.h",
    "src/chrono_synchrono/agent/SynTrackedVehicleAgent.h",
    "src/chrono_synchrono/agent/SynCopterAgent.h",
    "src/chrono_synchrono/agent/SynSCMTerrainAgent.h",
    "src/chrono_synchrono/utils/SynGPSTools.h",
    "src/chrono_synchrono/SynChronoManager.h",
    "src/chrono_synchrono/agent/SynWheeledVehicleAgent.h",
    "src/chrono_synchrono/communication/SynCommunicator.h",
    "src/chrono_synchrono/communication/mpi/SynMPICommunicator.h",
    "src/chrono_synchrono/flatbuffer/message/SynFlatBuffers_generated.h",
    "src/chrono_synchrono/utils/SynDataPath.h",
    "src/chrono_synchrono/controller/driver/SynMultiPathDriver.h",
    "src/chrono_ros/handlers/ChROSClockHandler.h",
    "src/chrono_ros/handlers/ChROSBodyHandler.h",
    "src/chrono_ros/handlers/ChROSTFHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSAccelerometerHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSGyroscopeHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSMagnetometerHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSGPSHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSIMUHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSCameraHandler.h",
    "src/chrono_ros/handlers/sensor/ChROSLidarHandler.h",
    "src/chrono_ros/handlers/vehicle/ChROSDriverInputsHandler.h",
    "src/chrono_ros/handlers/robot/ChROSRobotModelHandler.h",
    "src/chrono_ros/handlers/robot/viper/ChROSViperDCMotorControlHandler.h",
    "src/chrono_ros/core/ChROSQoSSpec.h",
    "src/chrono_ros/core/ChROSCdr.h",
    "src/chrono_ros/core/ChROSSchema.h",
    "src/chrono_ros/core/ChROSMessageCodec.h",
    "src/chrono_ros/ChROSHandler.h",
    "src/chrono_ros/ChROSQoS.h",
    "src/chrono/physics/ChLinkRevoluteTranslational.h",
    "src/chrono/physics/ChLinkLockLinActuator.h",
    "src/chrono/physics/ChLinkLockTrajectory.h",
    "src/chrono/physics/ChLinkMotionImposed.h",
    "src/chrono/physics/ChLinkLockPointSpline.h",
    "src/chrono/physics/ChLinkLockPulley.h",
    "src/chrono/physics/ChLinkLockScrew.h",
    "src/chrono/physics/ChSystemNSC.h",
    "src/chrono/physics/ChLinkLockClearance.h",
    "src/chrono/physics/ChLinkMotorRotationDriveline.h",
    "src/chrono/physics/ChLinkMotorLinearDriveline.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChTMsimpleTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChPac89Tire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChPac02Tire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChRigidTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/RigidTire.h",
    "src/chrono_vehicle/terrain/FlatTerrain.h",
    "src/chrono_vehicle/terrain/ObsModTerrain.h",
    "src/chrono_vehicle/terrain/RandomSurfaceTerrain.h",
    "src/chrono_vehicle/terrain/RigidTerrain.h",
    "src/chrono_vehicle/terrain/SCMTerrain.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_FialaTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_TMeasyTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_Pac89Tire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_Pac02Tire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_RigidTire.h",
    "src/chrono_models/vehicle/sedan/Sedan_TMeasyTire.h",
    "src/chrono_models/vehicle/sedan/Sedan_TMsimpleTire.h",
    "src/chrono_models/vehicle/sedan/Sedan_Pac02Tire.h",
    "src/chrono_models/vehicle/sedan/Sedan_RigidTire.h",
    "src/chrono_models/vehicle/citybus/CityBus_TMeasyTire.h",
    "src/chrono_models/vehicle/citybus/CityBus_Pac02Tire.h",
    "src/chrono_models/vehicle/citybus/CityBus_RigidTire.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/sedan/Sedan_EngineSimpleMap.h",
    "src/chrono_models/vehicle/sedan/Sedan_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/citybus/CityBus_EngineSimpleMap.h",
    "src/chrono_models/vehicle/citybus/CityBus_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV_Chassis.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV_Wheel.h",
    "src/chrono_models/vehicle/hmmwv/brake/HMMWV_BrakeSimple.h",
    "src/chrono_models/vehicle/sedan/Sedan_Chassis.h",
    "src/chrono_models/vehicle/sedan/Sedan_Wheel.h",
    "src/chrono_models/vehicle/sedan/Sedan_BrakeSimple.h",
    "src/chrono_models/vehicle/citybus/CityBus_Chassis.h",
    "src/chrono_models/vehicle/citybus/CityBus_Wheel.h",
    "src/chrono_models/vehicle/citybus/CityBus_BrakeSimple.h",
    "src/chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.h",
    "src/chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.h",
    "src/chrono_models/vehicle/hmmwv/driveline/HMMWV_SimpleDriveline.h",
    "src/chrono_models/vehicle/sedan/Sedan_Driveline2WD.h",
    "src/chrono_models/vehicle/citybus/CityBus_Driveline2WD.h",
    "src/chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArm.h",
    "src/chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.h",
    "src/chrono_models/vehicle/hmmwv/steering/HMMWV_RackPinion.h",
    "src/chrono_models/vehicle/sedan/Sedan_RackPinion.h",
    "src/chrono_models/vehicle/citybus/CityBus_RackPinion.h",
    "src/chrono_models/vehicle/citybus/CityBus_RotaryArm.h",
    "src/chrono_models/vehicle/sedan/Sedan_DoubleWishbone.h",
    "src/chrono_models/vehicle/sedan/Sedan_MultiLink.h",
    "src/chrono_models/vehicle/citybus/CityBus_LeafspringAxle.h",
    "src/chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishbone.h",
    "src/chrono_models/vehicle/artcar/ARTcar_Chassis.h",
    "src/chrono_models/vehicle/artcar/ARTcar_Wheel.h",
    "src/chrono_models/vehicle/artcar/ARTcar_BrakeSimple.h",
    "src/chrono_models/vehicle/artcar/ARTcar_BrakeShafts.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_Chassis.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_FrontWheel.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_RearWheel.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_BrakeShafts.h",
    "src/chrono_models/vehicle/feda/FEDA_Chassis.h",
    "src/chrono_models/vehicle/feda/FEDA_Wheel.h",
    "src/chrono_models/vehicle/feda/FEDA_BrakeSimple.h",
    "src/chrono_models/vehicle/feda/FEDA_BrakeShafts.h",
    "src/chrono_models/vehicle/gator/Gator_Chassis.h",
    "src/chrono_models/vehicle/gator/Gator_Wheel.h",
    "src/chrono_models/vehicle/gator/Gator_BrakeSimple.h",
    "src/chrono_models/vehicle/gator/Gator_BrakeShafts.h",
    "src/chrono_models/vehicle/gclass/G500_Chassis.h",
    "src/chrono_models/vehicle/gclass/G500_Wheel.h",
    "src/chrono_models/vehicle/gclass/G500_BrakeSimple.h",
    "src/chrono_models/vehicle/gclass/G500_BrakeShafts.h",
    "src/chrono_models/vehicle/generic/Generic_Chassis.h",
    "src/chrono_models/vehicle/generic/Generic_Wheel.h",
    "src/chrono_models/vehicle/generic/brake/Generic_BrakeSimple.h",
    "src/chrono_models/vehicle/generic/brake/Generic_BrakeShafts.h",
    "src/chrono_models/vehicle/jeep/Cherokee_Chassis.h",
    "src/chrono_models/vehicle/jeep/Cherokee_Wheel.h",
    "src/chrono_models/vehicle/jeep/Cherokee_BrakeShafts.h",
    "src/chrono_models/vehicle/artcar/ARTcar_EngineSimpleMap.h",
    "src/chrono_models/vehicle/artcar/ARTcar_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_EngineSimpleMap.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/feda/FEDA_EngineSimpleMap.h",
    "src/chrono_models/vehicle/feda/FEDA_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/gator/Gator_EngineSimple.h",
    "src/chrono_models/vehicle/gator/Gator_EngineSimpleMap.h",
    "src/chrono_models/vehicle/gator/Gator_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/gator/Gator_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/gclass/G500_EngineSimpleMap.h",
    "src/chrono_models/vehicle/gclass/G500_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_EngineSimple.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_EngineSimpleMap.h",
    "src/chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/jeep/Cherokee_EngineSimpleMap.h",
    "src/chrono_models/vehicle/jeep/Cherokee_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/artcar/ARTcar_Driveline4WD.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_Driveline.h",
    "src/chrono_models/vehicle/feda/FEDA_Driveline4WD.h",
    "src/chrono_models/vehicle/gator/Gator_Driveline2WD.h",
    "src/chrono_models/vehicle/gclass/G500_Driveline4WD.h",
    "src/chrono_models/vehicle/generic/driveline/Generic_Driveline2WD.h",
    "src/chrono_models/vehicle/generic/driveline/Generic_Driveline4WD.h",
    "src/chrono_models/vehicle/generic/driveline/Generic_SimpleDriveline.h",
    "src/chrono_models/vehicle/jeep/Cherokee_Driveline4WD.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_Steering.h",
    "src/chrono_models/vehicle/artcar/ARTcar_PitmanArm.h",
    "src/chrono_models/vehicle/feda/FEDA_PitmanArm.h",
    "src/chrono_models/vehicle/gator/Gator_RackPinion.h",
    "src/chrono_models/vehicle/gclass/G500_RotaryArm.h",
    "src/chrono_models/vehicle/generic/steering/Generic_PitmanArm.h",
    "src/chrono_models/vehicle/generic/steering/Generic_RackPinion.h",
    "src/chrono_models/vehicle/jeep/Cherokee_Steering.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_DoubleWishbone.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_DoubleWishbone.h",
    "src/chrono_models/vehicle/generic/suspension/Generic_MultiLink.h",
    "src/chrono_models/vehicle/artcar/ARTcar_TMeasyTire.h",
    "src/chrono_models/vehicle/artcar/ARTcar_RigidTire.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_TMeasyTireFront.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_TMeasyTireRear.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireFront.h",
    "src/chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireRear.h",
    "src/chrono_models/vehicle/feda/FEDA_TMeasyTire.h",
    "src/chrono_models/vehicle/feda/FEDA_TMsimpleTire.h",
    "src/chrono_models/vehicle/feda/FEDA_RigidTire.h",
    "src/chrono_models/vehicle/gator/Gator_TMeasyTire.h",
    "src/chrono_models/vehicle/gator/Gator_RigidTire.h",
    "src/chrono_models/vehicle/gclass/G500_TMeasyTire.h",
    "src/chrono_models/vehicle/gclass/G500_RigidTire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_FialaTire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_TMeasyTire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_TMsimpleTire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_Pac89Tire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_Pac02Tire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_RigidTire.h",
    "src/chrono_models/vehicle/generic/tire/Generic_RigidMeshTire.h",
    "src/chrono_models/vehicle/jeep/Cherokee_TMeasyTire.h",
    "src/chrono_models/vehicle/jeep/Cherokee_RigidTire.h",
    "src/chrono_models/vehicle/citybus/CityBus.h",
    "src/chrono_models/vehicle/citybus/CityBus_Vehicle.h",
    "src/chrono_models/vehicle/citybus/CityBus_BrakeShafts.h",
    "src/chrono_models/vehicle/citybus/CityBus_SolidAxle.h",
    "src/chrono_models/vehicle/citybus/CityBus_ToeBarLeafspringAxle.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV_Vehicle.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.h",
    "src/chrono_models/vehicle/hmmwv/HMMWV_VehicleReduced.h",
    "src/chrono_models/vehicle/hmmwv/brake/HMMWV_BrakeShafts.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.h",
    "src/chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineSimple.h",
    "src/chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReduced.h",
    "src/chrono_models/vehicle/man/MAN_10t.h",
    "src/chrono_models/vehicle/man/MAN_10t_Vehicle.h",
    "src/chrono_models/vehicle/man/MAN_5t.h",
    "src/chrono_models/vehicle/man/MAN_5t_Vehicle.h",
    "src/chrono_models/vehicle/man/MAN_7t.h",
    "src/chrono_models/vehicle/man/MAN_7t_Vehicle.h",
    "src/chrono_models/vehicle/man/MAN_10t_Chassis.h",
    "src/chrono_models/vehicle/man/MAN_10t_RotaryArm2.h",
    "src/chrono_models/vehicle/man/MAN_5t_BrakeShafts.h",
    "src/chrono_models/vehicle/man/MAN_5t_BrakeSimple.h",
    "src/chrono_models/vehicle/man/MAN_5t_Chassis.h",
    "src/chrono_models/vehicle/man/MAN_5t_Driveline4WD.h",
    "src/chrono_models/vehicle/man/MAN_5t_RotaryArm.h",
    "src/chrono_models/vehicle/man/MAN_5t_SimpleDriveline.h",
    "src/chrono_models/vehicle/man/MAN_5t_SimpleDrivelineXWD.h",
    "src/chrono_models/vehicle/man/MAN_5t_Wheel.h",
    "src/chrono_models/vehicle/man/MAN_7t_Chassis.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_5t_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_5t_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_5t_EngineSimple.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_5t_EngineSimpleMap.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_7t_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_7t_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_7t_EngineSimple.h",
    "src/chrono_models/vehicle/man/powertrain/MAN_7t_EngineSimpleMap.h",
    "src/chrono_models/vehicle/man/suspension/MAN_10t_Front1Axle.h",
    "src/chrono_models/vehicle/man/suspension/MAN_10t_Front2Axle.h",
    "src/chrono_models/vehicle/man/suspension/MAN_5t_BellcrankSolid3LinkAxle.h",
    "src/chrono_models/vehicle/man/suspension/MAN_5t_Solid3LinkAxle.h",
    "src/chrono_models/vehicle/man/suspension/MAN_7t_Solid3LinkAxle.h",
    "src/chrono_models/vehicle/man/tire/MAN_RigidTire.h",
    "src/chrono_models/vehicle/man/tire/MAN_TMeasyTire.h",
    "src/chrono_models/vehicle/man/tire/MAN_TMsimpleTire.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_Driveline2WD.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_Driveline4WD.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_Driveline6WD.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_Driveline8WD.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_SimpleDriveline.h",
    "src/chrono_models/vehicle/mrole/driveline/mrole_SimpleDrivelineXWD.h",
    "src/chrono_models/vehicle/mrole/mrole.h",
    "src/chrono_models/vehicle/mrole/mrole_Vehicle.h",
    "src/chrono_models/vehicle/mrole/mrole_VehicleFull.h",
    "src/chrono_models/vehicle/mrole/mrole_VehicleReduced.h",
    "src/chrono_models/vehicle/mrole/mrole_BrakeShafts.h",
    "src/chrono_models/vehicle/mrole/mrole_BrakeSimple.h",
    "src/chrono_models/vehicle/mrole/mrole_Chassis.h",
    "src/chrono_models/vehicle/mrole/mrole_DoubleWishbone.h",
    "src/chrono_models/vehicle/mrole/mrole_DoubleWishboneReduced.h",
    "src/chrono_models/vehicle/mrole/mrole_PitmanArm.h",
    "src/chrono_models/vehicle/mrole/mrole_PitmanArmShafts.h",
    "src/chrono_models/vehicle/mrole/mrole_RackPinion.h",
    "src/chrono_models/vehicle/mrole/mrole_RigidTire.h",
    "src/chrono_models/vehicle/mrole/mrole_TMeasyTire.h",
    "src/chrono_models/vehicle/mrole/mrole_Wheel.h",
    "src/chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/mrole/powertrain/mrole_EngineShafts.h",
    "src/chrono_models/vehicle/mrole/powertrain/mrole_EngineSimple.h",
    "src/chrono_models/vehicle/mrole/powertrain/mrole_EngineSimpleMap.h",
    "src/chrono_models/vehicle/uaz/UAZBUS.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_SAE.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_SAEVehicle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Vehicle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_BrakeShafts.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_BrakeSimple.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Chassis.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Driveline2WD.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Driveline4WD.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_EngineSimpleMap.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_LeafspringAxle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Pac02Tire.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_RigidTire.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_RotaryArm.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_SAELeafspringAxle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_SAEToeBarLeafspringAxle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_TMeasyTire.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_ToeBarLeafspringAxle.h",
    "src/chrono_models/vehicle/uaz/UAZBUS_Wheel.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/ChPitmanArm.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/ChPitmanArmShafts.h",
    "src/chrono_vehicle/wheeled_vehicle/ChWheeledTrailer.h",
    "src/chrono_vehicle/wheeled_vehicle/vehicle/WheeledTrailer.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/ChRackPinion.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/ChRotaryArm.h",
    "src/chrono_sensor/ChApiSensor.h",
    "src/chrono_sensor/sensors/ChSensorBuffer.h",
    "src/chrono_sensor/ChSensorRenderTypes.h",
    "src/chrono_sensor/utils/CudaMallocHelper.h",
    "src/chrono_synchrono/SynApi.h",
    "src/chrono_synchrono/agent/SynAgent.h",
    "src/chrono_synchrono/utils/SynLog.h",
    "src/chrono_parsers/ChApiParsers.h",
    "src/chrono_parsers/yaml/ChParserYAML.h",
    "src/chrono_ros/ChApiROS.h",
    "src/chrono_ros/ChROSMessage.h",
    "src/chrono_ros/core/ChROSFrame.h",
    "src/chrono_ros/ChROSBridge.h",
    "src/chrono_ros/ChROSPublisher.h",
    "src/chrono_ros/ChROSSubscription.h",
    "src/chrono_ros/ChROSManager.h",
    "src/chrono_ros/core/transport/ChROSRingBuffer.h",
    "src/chrono_ros/core/transport/ChROSSharedMemory.h",
    "src/chrono_ros/core/transport/ChROSChannel.h",
    "src/chrono_ros/core/ChROSControl.h",
    "src/chrono_ros/ChROSNodeProcess.h",
    "src/chrono_ros/node/ChROSNodeTypeSupport.h",
    "src/chrono_ros/handlers/sensor/ChROSSensorHandlerUtilities.h",
    "src/chrono_dem/ChApiDem.h",
    "src/chrono_dem/ChDemDefines.h",
    "src/chrono_dem/gpu/ChDemGpuAlloc.h",
    "src/chrono_dem/physics/ChDemBoundaryConditions.h",
    "src/chrono_sensor/ChFsiSphRender.h",
    "src/chrono_sensor/sensors/ChOptixSensor.h",
    "src/chrono_sensor/sensors/ChVulkanSensor.h",
    "src/chrono_sensor/sensors/ChMetalSensor.h",
    "src/chrono_sensor/sensors/ChSensor.h",
    "src/chrono_sensor/filters/ChFilter.h",
    "src/chrono_sensor/filters/ChFilterAccess.h",
    "src/chrono_sensor/filters/ChFilterSave.h",
    "src/chrono_sensor/filters/ChFilterSavePtCloud.h",
    "src/chrono_sensor/filters/ChFilterRadarSavePC.h",
    "src/chrono_sensor/sensors/ChLidarSensor.h",
    "src/chrono_sensor/sensors/ChRadarSensor.h",
    "src/chrono_sensor/filters/ChFilterLidarNoise.h",
    "src/chrono_sensor/filters/ChFilterLidarReduce.h",
    "src/chrono_sensor/filters/ChFilterLidarIntensityClip.h",
    "src/chrono_sensor/filters/ChFilterPCfromDepth.h",
    "src/chrono_sensor/filters/ChFilterRadarProcess.h",
    "src/chrono_sensor/utils/Dbscan.h",
    "src/chrono_sensor/utils/Kdtree.h",
    "src/chrono_dem/gpu/ChDemBoundaryConditions.cuh",
    "src/chrono_dem/gpu/ChDemBoxTriangle.cuh",
    "src/chrono_dem/gpu/ChDemCollision.cuh",
    "src/chrono_dem/gpu/ChDemGpuMathUtils.cuh",
    "src/chrono_dem/gpu/ChDemSMCtrimesh.cuh",
    "src/chrono_dem/physics/ChSystemDem.h",
    "src/chrono_dem/physics/ChSystemDemMesh_impl.h",
    "src/chrono_dem/utils/ChDemSphereDecomp.h",
    "src/chrono_dem/utils/ChDemUtilities.h",
    "src/chrono_dem/visualization/ChDemVisualizationVSG.h",
    "src/chrono_sensor/ChSensorManager.h",
    "src/chrono_sensor/cuda/camera_noise.cuh",
    "src/chrono_sensor/cuda/cuda_utils.cuh",
    "src/chrono_sensor/cuda/curand_utils.cuh",
    "src/chrono_sensor/cuda/fsi_sph_render.cuh",
    "src/chrono_sensor/cuda/grayscale.cuh",
    "src/chrono_sensor/cuda/image_ops.cuh",
    "src/chrono_sensor/cuda/lidar_clip.cuh",
    "src/chrono_sensor/cuda/lidar_noise.cuh",
    "src/chrono_sensor/cuda/lidar_reduce.cuh",
    "src/chrono_sensor/cuda/nn_prep.cuh",
    "src/chrono_sensor/cuda/phys_cam_ops.cuh",
    "src/chrono_sensor/cuda/pointcloud.cuh",
    "src/chrono_sensor/cuda/radarprocess.cuh",
    "src/chrono_sensor/filters/ChFilterRadarVisualizeCluster.h",
    "src/chrono_sensor/filters/ChFilterRadarXYZVisualize.h",
    "src/chrono_sensor/filters/ChFilterVisualize.h",
    "src/chrono_sensor/filters/ChFilterVisualizeGuards.h",
    "src/chrono_sensor/filters/ChFilterVisualizePointCloud.h",
    "src/chrono_sensor/metal/ChFilterMetalRTRender.h",
    "src/chrono_sensor/metal/ChFilterMetalVisualize.h",
    "src/chrono_sensor/metal/ChFilterMetalVisualizePointCloud.h",
    "src/chrono_sensor/metal/ChMetalPerfOverlay.h",
    "src/chrono_sensor/metal/ChMetalPhysCamOps.h",
    "src/chrono_sensor/metal/ChMetalRTDefinitions.h",
    "src/chrono_sensor/metal/ChMetalRTDevice.h",
    "src/chrono_sensor/metal/ChMetalRTEngine.h",
    "src/chrono_sensor/metal/ChMetalRTRenderer.h",
    "src/chrono_sensor/metal/ChMetalRTScene.h",
    "src/chrono_sensor/metal/ChMetalRenderTypes.h",
    "src/chrono_sensor/metal/ChMetalSceneBuilder.h",
    "src/chrono_sensor/metal/ChOrbitCameraControl.h",
    "src/chrono_sensor/metal/shaders/ChMetalPhysCamOpsMSL.h",
    "src/chrono_sensor/metal/shaders/ChMetalRTShaderMSL.h",
    "src/chrono_sensor/optix/ChFilterOptixRender.h",
    "src/chrono_sensor/optix/ChNVDBVolume.h",
    "src/chrono_sensor/optix/ChOptixDefinitions.h",
    "src/chrono_sensor/optix/ChOptixEngine.h",
    "src/chrono_sensor/optix/ChOptixGeometry.h",
    "src/chrono_sensor/optix/ChOptixPipeline.h",
    "src/chrono_sensor/optix/ChOptixScene.h",
    "src/chrono_sensor/optix/ChOptixUtils.h",
    "src/chrono_sensor/optix/ChVisualSystemOptix.h",
    "src/chrono_sensor/optix/shaders/ChOptixDirectionalLight.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixDiskLight.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixEnvironmentLight.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixLightHubs.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixLightStructs.h",
    "src/chrono_sensor/optix/shaders/ChOptixPointLight.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixRectangleLight.cuh",
    "src/chrono_sensor/optix/shaders/ChOptixSpotLight.cuh",
    "src/chrono_sensor/optix/shaders/camera_hapke_shader.cuh",
    "src/chrono_sensor/optix/shaders/camera_legacy_shader.cuh",
    "src/chrono_sensor/optix/shaders/camera_path_shader.cuh",
    "src/chrono_sensor/optix/shaders/camera_shader.cuh",
    "src/chrono_sensor/optix/shaders/camera_utils.cuh",
    "src/chrono_sensor/optix/shaders/camera_volumetric_shader.cuh",
    "src/chrono_sensor/optix/shaders/depth_cam_shader.cuh",
    "src/chrono_sensor/optix/shaders/device_utils.cuh",
    "src/chrono_sensor/optix/shaders/lidar_shader.cuh",
    "src/chrono_sensor/optix/shaders/normal_cam_shader.cuh",
    "src/chrono_sensor/optix/shaders/radar_shader.cuh",
    "src/chrono_sensor/optix/shaders/segment_cam_shader.cuh",
    "src/chrono_sensor/optix/shaders/shader_utils.cuh",
    "src/chrono_sensor/optix/shaders/shadow_shader.cuh",
    "src/chrono_sensor/cuda/camera_noise.cu",
    "src/chrono_sensor/cuda/cuda_utils.cu",
    "src/chrono_sensor/cuda/curand_utils.cu",
    "src/chrono_sensor/cuda/fsi_sph_render.cu",
    "src/chrono_sensor/cuda/grayscale.cu",
    "src/chrono_sensor/cuda/image_ops.cu",
    "src/chrono_sensor/cuda/lidar_clip.cu",
    "src/chrono_sensor/cuda/lidar_noise.cu",
    "src/chrono_sensor/cuda/lidar_reduce.cu",
    "src/chrono_sensor/cuda/nn_prep.cu",
    "src/chrono_sensor/cuda/phys_cam_ops.cu",
    "src/chrono_sensor/cuda/pointcloud.cu",
    "src/chrono_sensor/cuda/radarprocess.cu",
    "src/chrono_sensor/optix/shaders/box.cu",
    "src/chrono_sensor/optix/shaders/camera_raygen.cu",
    "src/chrono_sensor/optix/shaders/cylinder.cu",
    "src/chrono_sensor/optix/shaders/depth_cam_raygen.cu",
    "src/chrono_sensor/optix/shaders/lidar_raygen.cu",
    "src/chrono_sensor/optix/shaders/material_shaders.cu",
    "src/chrono_sensor/optix/shaders/miss.cu",
    "src/chrono_sensor/optix/shaders/normal_cam_raygen.cu",
    "src/chrono_sensor/optix/shaders/nvdb_vol_intersect.cu",
    "src/chrono_sensor/optix/shaders/phys_cam_raygen.cu",
    "src/chrono_sensor/optix/shaders/radar_raygen.cu",
    "src/chrono_sensor/optix/shaders/segment_cam_raygen.cu",
    "src/chrono_sensor/optix/shaders/sphere.cu",
    "src/chrono_sensor/sensors/ChVulkanCameraSensor.h",
    "src/chrono_sensor/sensors/Sensor.h",
    "src/chrono_sensor/vulkan/ChFilterVulkanRTRender.h",
    "src/chrono_sensor/vulkan/ChVulkanRTBuffer.h",
    "src/chrono_sensor/vulkan/ChVulkanRTDefinitions.h",
    "src/chrono_sensor/vulkan/ChVulkanRTDevice.h",
    "src/chrono_sensor/vulkan/ChVulkanRTEngine.h",
    "src/chrono_sensor/vulkan/ChVulkanRTScene.h",
    "src/chrono_sensor/vulkan/ChVulkanRTUtils.h",
    "src/chrono_sensor/utils/ChSensorImageCompare.h",
    "src/chrono_sensor/filters/ChFilterRadarXYZReturn.h",
    "src/chrono_sensor/sensors/ChCameraSensor.h",
    "src/chrono_sensor/sensors/ChDepthCamera.h",
    "src/chrono_sensor/sensors/ChNormalCamera.h",
    "src/chrono_sensor/sensors/ChSegmentationCamera.h",
    "src/chrono_sensor/sensors/ChPhysCameraSensor.h",
    "src/chrono_sensor/filters/ChFilterCameraNoise.h",
    "src/chrono_sensor/filters/ChFilterGrayscale.h",
    "src/chrono_sensor/filters/ChFilterImageOps.h",
    "src/chrono_sensor/filters/ChFilterCameraExposure.h",
    "src/chrono_sensor/filters/ChFilterPhysCameraAggregator.h",
    "src/chrono_sensor/filters/ChFilterPhysCameraDefocusBlur.h",
    "src/chrono_sensor/filters/ChFilterPhysCameraExpsrToDV.h",
    "src/chrono_sensor/filters/ChFilterPhysCameraNoise.h",
    "src/chrono_sensor/filters/ChFilterPhysCameraVignetting.h",
    "src/chrono_sensor/sensors/ChNoiseModel.h",
    "src/chrono_sensor/sensors/ChGPSSensor.h",
    "src/chrono_sensor/sensors/ChIMUSensor.h",
    "src/chrono_sensor/sensors/ChTachometerSensor.h",
    "src/chrono_sensor/filters/ChFilterGPSUpdate.h",
    "src/chrono_sensor/filters/ChFilterIMUUpdate.h",
    "src/chrono_sensor/filters/ChFilterTachometerUpdate.h",
    "src/chrono_sensor/ChDynamicsManager.h",
    "src/chrono_sensor/utils/ChGPSUtils.h",
    "src/chrono_sensor/utils/ChSensorUtilsJSON.h",
    "src/chrono_sensor/utils/ChSensorUtils.h",
    "src/chrono_vehicle/utils/ChVehiclePath.h",
    "src/chrono_vehicle/utils/ChSpeedController.h",
    "src/chrono_vehicle/driver/ChDataDriver.h",
    "src/chrono_vehicle/wheeled_vehicle/ChSubchassis.h",
    "src/chrono_vehicle/wheeled_vehicle/subchassis/ChBalancer.h",
    "src/chrono_vehicle/wheeled_vehicle/subchassis/Balancer.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h",
    "src/chrono_vehicle/wheeled_vehicle/ChTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/FialaTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.h",
    "src/chrono_vehicle/wheeled_vehicle/ChBrake.h",
    "src/chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h",
    "src/chrono_vehicle/wheeled_vehicle/brake/BrakeSimple.h",
    "src/chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h",
    "src/chrono_vehicle/wheeled_vehicle/brake/BrakeShafts.h",
    "src/chrono_vehicle/driver/ChPathFollowerDriver.h",
    "src/chrono_vehicle/wheeled_vehicle/ChAntirollBar.h",
    "src/chrono_vehicle/wheeled_vehicle/antirollbar/ChAntirollBarRSD.h",
    "src/chrono_vehicle/wheeled_vehicle/antirollbar/AntirollBarRSD.h",
    "src/chrono_vehicle/wheeled_vehicle/ChWheel.h",
    "src/chrono_vehicle/wheeled_vehicle/wheel/Wheel.h",
    "src/chrono_vehicle/wheeled_vehicle/ChSteering.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/RackPinion.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/PitmanArm.h",
    "src/chrono_vehicle/wheeled_vehicle/steering/RotaryArm.h",
    "src/chrono_vehicle/powertrain/ChEngineSimpleMap.h",
    "src/chrono_vehicle/powertrain/EngineSimpleMap.h",
    "src/chrono_vehicle/powertrain/EngineSimple.h",
    "src/chrono_vehicle/powertrain/ChEngineShafts.h",
    "src/chrono_vehicle/powertrain/EngineShafts.h",
    "src/chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h",
    "src/chrono_vehicle/powertrain/AutomaticTransmissionShafts.h",
    "src/chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleCVT.h",
    "src/chrono_vehicle/powertrain/AutomaticTransmissionSimpleCVT.h",
    "src/chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h",
    "src/chrono_vehicle/powertrain/ChManualTransmissionShafts.h",
    "src/chrono_vehicle/powertrain/ManualTransmissionShafts.h",
    "src/chrono_vehicle/chassis/ChChassisConnectorHitch.h",
    "src/chrono_vehicle/chassis/ChChassisConnectorFifthWheel.h",
    "src/chrono_vehicle/chassis/ChChassisConnectorTorsion.h",
    "src/chrono_vehicle/chassis/ChChassisConnectorArticulated.h",
    "src/chrono_vehicle/chassis/ChassisConnectorHitch.h",
    "src/chrono_vehicle/chassis/ChassisConnectorFifthWheel.h",
    "src/chrono_vehicle/chassis/ChassisConnectorTorsion.h",
    "src/chrono_vehicle/chassis/ChassisConnectorArticulated.h",
    "src/chrono_vehicle/chassis/ChRigidChassis.h",
    "src/chrono_vehicle/chassis/RigidChassis.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDriver.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h",
    "src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigInteractiveDriver.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChDeformableTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChFEATire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChSolidFEATire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChANCFTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ANCFTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ANCFToroidalTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ChReissnerTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ReissnerTire.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/ReissnerToroidalTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_ANCFTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_ANCF4LumpedTire.h",
    "src/chrono_models/vehicle/hmmwv/tire/HMMWV_ReissnerTire.h",
    "src/chrono_models/vehicle/duro/Duro.h",
    "src/chrono_models/vehicle/duro/Duro_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/duro/Duro_BrakeShafts.h",
    "src/chrono_models/vehicle/duro/Duro_Chassis.h",
    "src/chrono_models/vehicle/duro/Duro_DeDionAxle.h",
    "src/chrono_models/vehicle/duro/Duro_Driveline4WD.h",
    "src/chrono_models/vehicle/duro/Duro_EngineShafts.h",
    "src/chrono_models/vehicle/duro/Duro_RigidTire.h",
    "src/chrono_models/vehicle/duro/Duro_RotaryArm.h",
    "src/chrono_models/vehicle/duro/Duro_TMeasyTire.h",
    "src/chrono_models/vehicle/duro/Duro_TMsimpleTire.h",
    "src/chrono_models/vehicle/duro/Duro_ToeBarDeDionAxle.h",
    "src/chrono_models/vehicle/duro/Duro_Vehicle.h",
    "src/chrono_models/vehicle/duro/Duro_Wheel.h",
    "src/chrono_models/vehicle/kraz/Kraz.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Brake.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Chassis.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Driveline.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_EngineSimpleMap.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_FrontSuspension.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_RearSuspension.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Steering.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Tire.h",
    "src/chrono_models/vehicle/kraz/Kraz_tractor_Wheel.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer_Brake.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer_Chassis.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer_Suspension.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer_Tire.h",
    "src/chrono_models/vehicle/kraz/Kraz_trailer_Wheel.h",
    "src/chrono_models/vehicle/mtv/FMTV_AntiRollBar.h",
    "src/chrono_models/vehicle/mtv/FMTV_BrakeShafts.h",
    "src/chrono_models/vehicle/mtv/FMTV_BrakeSimple.h",
    "src/chrono_models/vehicle/mtv/FMTV_ChassisFront.h",
    "src/chrono_models/vehicle/mtv/FMTV_Driveline4WD.h",
    "src/chrono_models/vehicle/mtv/FMTV_RigidTire.h",
    "src/chrono_models/vehicle/mtv/FMTV_RotaryArm.h",
    "src/chrono_models/vehicle/mtv/FMTV_SimpleDriveline.h",
    "src/chrono_models/vehicle/mtv/FMTV_TMeasyTire.h",
    "src/chrono_models/vehicle/mtv/FMTV_ToebarLeafspringAxle.h",
    "src/chrono_models/vehicle/mtv/FMTV_Wheel.h",
    "src/chrono_models/vehicle/mtv/LMTV.h",
    "src/chrono_models/vehicle/mtv/LMTV_ChassisRear.h",
    "src/chrono_models/vehicle/mtv/LMTV_LeafspringAxle.h",
    "src/chrono_models/vehicle/mtv/LMTV_Vehicle.h",
    "src/chrono_models/vehicle/mtv/MTV.h",
    "src/chrono_models/vehicle/mtv/MTV_Balancer.h",
    "src/chrono_models/vehicle/mtv/MTV_ChassisRear.h",
    "src/chrono_models/vehicle/mtv/MTV_LeafspringAxle1.h",
    "src/chrono_models/vehicle/mtv/MTV_LeafspringAxle2.h",
    "src/chrono_models/vehicle/mtv/MTV_Solid3LinkAxle1.h",
    "src/chrono_models/vehicle/mtv/MTV_Solid3LinkAxle2.h",
    "src/chrono_models/vehicle/mtv/MTV_SpringDamper.h",
    "src/chrono_models/vehicle/mtv/MTV_Vehicle.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionSimple.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_EngineShafts.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_EngineSimple.h",
    "src/chrono_models/vehicle/mtv/powertrain/FMTV_EngineSimpleMap.h",
    "src/chrono_models/vehicle/unimog/U401.h",
    "src/chrono_models/vehicle/unimog/U401_AutomaticTransmissionSimpleMap.h",
    "src/chrono_models/vehicle/unimog/U401_BrakeShafts.h",
    "src/chrono_models/vehicle/unimog/U401_BrakeSimple.h",
    "src/chrono_models/vehicle/unimog/U401_Chassis.h",
    "src/chrono_models/vehicle/unimog/U401_Driveline2WD.h",
    "src/chrono_models/vehicle/unimog/U401_Driveline4WD.h",
    "src/chrono_models/vehicle/unimog/U401_EngineSimpleMap.h",
    "src/chrono_models/vehicle/unimog/U401_FialaTire.h",
    "src/chrono_models/vehicle/unimog/U401_PushPipeAxle.h",
    "src/chrono_models/vehicle/unimog/U401_RigidTire.h",
    "src/chrono_models/vehicle/unimog/U401_RotaryArm.h",
    "src/chrono_models/vehicle/unimog/U401_TMeasyTire.h",
    "src/chrono_models/vehicle/unimog/U401_TMsimpleTire.h",
    "src/chrono_models/vehicle/unimog/U401_ToeBarPushPipeAxle.h",
    "src/chrono_models/vehicle/unimog/U401_Vehicle.h",
    "src/chrono_models/vehicle/unimog/U401_Wheel.h",
    "src/chrono/multicore_math/matrix.h",
    "src/chrono/multicore_math/real.h",
    "src/chrono/multicore_math/real2.h",
    "src/chrono/multicore_math/real3.h",
    "src/chrono/multicore_math/real4.h",
    "src/chrono/multicore_math/simd.h",
    "src/chrono/multicore_math/simd_avx.h",
    "src/chrono/multicore_math/simd_non.h",
    "src/chrono/multicore_math/simd_sse.h",
    "src/chrono/multicore_math/thrust.h",
    "src/chrono/multicore_math/types.h",
    "src/chrono/multicore_math/utility.h",
    "src/chrono_models/vehicle/ChVehicleModelDefs.h",
    "src/chrono_ros/tests_dev/ChROSTestUtils.h",
    "src/chrono_vehicle/wheeled_vehicle/tire/SolidFEATire.h",
    "src/chrono_dem/gpu/ChDemSMC.cu",
    "src/chrono_dem/gpu/ChDemSMCtrimesh.cu",
    "src/chrono_vehicle/terrain/gpu/SCMGpuKernels.cu",
    "src/chrono_vehicle/terrain/gpu/SCMRaycastGpuKernels.cu",
]) {
    const audit = auditFile(path);
    const rows = declarationRows(read(audit), full ? read(path) : undefined, p => existsSync(file(p)));
    assert.ok(!audits.has(path), `Repeated audit for ${path}`);
    audits.set(path, { file: audit, count: rows.length, rows });
    for (const [name, line, rust, js, evidence] of rows) {
        declarations.push([path, line, name, rust, js, evidence]);
    }
}
// The Bullet sources of src/chrono/collision/bullet are third-party code
// inside Chrono: one folder audit has an entry for each Bullet class that
// Chrono reaches, and it stands for each header of the folder without an
// audit of its own.
const bulletFolder = "src/chrono/collision/bullet";
const bulletKey = `${bulletFolder}/(folder)`;
{
    const rows = folderRows(read("rust/audits/bullet.folder.tsv"), bulletFolder, full ? read : undefined, p => existsSync(file(p)));
    audits.set(bulletKey, { file: "rust/audits/bullet.folder.tsv", count: rows.length, rows });
    for (const [name, source, rust, js, evidence] of rows) declarations.push([bulletKey, source, name, rust, js, evidence]);
}
// First-party headers and CUDA sources require individual audits. Only
// Bullet may substitute its folder audit for individual headers.
if (full) {
    const headers = [...headerPaths.values()].flat().filter(p => p.startsWith("src/chrono") &&
        !p.startsWith("src/chrono_thirdparty/") && !(p.startsWith(bulletFolder + "/") && p.endsWith(".h")));
    const missing = headers.filter(p => !audits.has(p));
    assert.ok(!missing.length, `Add an audit for ${missing[0]}`);
}
if (full) {
    const core = "src/chrono/core/";
    const headers = readdirSync(file(core)).filter(name => name.endsWith(".h"));
    for (const header of headers) {
        assert.ok(audits.has(core + header), `Add a declaration review for ${header}`);
    }
    assert.ok(report.replace(/\s+/g, " ").includes(`include all ${headers.length} headers in`), "Update the core header count");
}
// Rows that name an absent Rust item, JavaScript function or test file, or a
// test that never names the item. --rows lists them for every audit and
// fails on any; the default run fails on the audits of the reviewed folders,
// except the pending audits that other work changes at the same time.
const reviewedFolders = ["src/chrono/core/", "src/chrono/geometry/", "src/chrono/physics/", "src/chrono/functions/",
    "src/chrono/solver/", "src/chrono/timestepper/", "src/chrono/collision/", "src/chrono/fea/", "src/chrono_modal/"];
const pendingAudits = new Set([
    "src/chrono/collision/ChCollisionModel.h",
    "src/chrono/fea/ChContactSurfaceMesh.h",
    "src/chrono/fea/ChContactSurfaceSegmentSet.h",
    "src/chrono/fea/ChLinkNodeFrame.h",
    "src/chrono/fea/ChLinkNodeSlopeFrame.h",
    "src/chrono/fea/ChLoaderPressure.h",
    "src/chrono/fea/ChMesh.h",
    "src/chrono/fea/multiphysics/ChFEModelThermal.h",
    "src/chrono/fea/multiphysics/ChFEModelThermoDeformation.h",
    "src/chrono/physics/ChLinkMate.h",
]);
let findings = [];
const reviewedAudits = [...audits.keys()].filter(path =>
    reviewedFolders.some(folder => path.startsWith(folder)) && !pendingAudits.has(path));
{
    const walk = (dir, ext) => readdirSync(file(dir), { withFileTypes: true }).flatMap(entry =>
        entry.isDirectory() ? walk(`${dir}/${entry.name}`, ext) : entry.name.endsWith(ext) ? [`${dir}/${entry.name}`] : []);
    const texts = (dir, ext) => new Map(walk(dir, ext).map(path => [path, read(path)]));
    findings = auditFindings(declarations, texts("rust/src", ".rs"), texts("rust/web", ".mjs"),
        path => existsSync(file(path)) ? read(path) : undefined);
    const reviewed = new Set(reviewedAudits);
    const listed = process.argv[2] === "--rows" ? findings : findings.filter(f => reviewed.has(f.source));
    for (const f of listed) console.log(`${f.source}:${f.line}\t${f.name}\t${f.kind}\t${f.detail}`);
    if (process.argv[2] === "--rows") {
        const kinds = new Map();
        for (const f of findings) kinds.set(f.kind, (kinds.get(f.kind) ?? 0) + 1);
        console.log(`${findings.length} findings in ${new Set(findings.map(f => f.source + ":" + f.line)).size} of ` +
            `${declarations.length} rows: ${[...kinds].map(([k, n]) => `${k} ${n}`).join(", ")}`);
    }
    // Fail through the exit code: a thrown error ends the process before a
    // long listing written to a pipe has drained.
    if (listed.length > 0) {
        console.error(`Correct the ${listed.length} audit rows above`);
        process.exitCode = 1;
    }
    for (const path of pendingAudits) assert.ok(audits.has(path), `No audit for pending header ${path}`);
}
// Columns that a finding reopens, by `source:line`.
const flags = new Map();
for (const f of findings) {
    const key = `${f.source}:${f.line}`;
    flags.set(key, (flags.get(key) ?? new Set()).add(findingColumn(f.kind)));
}
const auditIndex = "rust/audits/README.md";
assert.deepEqual([...audits.values()].map(a => a.file).sort(),
    readdirSync(file("rust/audits")).filter(f => f.endsWith(".tsv")).map(f => "rust/audits/" + f).sort(),
    "Register every declaration audit");
const reviews = reviewSummary(audits, flags);
const auditSection = section("<!-- audits:start -->", "<!-- audits:end -->") + "<!-- audits:end -->";
const auditTotalText = auditTotals(audits, flags);
parityText = parityText.replace(auditSection, auditTotalText);
if (process.argv[2] === "--write") {
    writeFileSync(file(auditIndex), reviews);
    writeFileSync(file("rust/PARITY.md"), parityText);
} else {
    assert.equal(read(auditIndex), reviews, "Refresh the declaration reviews with node rust/check-parity.mjs --write");
    assert.equal(auditSection, auditTotalText, "Refresh the audit totals with node rust/check-parity.mjs --write");
}
const counts = auditCounts(audits, flags);
if (process.argv[2] === "--open") console.log(openListing(audits, flags, process.argv[3]).join("\n"));
// Areas read Complete exactly when their headers have no open entry. Without
// src/ only the audited headers are known.
const auditedHeaders = full ? [...headerPaths.values()].flat().filter(p => /^src\/chrono/.test(p)) : [];
// The headers of the Bullet folder count with its folder audit.
for (const path of auditedHeaders) {
    if (path.startsWith(bulletFolder + "/") && !counts.headers.has(path)) counts.headers.set(path, counts.headers.get(bulletKey));
}
checkCompleteAreas(inventory, [...new Set([...auditedHeaders, ...audits.keys()].filter(p => p !== bulletKey))], counts);
const checkout = full && existsSync(file(".git"));
if (process.argv[2] === "--files") assert.ok(checkout, "--files requires a full Git checkout");
let files;
if (checkout) {
    const paths = execFileSync("git", ["ls-files", "-z", "--", "src/chrono*/**"], {
        cwd: root, encoding: "utf8", maxBuffer: 16 * 1024 * 1024,
    }).split("\0");
    // Each header of the Bullet folder without an audit of its own lists the folder audit.
    const byFile = new Map([...audits].filter(([path]) => path !== bulletKey));
    for (const path of paths) {
        if (path.startsWith(bulletFolder + "/") && path.endsWith(".h") && !byFile.has(path)) byFile.set(path, audits.get(bulletKey));
    }
    files = fileRows(paths, inventory, maps, byFile);
}
if (process.argv[2] === "--files") {
    process.stdout.write(csv(files, ["Source", "Priority", "Area status", "Track", "Work queue",
        "Mapped Rust modules", "Core and robot replays", "Declaration audit", "Reviewed declarations"]));
} else if (process.argv[2] === "--declarations") {
    process.stdout.write(csv(declarations, ["Source", "Line", "Declaration", "Rust", "JavaScript", "Evidence"]));
} else if (process.argv[2] === "--csv") {
    process.stdout.write(csv([...inventory].map(([area, { status, track, evidence, next }]) => {
        const [state, priority = ""] = status.split(" ");
        return [priority, state, track, area, evidence, next];
    }), ["Priority", "Status", "Track", "Area", "Rust evidence", "Next gap"]));
} else if (!process.exitCode && process.argv[2] !== "--open") {
    console.log(`Checked ${inventory.size} indexed areas and ${fixtures.size} paired reference fixtures. ` +
        `Mapped ${cppFiles.size} core files with ${samples} samples and ${robots.cppFiles.size} ` +
        `industrial robot files with ${robots.samples} samples. ` +
        `Checked ${declarations.length} declaration entries in ${audits.size} audits.`);
    const { total } = counts;
    console.log(`Audit entries: ${total.row.open} open, ${total.row.na} not applicable, ${total.row.closed} closed ` +
        `(${closedShare(total.row)} of the applicable closed). Closed of the applicable: Rust ${closedShare(total.rust)}, ` +
        `JavaScript ${closedShare(total.js)}, tests ${closedShare(total.tests)}.`);
}
if (process.argv[2] === "--list") {
    for (const [track, queue] of tracks) {
        console.log(`\n${track} (${queue.length})`);
        const rank = item => item.status.split(" ")[1] ?? "Z";
        queue.sort((a, b) => rank(a).localeCompare(rank(b)));
        for (const { area, status, next } of queue) console.log(`  [${status}] ${area} — ${next}`);
    }
}
