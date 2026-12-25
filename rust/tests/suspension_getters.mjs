// Replay suspension-getters.csv through WebAssembly: suspensionGetter answers every data getter of the 23 JSON
// suspension classes by its C++ name. The native replay is suspension_getters.rs; the tolerances are the same.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Tolerances (relative, at least 1 absolute), declared before the comparison.
const tol = { number: 1e-12, functor: 1e-9 };
const FORCE_SAMPLES = [[-0.05, -0.5], [0, 0], [0.05, 0.7], [0.15, 1.5], [-0.2, -2], [0.3, 3], [0.6, 0.2]];
const TORQUE_SAMPLES = [[-0.2, -1], [0, 0], [0.1, 0.5], [0.3, 2]];
const FILES = [
    "generic/suspension/RigidSuspension.json", "generic/suspension/RigidPinnedAxle.json",
    "citybus/suspension/CityBus_LeafspringAxle.json", "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json", "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json", "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
    "generic/suspension/DeDionAxle.json", "generic/suspension/ToeBarDeDionAxle.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json", "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json", "gclass/suspension/G500_FrontAxle.json",
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json", "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "generic/suspension/SolidAxle.json", "generic/suspension/HendricksonPRIMAXX.json",
    "generic/suspension/DoubleWishbone.json", "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json", "generic/suspension/MacPhersonStrut.json",
    "generic/suspension/MultiLink.json", "generic/suspension/ThreeLinkIRS.json",
    "generic/suspension/SemiTrailingArm.json", "gator/json/Gator_SingleWishboneFront.json",
];
const read = name => readFile(new URL("../../data/vehicle/" + name, import.meta.url), "utf8");
// The variants of suspension-getters-variants.tsv (cases 26 and up), as the generator builds them: the source file with
// each (old, new) row applied in turn to the first occurrence of old.
const variants = new Map();
for (const line of (await readFile(new URL("suspension-getters-variants.tsv", import.meta.url), "utf8")).trimEnd()
    .split("\n")) {
    const [name, source, old, nu] = line.split("\t");
    if (!variants.has(name)) variants.set(name, await read(source));
    const text = variants.get(name);
    assert.ok(text.includes(old), `variant ${name}: text not found: ${old}`);
    variants.set(name, text.replace(old, () => nu));
}
const CASES = [...FILES, ...variants.keys()];
const texts = [...await Promise.all(FILES.map(read)), ...variants.values()];
const rows = (await readFile(new URL("suspension-getters.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const handles = [];
for (const [i, text] of texts.entries()) {
    const chassis = system.world.addBody({ mass: 2000, position: [10 * i, 0, 0], fixed: true });
    // The C++ CSV holds what the compiled readers store (SAELeafspringAxle.cpp:167-168).
    handles.push(system.addSuspension(chassis, text, [0, 0, 0], [0, 0], undefined, { compiledQuirks: true }).handle);
}
// The reduced double wishbone reports one spring rest length for its single spring-damper.
const reduced = new Set(texts.flatMap((t, i) => /"Template":\s*"DoubleWishboneReduced"/.test(t) ? [i] : []));
const worst = { number: 0, functor: 0 };
function close(a, b, kind, what) {
    const e = Math.abs(a - b) / Math.max(Math.abs(b), 1);
    assert.ok(e <= tol[kind], `${what}: ${a} vs ${b}`);
    worst[kind] = Math.max(worst[kind], e);
}
for (const [caseText, name, ...values] of rows) {
    const c = Number(caseText);
    const what = `${CASES[c]} ${name}`;
    const nums = values.filter(v => v !== "none").map(Number);
    if (name.endsWith("ForceFunctor") || name.endsWith("ForceCallback")) {
        const element = reduced.has(c) ? "Spring" : name.slice(3).replace(/Force(Functor|Callback)$/, "");
        const rest = Number(rows.find(r => r[0] === caseText && r[1] === `get${element}RestLength`)[2]);
        const got = system.suspensionGetter(handles[c], name, FORCE_SAMPLES.map(([dx, v]) => [rest + dx, v]));
        got.forEach((v, k) => close(v, nums[k], "functor", what));
    } else if (name.includes("TorqueFunctor")) {
        system.suspensionGetter(handles[c], name, TORQUE_SAMPLES).forEach((v, k) => close(v, nums[k], "functor", what));
    } else if (name.endsWith("BushingData")) {
        const got = system.suspensionGetter(handles[c], name);
        if (values[0] === "none") assert.equal(got, null, what);
        else {
            assert.equal(Object.values(got).length, nums.length, what);
            Object.values(got).forEach((v, k) => close(v, nums[k], "number", what));
        }
    } else {
        const got = system.suspensionGetter(handles[c], name);
        if (typeof got === "boolean") assert.equal(Number(got), nums[0], what);
        else [got].flat().forEach((v, k) => close(v, nums[k], "number", what));
        assert.equal([got].flat().length, nums.length, what);
    }
}
assert.equal(Number(rows.at(-1)[0]) + 1, CASES.length, "every case answered");
// Rejections: an unknown name, a name the class does not declare, a non-finite sample, an unknown handle.
assert.throws(() => system.suspensionGetter(handles[18], "getAxleTubeMass"));
assert.throws(() => system.suspensionGetter(handles[18], ""));
assert.throws(() => system.suspensionGetter(handles[18], "getSpringForceFunctor", [[NaN, 0]]));
assert.throws(() => system.suspensionGetter(63, "getSpindleMass"));
// "Leafspring Bushing Data" of the SAE axles: by default the data of the leaf spring joints, with the compiled quirks the
// shackle data that SAELeafspringAxle.cpp:167-168 and SAEToeBarLeafspringAxle.cpp:208-209 store.
{
    const names = ["getShackleBushingData", "getLeafspringBushingData"];
    let read = 0;
    for (const [i, text] of texts.entries()) {
        if (!/"Template":\s*"SAE/.test(text) || !text.includes("Leafspring Bushing Data")) continue;
        read++;
        const s = await createShaftCoupledSystem(module, [0, 0, 0]);
        const chassis = s.world.addBody({ mass: 2000, position: [0, 0, 0], fixed: true });
        const add = options => {
            const { handle } = s.addSuspension(chassis, text, [0, 0, 0], [0, 0], undefined, options);
            return names.map(name => s.suspensionGetter(handle, name));
        };
        const [shackle, leaf] = add();
        const [compiledShackle, compiledLeaf] = add({ compiledQuirks: true });
        assert.ok(leaf !== null, CASES[i]);
        assert.deepEqual(compiledShackle, leaf);
        assert.equal(compiledLeaf, null);
        assert.notDeepEqual(shackle, leaf);
        // Rejected calls leave the bodies as they were.
        const states = () => {
            const all = [];
            while (true) try { all.push(s.world.state(all.length)); } catch { return all; }
        };
        const before = states();
        for (const [location, spin, link, options] of [
            [[0, 0, NaN], [0, 0], undefined, { compiledQuirks: true }],
            [[0, 0, 0], [Infinity, 0], undefined, { compiledQuirks: true }],
            [[0, 0, 0], [0, 0], 1e6, { compiledQuirks: true }],
            [[0, 0, 0], [0, 0], undefined, { compiledQuirks: 1 }],
            [[0, 0, 0], [0, 0], undefined, { compiledQuirks: true, subchassis: [1, 2] }],
        ]) {
            assert.throws(() => s.addSuspension(chassis, text, location, spin, link, options));
            assert.deepEqual(states(), before);
        }
        const damaged = text.replace('"Leafspring Bushing Data"', '"Leafspring Bushing Data": 1, "Unused"');
        assert.throws(() => s.addSuspension(chassis, damaged, [0, 0, 0], [0, 0], undefined, { compiledQuirks: true }));
        assert.deepEqual(states(), before);
        while (true) {
            try { add({ compiledQuirks: true }); } catch { break; }
            assert.ok(states().length < 1e4);
        }
        assert.throws(() => s.suspensionGetter(64, "getSpindleMass"));
        assert.ok(s.suspensionGetter(63, "getSpindleMass") > 0);
    }
    assert.equal(read, 2);
}
const raw = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(raw.suspension_add_compiled(0, 0, 0, 0, 0, 0, -1), -1);
assert.equal(raw.suspension_add_compiled(4294967295, NaN, 0, 0, 0, 0, -2), -1);
assert.equal(raw.suspension_getter(0, 0, 0), 0);
assert.equal(raw.suspension_getter(4294967295, Infinity, 0), 0);
console.log(`suspension getters ${rows.length} rows: values ${worst.number.toExponential(2)}, functors ${worst.functor.toExponential(2)}`);
