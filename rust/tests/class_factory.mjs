// The Wasm replay of class-factory.csv and class-factory.json (see class_factory.rs): the
// class registry, the casting map by type and the archives that create objects through
// the factory.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createArchiveRegistry, createClassFactory } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const csv = (await readFile(new URL("class-factory.csv", import.meta.url), "utf8")).trimEnd().split("\n");
const model = JSON.parse(await readFile(new URL("class-factory.json", import.meta.url), "utf8"));
// The rows of a kind with n fields: the last holds the rest of the line.
const rows = (kind, n) => csv.filter(l => l.startsWith(kind + ",")).map(l => {
    const f = l.split(",").slice(1);
    return [...f.slice(0, n - 1), f.slice(n - 1).join(",")];
});
const message = text => error => {
    assert.ok(error instanceof RangeError);
    assert.equal(error.message, text.replaceAll("~", "\n"));
    return true;
};

const TRAITS = ["polymorphic", "defaultConstructible", "isAbstract", "archiveInConstructor",
    "archiveIn", "archiveOutConstructor", "archiveOut", "getTag"];
const factory = await createClassFactory(module, model);
for (const [name, type, version, ...flags] of rows("class", 11)) {
    const traits = Object.fromEntries(TRAITS.map((t, k) => [t, flags[k] === "1"]));
    const object = model.classes[name];
    assert.equal(factory.register(object, traits), null);
    const expected = { name, type, version: Number(version), ...traits, object };
    assert.deepEqual(factory.getClass(name), expected);
    assert.deepEqual(factory.getClassOfType(type), expected);
    assert.equal(factory.classTagName(type), name);
    assert.ok(factory.isClassRegistered(name) && factory.isTypeRegistered(type));
}
const names = factory.names();
assert.deepEqual(names, Object.keys(model.classes).sort());
assert.equal(factory.getClass("square"), null);
assert.equal(factory.getClassOfType("N6chrono4BothE"), null);

// The compiled steps of registrations, and where the types differ by default.
const late = ["N6chrono5Late1E", "N6chrono5Late2E", "N6chrono5Late3E"];
const lateModel = { objects: late.map(type => ({ type, members: [] })), root: 0 };
const compiled = await createClassFactory(module, lateModel, { compiledQuirks: true });
const byDefault = await createClassFactory(module, lateModel);
let done = "", differ = [];
for (const [step, action, name, type, asked, isType, registered, tag] of rows("step", 8)) {
    if (step !== done) {
        done = step;
        for (const f of [compiled, byDefault]) {
            if (action === "register") f.register(late.indexOf(type), { name });
            if (action === "unregister") assert.equal(f.unregister(name).type, type);
        }
    }
    if (isType === "0") {
        for (const f of [compiled, byDefault]) assert.equal(f.isClassRegistered(asked), registered === "1");
        continue;
    }
    assert.equal(compiled.isTypeRegistered(asked), registered === "1");
    if (registered === "1") assert.equal(compiled.classTagName(asked), tag);
    const now = byDefault.isTypeRegistered(asked) ? byDefault.classTagName(asked) : "";
    if (now !== tag) differ.push(`${step} ${asked} ${now}`);
}
assert.equal(done, "7");
assert.deepEqual(differ.sort(), [2, 3, 4, 5, 6, 7].map(k => `${k} ${late[0]} `).concat(`6 ${late[2]} C`).sort());
assert.deepEqual(byDefault.names(), []);
byDefault.register(0, { name: "A" });
assert.equal(byDefault.classTagName(late[0]), "A");

// Refusals with the C++ exception texts.
const calls = {
    create: name => factory.create(name),
    archive_in_create: name => factory.createFrom(name, "{}"),
    archive_in: name => factory.archiveIn(name, 1, "{}"),
    archive_out: name => factory.archiveOut(name, 1),
    archive_out_constructor: name => factory.archiveOutConstructor(name, 1),
    tag_name: type => factory.classTagName(type),
};
const refused = rows("refused", 3);
for (const [call, name, text] of refused) assert.throws(() => calls[call](name), message(text));
assert.equal(refused.length, 21);
assert.throws(() => factory.unregister("NoSuchClass"), /with name NoSuchClass\./);
for (const bad of ["", "a b", "a\0", "n".repeat(129)])
    assert.throws(() => factory.register(1, { name: bad }), RangeError);
for (const object of [-1, 0.5, 11, null]) assert.throws(() => factory.register(object), RangeError);
assert.throws(() => factory.register(1, { archiveIn: 1 }), RangeError);
assert.throws(() => factory.register(1, { isAbstract: true }), /abstract/);
assert.throws(() => byDefault.register(1), /no registered name/);
assert.throws(() => factory.create("Square", "yaml"), RangeError);
assert.deepEqual(factory.names(), names);

// Archives written through the factory.
const lines = (kind, name) => rows(kind, 3).filter(r => r[0] === name).map(r => r[2] + "\n").join("");
const hex = data => Buffer.from(data).toString("hex");
const streams = rows("binary", 2);
assert.equal(streams.length, 21);
for (const [name, stream] of streams) {
    const [cls, call] = name.split(".");
    // The members of the class itself: ReadOnly has one that ArchiveOut never writes.
    const object = cls === "Holder" || !call ? model.written[cls] : model.classes[cls];
    const write = format => !call ? factory.write(object, format)
        : call === "archive_out" ? factory.archiveOut(cls, object, format) : factory.archiveOutConstructor(cls, object, format);
    assert.equal(write("json").trimEnd(), lines("json", name).trimEnd(), name);
    assert.equal(hex(write("binary")), stream, name);
    assert.equal(write("ascii"), lines("ascii", name), name);
}

// Archives read through the factory: the numbers of the object that is read. The archive of
// a Holder does not hold the radius of the Disk that it has by value.
const numbers = object => {
    const text = [object._type];
    for (const [key, value] of Object.entries(object)) {
        if (key.startsWith("_") || key === "first" || key === "again") continue;
        text.push(key === "disk" ? `2.5,${value.id},${value.scale}` : value);
    }
    if (object.first) text.push(Number(object.again._reference_ID === object.first._object_ID), numbers(object.first));
    return text.join(",");
};
const results = rows("read", 2), inputs = rows("input", 5);
assert.equal(inputs.length, 22);
let reads = 0;
inputs.forEach(([name, call, cls, format, data], k) => {
    assert.equal(name, results[k][0]);
    const raw = Uint8Array.from(Buffer.from(data, "hex"));
    const document = format === "binary" ? raw : new TextDecoder().decode(raw);
    const read = () => JSON.parse({
        pointer: () => factory.read(factory.getClass(cls).type, document),
        archive_in: () => factory.archiveIn(cls, model.classes[cls], document),
        archive_in_create: () => factory.createFrom(cls, document),
        create: () => factory.create(cls),
    }[call]());
    if (!results[k][1].startsWith("ok,")) return assert.throws(read, message(results[k][1]));
    assert.equal(`ok,${numbers(read().p)}`, results[k][1], name);
    reads++;
});
assert.equal(reads, 16);
// The objects of the factory did not change.
assert.equal(factory.create("Square"), factory.write(1));
assert.equal(JSON.parse(factory.createFrom("Disk", { xml: "<radius>4.5</radius>" })).p.radius, 4.5);
assert.throws(() => factory.read("N6chrono6SquareE", '{"p":{"_type":"Square","_reference_ID":0}}'), /null/);
assert.throws(() => factory.createFrom("Disk", 5), RangeError);

// The casting map by the pointer types.
const { casts } = await createArchiveRegistry(module);
for (const [from, fromType, to, toType] of rows("upcast", 4)) {
    if (from.startsWith("Ch")) {
        assert.equal(casts.className(fromType), from);
        assert.equal(casts.className(toType), to);
    }
    casts.registerTypes(from, fromType, to, toType);
}
let conversions = 0;
for (const [from, isFrom, to, isTo, base] of rows("cast", 6)) {
    const object = {}, key = (name, type) => type === "1" ? { type: name } : name;
    const convert = () => isFrom === "0" && isTo === "0" ? casts.convert(from, to, object)
        : casts.convertTypes(key(from, isFrom), key(to, isTo), object);
    if (base === "1") assert.equal(convert(), object);
    else assert.throws(convert, RangeError);
    conversions++;
}
assert.equal(conversions, 44);
assert.equal(casts.className("PN6chrono5Late1E"), null);
// Both names of a pair count, not their joined text.
casts.registerTypes("a", "1a", "bc", "2bc");
assert.throws(() => casts.convert("ab", "c", {}), RangeError);
assert.throws(() => casts.convert("bc", "a", {}), RangeError);
const printed = casts.print();
assert.throws(() => casts.registerTypes("Root", "PN6chrono4RootE", "Both", "PN6chrono4BothE"), RangeError);
assert.throws(() => casts.registerTypes("x", "", "y", "1y"), RangeError);
assert.throws(() => casts.registerTypes("x", "1x", "y"), RangeError);
assert.throws(() => casts.convertTypes("Both", "Root", {}), RangeError);
assert.equal(casts.print(), printed);

// Limits: 4096 classes, a model text of 1 MiB and one byte more, a document of 1 MiB; the
// largest calls of one instance stay below 96 MiB.
const { exports: wasm } = await WebAssembly.instantiate(module);
const put = text => {
    const data = new TextEncoder().encode(text);
    const offset = wasm.input_buffer(data.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, offset, data.length).set(data);
};
const run = input => {
    put(typeof input === "string" ? input : JSON.stringify(input));
    const size = wasm.class_factory_run();
    const text = new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.diagnostic_buffer() >>> 0, Math.abs(size)));
    if (size < 0) throw new RangeError(text);
    return text;
};
const member = JSON.stringify({ name: "x", kind: "int", value: 1 });
const open = size => {
    const head = '{"op":"open","model":{"root":0,"objects":[{"type":"1M","registered":"M","members":[';
    const tail = "]}]}}";
    const n = Math.floor((size - head.length - tail.length + 1) / (member.length + 1));
    const text = head + Array(n).fill(member).join() + tail;
    return text + " ".repeat(size - text.length);
};
run(open(1 << 20));
for (let k = 0; k < 4096; k++) run({ op: "register", object: 0, name: `C${k}` });
assert.throws(() => run({ op: "register", object: 0, name: "more" }), /at most 4096/);
assert.equal(JSON.parse(run({ op: "names" })).length, 4096);
assert.throws(() => run(open((1 << 20) + 1)), /over 1 MiB/);
assert.equal(JSON.parse(run({ op: "names" })).length, 4096);
run({ op: "register", object: 0, name: "C0" });
const document = size => '{"x":2' + " ".repeat(size - 7) + "}";
const large = JSON.parse(run({ op: "archiveIn", object: 0, name: "C0", document: document(1 << 20), format: "json" }));
assert.equal(large.p.x, 2);
assert.throws(() => run({ op: "archiveIn", object: 0, name: "C0", document: document((1 << 20) + 1), format: "json" }), /over 1 MiB/);
for (const bad of ["", "{", "[]", '{"op":"none"}', '{"op":"class"}']) assert.throws(() => run(bad), RangeError);
const memory = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
console.log(`class-factory: 8 classes, 21 archives in 3 formats, ${reads} reads, ${inputs.length - reads + refused.length} refusals, ${conversions} conversions; ${memory} MiB`);
