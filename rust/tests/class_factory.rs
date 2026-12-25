//! ChClassFactory.h: the class registry, the casting map by type and the archives that
//! create objects through the factory, against the compiled templates (class-factory.sh).
use chrono_rs::chrono_archive::{CastingMap, ClassFactory, ClassRegistration, MAX_CLASSES};
use chrono_rs::chrono_serialization::archive_in::{ArchiveIn, Source, MAX_DOCUMENT};
use chrono_rs::chrono_serialization::ascii::ArchiveOutAscii;
use chrono_rs::chrono_serialization::binary::LongWidth;
use chrono_rs::chrono_serialization::binary_out::ArchiveOutBinary;
use chrono_rs::chrono_serialization::json_out::ArchiveOutJson;
use chrono_rs::chrono_serialization::model::{
    Archive, ClassObject, NameValue, Pointer, Value, NVP_TRACK_OBJECT,
};
use chrono_rs::chrono_serialization::model_json::archive_from_value;
use chrono_rs::json::Value as Json;

const CSV: &str = include_str!("class-factory.csv");
const MODEL: &str = include_str!("class-factory.json");

/// The rows of one kind, without it, with `n` fields: the last holds the rest of the line.
fn rows(kind: &'static str, n: usize) -> impl Iterator<Item = Vec<&'static str>> {
    CSV.lines().filter_map(move |line| {
        let fields: Vec<_> = line
            .strip_prefix(kind)?
            .strip_prefix(',')?
            .splitn(n, ',')
            .collect();
        assert_eq!(fields.len(), n, "{line}");
        Some(fields)
    })
}

fn model() -> (Archive, Json) {
    let j = Json::parse(MODEL).unwrap();
    (archive_from_value(&j).unwrap().0, j)
}

fn index(j: &Json, table: &str, name: &str) -> usize {
    let i = j
        .get(table)
        .and_then(|t| t.get(name))
        .and_then(Json::as_i64);
    i.unwrap() as usize
}

/// The classes of the generator with the traits that the compiled templates report.
fn factory(j: &Json) -> ClassFactory {
    let mut factory = ClassFactory::new();
    for r in rows("class", 11) {
        let t: Vec<bool> = r[3..].iter().map(|f| *f == "1").collect();
        let class = ClassRegistration {
            name: r[0].into(),
            type_name: r[1].into(),
            version: r[2].parse().unwrap(),
            polymorphic: t[0],
            default_constructible: t[1],
            is_abstract: t[2],
            archive_in_constructor: t[3],
            archive_in: t[4],
            archive_out_constructor: t[5],
            archive_out: t[6],
            get_tag: t[7],
            object: index(j, "classes", r[0]),
        };
        assert_eq!(factory.register(class), Ok(None));
    }
    assert_eq!(factory.classes().len(), 8);
    factory
}

fn simple(name: &str, type_name: &str) -> ClassRegistration {
    let mut archive = Archive::default();
    archive.add(ClassObject::new(type_name, vec![]));
    ClassRegistration::named(&archive, 0, name).unwrap()
}

#[test]
fn registrations_match_the_compiled_registry() {
    let (archive, j) = model();
    let factory = factory(&j);
    for class in factory.classes() {
        // The registration that the object of the model gives by itself.
        let of = ClassRegistration::of(&archive, class.object).unwrap();
        assert_eq!(
            (&of.name, &of.type_name, of.version, of.get_tag),
            (&class.name, &class.type_name, class.version, class.get_tag)
        );
        assert_eq!(factory.class(&class.name), Some(class));
        assert_eq!(factory.class_of_type(&class.type_name), Some(class));
        assert_eq!(
            factory.class_tag_name(&class.type_name).unwrap(),
            class.name
        );
    }
    for r in rows("class", 11) {
        // new T, and T::ArchiveInConstructor when an archive is given.
        assert_eq!(factory.creator(r[0], false).is_ok(), r[4] == "1");
        let either = r[4] == "1" || r[6] == "1";
        assert_eq!(factory.creator(r[0], true).is_ok(), either);
    }
    assert_eq!(factory.class("square"), None);
    assert_eq!(factory.class_of_type("N6chrono4BothE"), None);
}

/// The compiled steps, then the types that are registered by default where they differ.
#[test]
fn registering_and_unregistering_follow_the_compiled_steps() {
    let mut compiled = ClassFactory::new();
    compiled.compiled_quirks = true;
    let mut default = ClassFactory::new();
    let mut done = -1;
    let mut differ = Vec::new();
    for r in rows("step", 8) {
        let step: i32 = r[0].parse().unwrap();
        if step != done {
            done = step;
            for f in [&mut compiled, &mut default] {
                match r[1] {
                    "register" => drop(f.register(simple(r[2], r[3])).unwrap()),
                    "unregister" => assert_eq!(f.unregister(r[2]).unwrap().type_name, r[3]),
                    _ => assert_eq!(f.classes().len(), 0),
                }
            }
        }
        let registered = r[6] == "1";
        if r[5] == "0" {
            for f in [&compiled, &default] {
                assert_eq!(f.is_registered(r[4]), registered, "{r:?}");
            }
        } else {
            assert_eq!(compiled.is_type_registered(r[4]), registered, "{r:?}");
            let tag = compiled.class_tag_name(r[4]).unwrap_or("");
            assert_eq!(tag, r[7], "{r:?}");
            let tag = default.class_tag_name(r[4]).unwrap_or("");
            assert_eq!(default.is_type_registered(r[4]), !tag.is_empty());
            if tag != r[7] {
                differ.push(format!("{step} {} {tag}", r[4]));
            }
        }
    }
    assert_eq!(done, 7);
    // Late1 is no longer registered once A names Late2, and Late3 keeps its name C.
    let late1 = (2..8).map(|k| format!("{k} N6chrono5Late1E "));
    let mut expected: Vec<String> = late1.collect();
    expected.insert(5, "6 N6chrono5Late3E C".into());
    assert_eq!(differ, expected);
    // The last class is gone: the factory works on, where C++ uses freed memory.
    assert_eq!(default, ClassFactory::new());
    assert_eq!(default.register(simple("A", "1A")), Ok(None));
    assert_eq!(default.class_tag_name("1A"), Ok("A"));
}

#[test]
fn unregistered_classes_are_errors_with_their_name() {
    let (archive, j) = model();
    let mut reader = ArchiveIn::json();
    reader.factory = factory(&j);
    let mut count = 0;
    for r in rows("refused", 3) {
        let expected = r[2].replace('~', "\n");
        let mut a = archive.clone();
        let error = match r[0] {
            "create" => reader.create_class(&mut a, r[1]).unwrap_err(),
            "archive_in_create" => reader
                .create_class_from(&mut a, r[1], Source::Json("{}"))
                .unwrap_err(),
            "archive_in" => reader
                .read_class(&mut a, r[1], 1, Source::Json("{}"))
                .unwrap_err(),
            "archive_out" => reader.factory.archive_out(r[1], &a.objects[1]).unwrap_err(),
            "archive_out_constructor" => reader
                .factory
                .archive_out_constructor(r[1], &a.objects[1])
                .unwrap_err(),
            "tag_name" => reader.factory.class_tag_name(r[1]).unwrap_err(),
            _ => panic!("{r:?}"),
        };
        assert_eq!(error, expected, "{r:?}");
        assert_eq!(a, archive);
        count += 1;
    }
    assert_eq!(count, 21);
    let before = reader.factory.clone();
    let error = reader.factory.unregister("NoSuchClass").unwrap_err();
    assert!(error.contains("name NoSuchClass."), "{error}");
    assert_eq!(reader.factory, before);
}

#[test]
fn registrations_have_limits() {
    let mut f = ClassFactory::new();
    for k in 0..MAX_CLASSES {
        f.register(simple(&format!("C{k}"), &format!("T{k}")))
            .unwrap();
    }
    let full = f.clone();
    assert!(f.register(simple("more", "more")).is_err());
    assert_eq!(f, full);
    // A name that is registered can be replaced in a full factory.
    let replaced = f.register(simple("C0", "other")).unwrap().unwrap();
    assert_eq!(replaced.type_name, "T0");
    assert!(!f.is_type_registered("T0") && f.is_type_registered("other"));

    let mut f = ClassFactory::new();
    f.register(simple(&"n".repeat(128), &"t".repeat(1024)))
        .unwrap();
    let before = f.clone();
    let mut both = simple("Both", "4Both");
    both.is_abstract = true;
    for bad in [
        simple(&"n".repeat(129), "t"),
        simple("n", &"t".repeat(1025)),
        simple("", "t"),
        simple("n", ""),
        simple("a b", "t"),
        simple("a\0", "t"),
        both,
    ] {
        assert!(f.register(bad).is_err());
        assert_eq!(f, before);
    }
    let mut archive = Archive::default();
    archive.add(ClassObject::new("t", vec![]));
    assert!(ClassRegistration::of(&archive, 0).is_err());
    assert!(ClassRegistration::of(&archive, 1).is_err());
    archive.objects[0].constructor_members = 1;
    assert!(archive.validate().is_err());
}

#[test]
fn a_class_writes_what_its_traits_name() {
    let mut archive = Archive::default();
    let member = |name| NameValue::new(name, Value::Int(1));
    archive.add(ClassObject::new("4Pair", vec![member("a"), member("b")]));
    archive.objects[0].constructor_members = 1;
    let object = &archive.objects[0];
    let mut class = ClassRegistration::named(&archive, 0, "Pair").unwrap();
    assert!(class.archive_out_constructor && class.archive_out);
    let mut factory = ClassFactory::new();
    factory.register(class.clone()).unwrap();
    let parameters = factory.archive_out_constructor("Pair", object).unwrap();
    assert_eq!(parameters, &object.members[..1]);
    assert_eq!(
        factory.archive_out("Pair", object).unwrap(),
        &object.members[1..]
    );
    // Without the functions the compiled registration writes nothing.
    (class.archive_out_constructor, class.archive_out) = (false, false);
    factory.register(class).unwrap();
    assert!(factory
        .archive_out_constructor("Pair", object)
        .unwrap()
        .is_empty());
    assert!(factory.archive_out("Pair", object).unwrap().is_empty());
}

#[test]
fn a_replaced_class_leaves_its_type_only_as_compiled() {
    for compiled_quirks in [false, true] {
        let mut factory = ClassFactory::new();
        factory.compiled_quirks = compiled_quirks;
        factory.register(simple("C", "T0")).unwrap();
        factory.register(simple("C", "T1")).unwrap();
        // The compiled map keeps the tag of the type that is gone.
        assert_eq!(
            factory.class_tag_name("T0").ok() == Some("C"),
            compiled_quirks
        );
        // No registration has that type.
        assert_eq!(factory.class_of_type("T0"), None);
        assert_eq!(factory.class_of_type("T1").unwrap().name, "C");
    }
}

/// The casting map with the registrations of the generator; those of Chrono are there.
fn casts() -> CastingMap {
    let mut map = CastingMap::default();
    for r in rows("upcast", 4) {
        if r[0].starts_with("Ch") {
            assert_eq!(map.class_name(r[1]), Some(r[0]));
            assert_eq!(map.class_name(r[3]), Some(r[2]));
            assert_eq!(map.path(r[0], r[2]).unwrap().len(), 2);
        }
        map.register_types(r[0], r[1], r[2], r[3]).unwrap();
    }
    map
}

#[test]
fn conversions_by_name_and_by_type_follow_the_compiled_map() {
    let map = casts();
    let mut count = 0;
    for r in rows("cast", 6) {
        let handle = std::rc::Rc::new(7);
        let result = match (r[1], r[3]) {
            ("0", "0") => map.convert(r[0], r[2], handle.clone()),
            ("0", _) => map.convert_to_type(r[0], r[2], handle.clone()),
            (_, "0") => map.convert_from_type(r[0], r[2], handle.clone()),
            _ => map.convert_types(r[0], r[2], handle.clone()),
        };
        // C++ returns the pointer unchanged, and no error, for a class that is no base.
        assert_eq!(result.is_ok(), r[4] == "1", "{r:?}");
        let returned = result.unwrap_or_else(|unchanged| unchanged);
        assert!(std::rc::Rc::ptr_eq(&returned, &handle));
        count += 1;
    }
    assert_eq!(count, 44);
}

#[test]
fn casting_registrations_by_type_are_checked() {
    // PairHash and EqualHash: both names of a pair count, not their joined text.
    let mut map = CastingMap::empty();
    map.register_types("a", "1a", "bc", "2bc").unwrap();
    assert!(map.convert("a", "bc", ()).is_ok());
    assert!(map.convert("bc", "a", ()).is_err() && map.convert("ab", "c", ()).is_err());
    map.register_types("ab", "2ab", "c", "1c").unwrap();
    assert_eq!(
        map.entries().collect::<Vec<_>>(),
        [("a", "bc"), ("ab", "c")]
    );
    assert_eq!(
        map.types().collect::<Vec<_>>(),
        [("1a", "a"), ("1c", "c"), ("2ab", "ab"), ("2bc", "bc")]
    );
    let (entries, types) = (map.entries().count(), map.types().count());
    let long = "t".repeat(129);
    for bad in [
        ["bc", "2bc", "a", "1a"],
        ["d", "", "e", "1e"],
        ["d", "1d", "e", &long],
        ["d d", "1d", "e", "1e"],
    ] {
        assert!(map.register_types(bad[0], bad[1], bad[2], bad[3]).is_none());
        assert_eq!(
            (map.entries().count(), map.types().count()),
            (entries, types)
        );
    }
    // 8192 types: the edges of repeated names take no room.
    let mut map = CastingMap::empty();
    for k in 0..4096 {
        map.register_types("d", &format!("d{k}"), "b", &format!("b{k}"))
            .unwrap();
    }
    assert!(map.register_types("d", "d0", "b", "more").is_none());
    assert_eq!((map.class_name("more"), map.types().count()), (None, 8192));
    map.register_types("d", "d0", "b", "b1").unwrap();
}

fn lines(kind: &'static str, case: &str) -> String {
    let mut text = String::new();
    for r in rows(kind, 3).filter(|r| r[0] == case) {
        text.push_str(r[2]);
        text.push('\n');
    }
    text
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(text: &str) -> Vec<u8> {
    (0..text.len() / 2)
        .map(|k| u8::from_str_radix(&text[2 * k..2 * k + 2], 16).unwrap())
        .collect()
}

/// JSON text, binary stream and ASCII text of the values.
fn write(archive: &Archive, values: &[NameValue]) -> (String, String, String) {
    let mut json = ArchiveOutJson::new(true);
    let mut binary = ArchiveOutBinary::new(LongWidth::Lp64);
    let mut ascii = ArchiveOutAscii::new();
    for v in values {
        json.write(archive, v).unwrap();
        binary.write(archive, v).unwrap();
        ascii.write(archive, v).unwrap();
    }
    (json.finish(), hex(binary.bytes()), ascii.text().to_owned())
}

#[test]
fn archives_are_written_through_the_factory_as_compiled() {
    let (archive, j) = model();
    let factory = factory(&j);
    let streams: Vec<_> = rows("binary", 2).collect();
    assert_eq!(streams.len(), 21);
    for stream in streams {
        let case = stream[0];
        let (name, call) = case.split_once('.').unwrap_or((case, ""));
        let written = index(&j, "written", name);
        let class = factory.class(name).unwrap();
        let pointer = [NameValue::new(
            "p",
            Value::Shared(Pointer::to(written, &class.type_name)),
        )];
        // The members of the class itself: ReadOnly has one that ArchiveOut never writes.
        let object = if name == "Holder" {
            written
        } else {
            class.object
        };
        let object = &archive.objects[object];
        let values = match call {
            "" => &pointer[..],
            "archive_out" => factory.archive_out(name, object).unwrap(),
            _ => factory.archive_out_constructor(name, object).unwrap(),
        };
        let (json, binary, ascii) = write(&archive, values);
        assert_eq!(json.trim_end(), lines("json", case).trim_end(), "{case}");
        assert_eq!(binary, stream[1], "{case}");
        assert_eq!(ascii, lines("ascii", case), "{case}");
    }
}

/// The numbers of an object as the generator prints them.
fn numbers(a: &Archive, object: usize) -> String {
    let o = &a.objects[object];
    let mut text = o.registered_name().to_owned();
    let mut pointers = Vec::new();
    for m in &o.members {
        match &m.value {
            Value::Int(i) => text += &format!(",{i}"),
            Value::Double(x) => text += &format!(",{x}"),
            Value::Object(i) => text += numbers(a, *i).strip_prefix("Disk").unwrap(),
            Value::Shared(p) | Value::Raw(p) => pointers.push(p.target),
            _ => {}
        }
    }
    if let [first, again] = pointers[..] {
        text += &format!(
            ",{},{}",
            i32::from(first == again),
            numbers(a, first.unwrap())
        );
    }
    text
}

#[test]
fn archives_are_read_through_the_factory_as_compiled() {
    let (archive, j) = model();
    let factory = factory(&j);
    let results: Vec<_> = rows("read", 2).collect();
    let mut count = [0; 2];
    for (input, result) in rows("input", 5).zip(&results) {
        assert_eq!(input[0], result[0]);
        let (call, name, bytes) = (input[1], input[2], unhex(input[4]));
        let source = if input[3] == "binary" {
            Source::Binary(&bytes, LongWidth::Lp64)
        } else {
            Source::Json(std::str::from_utf8(&bytes).unwrap())
        };
        let mut reader = match source {
            Source::Binary(..) => ArchiveIn::binary(),
            _ => ArchiveIn::json(),
        };
        reader.factory = factory.clone();
        let mut a = archive.clone();
        let class = factory.class(name).unwrap();
        let read = match call {
            "pointer" => {
                let mut p = NameValue::new("p", Value::Raw(Pointer::null(&class.type_name)));
                let read = match source {
                    Source::Binary(b, long) => {
                        reader.read_binary(&mut a, &mut p, b, long).map(drop)
                    }
                    Source::Json(t) => reader.read_json(&mut a, &mut p, t).map(drop),
                    Source::Xml(_) => unreachable!(),
                };
                read.map(|()| match p.value {
                    Value::Raw(p) => p.target.unwrap(),
                    _ => unreachable!(),
                })
            }
            "archive_in" => reader
                .read_class(&mut a, name, class.object, source)
                .map(|()| class.object),
            "archive_in_create" => reader.create_class_from(&mut a, name, source),
            _ => reader.create_class(&mut a, name),
        };
        match read {
            Ok(object) => {
                assert_eq!(
                    format!("ok,{}", numbers(&a, object)),
                    result[1],
                    "{input:?}"
                );
                // The objects that stand for the classes are copied, not changed.
                if call != "archive_in" {
                    assert_eq!(a.objects[..archive.objects.len()], archive.objects);
                }
                count[0] += 1;
            }
            Err(e) => {
                assert_eq!(e, result[1].replace('~', "\n"), "{input:?}");
                assert_eq!(a, archive);
                count[1] += 1;
            }
        }
    }
    assert_eq!((count, results.len()), ([16, 6], 22));
}

/// XML, an object in the document that is dropped for an external one, an object by value
/// of a class without ArchiveIn, and the limits of the documents.
#[test]
fn other_documents_and_limits_of_the_factory_functions() {
    let (archive, j) = model();
    let mut reader = ArchiveIn::xml();
    reader.factory = factory(&j);
    let mut a = archive.clone();
    let xml = Source::Xml("<radius>4.5</radius><id>2</id>");
    let disk = reader.create_class_from(&mut a, "Disk", xml).unwrap();
    assert_eq!(numbers(&a, disk), "Disk,4.5,1,0.25");
    assert_eq!(disk, archive.objects.len());

    let mut reader = ArchiveIn::json();
    reader.factory = factory(&j);
    reader.rebind_external_pointer(1, 5);
    let mut a = archive.clone();
    let shape = &reader.factory.class("Shape").unwrap().type_name;
    let mut p = NameValue::new("p", Value::Raw(Pointer::null(shape)));
    let text = "{\"p\":{\"_type\":\"Disk\",\"_object_ID\":5,\"_version_Disk\":0,\"_version_Shape\":0,\"radius\":1,\"id\":1,\"scale\":1}}";
    assert!(reader.read_json(&mut a, &mut p, text).unwrap());
    assert!(matches!(&p.value, Value::Raw(p) if p.target == Some(1)));
    assert_eq!(reader.counter_external_conflict_rebind(), 1);

    let mut a = archive.clone();
    let mut by_value = NameValue::new("w", Value::Object(5)).with_flags(NVP_TRACK_OBJECT);
    reader
        .read_json(&mut a, &mut by_value, "{\"w\":{\"_object_ID\":9,\"n\":99}}")
        .unwrap();
    assert_eq!(numbers(&a, 5), "WriteOnly,4");

    // Behind a pointer too: the class is created and keeps its members.
    let mut p = NameValue::new("w", Value::Raw(Pointer::null("N6chrono9WriteOnlyE")));
    let text = "{\"w\":{\"_type\":\"WriteOnly\",\"_object_ID\":10,\"n\":99}}";
    reader.read_json(&mut a, &mut p, text).unwrap();
    assert_eq!(numbers(&a, a.objects.len() - 1), "WriteOnly,4");

    let padded = |n: usize| format!("{{\"radius\":2{}}}", " ".repeat(n - 12));
    let mut a = archive.clone();
    let largest = padded(MAX_DOCUMENT);
    assert_eq!(largest.len(), MAX_DOCUMENT);
    reader
        .create_class_from(&mut a, "Disk", Source::Json(&largest))
        .unwrap();
    let after = a.clone();
    let over = padded(MAX_DOCUMENT + 1);
    assert_eq!(
        reader.create_class_from(&mut a, "Disk", Source::Json(&over)),
        Err("the document is over 1 MiB".into())
    );
    assert!(reader
        .read_class(&mut a, "Disk", 99, Source::Json("{}"))
        .is_err());
    // A document that fails after its first member leaves the object as it was.
    let partial = Source::Json("{\"_version_Square\":3,\"_version_Shape\":0,\"id\":77}");
    assert_eq!(
        reader.read_class(&mut a, "Square", 1, partial),
        Err("Cannot find 'side'".into())
    );
    assert_eq!(a, after);
}
