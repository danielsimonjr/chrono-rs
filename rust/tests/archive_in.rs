//! ChArchiveIn, ChArchiveInJSON and ChArchiveInXML over the archive model against
//! src/tests/rust/archive-in.sh: each document read into the default-constructed object
//! of archive-in.json gives the ChArchiveOutASCII lines, the rejection text and the
//! reader state of the compiled classes. Exact: every line and message is text.

use chrono_rs::chrono_serialization::archive_in::{ArchiveIn, MAX_DOCUMENT};
use chrono_rs::chrono_serialization::ascii::ArchiveOutAscii;
use chrono_rs::chrono_serialization::binary::LongWidth;
use chrono_rs::chrono_serialization::model::*;
use chrono_rs::chrono_serialization::model_json::archive_from_value;
use chrono_rs::json::Value as Json;
use std::collections::HashMap;

const CSV: &str = include_str!("archive-in.csv");
const XML: &str = include_str!("archive-in-xml.csv");
const BINARY: &str = include_str!("archive-in-binary.csv");
const MODEL: &str = include_str!("archive-in.json");

/// The cases of the reference, in order.
struct Case {
    name: String,
    doc: String,
    tolerate: bool,
    versions: bool,
    cluster: bool,
    rebind: bool,
    externals: Vec<(u64, String)>,
    result: Vec<String>,
    reject: Option<String>,
    state: Vec<String>,
}

/// A document text of archive-in-xml.csv: `\\` is a backslash, `\n` a line feed, `\r` a
/// carriage return and `\0` a NUL.
fn unescape(text: &str) -> String {
    let mut out = String::new();
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        out.push(match c {
            '\\' => match chars.next() {
                Some('n') => '\n',
                Some('r') => '\r',
                Some('0') => '\0',
                _ => '\\',
            },
            c => c,
        });
    }
    out
}

/// The cases of archive-in-xml.csv: changes of the base document and of its lines.
fn xml_cases() -> Vec<Case> {
    let mut base = String::new();
    let mut csv = String::new();
    let mut docs = Vec::new();
    let mut lines: HashMap<&str, usize> = HashMap::new();
    for line in XML.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let (name, value) = rest.split_once(',').unwrap_or((rest, ""));
        match kind {
            "base" => base = unescape(rest),
            "lines" => {
                lines.insert(name, value.parse().unwrap());
            }
            "doc" => {
                let f: Vec<&str> = value.splitn(3, ',').collect();
                let (at, count): (usize, usize) = (f[0].parse().unwrap(), f[1].parse().unwrap());
                let mut doc = base.clone();
                doc.replace_range(at..at + count, &unescape(f[2]));
                docs.push(doc);
                csv.push_str(&format!("doc,{name},\n"));
            }
            "result" => {}
            _ => csv.push_str(&format!("{line}\n")),
        }
    }
    let mut out = parse(&csv);
    let mut changed: HashMap<&str, HashMap<usize, &str>> = HashMap::new();
    for line in XML.lines().filter_map(|l| l.strip_prefix("result,")) {
        let f: Vec<&str> = line.splitn(3, ',').collect();
        let row = changed.entry(f[0]).or_default();
        row.insert(f[1].parse().unwrap(), f[2]);
    }
    let none = HashMap::new();
    for (c, doc) in out.iter_mut().zip(docs) {
        c.doc = doc;
        let own = changed.get(c.name.as_str()).unwrap_or(&none);
        c.result = (0..lines.get(c.name.as_str()).copied().unwrap_or(0))
            .map(|k| (*own.get(&k).unwrap_or_else(|| &changed["base"][&k])).to_owned())
            .collect();
    }
    out
}

fn cases() -> Vec<Case> {
    parse(CSV)
}

fn parse(csv: &str) -> Vec<Case> {
    let mut out: Vec<Case> = Vec::new();
    let mut index: HashMap<String, usize> = HashMap::new();
    for line in csv.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        if kind == "binary" {
            continue;
        }
        let (name, rest) = rest.split_once(',').unwrap_or((rest, ""));
        if kind == "doc" {
            index.insert(name.to_owned(), out.len());
            out.push(Case {
                name: name.to_owned(),
                doc: rest.replace('\t', ","),
                tolerate: false,
                versions: true,
                cluster: true,
                rebind: true,
                externals: Vec::new(),
                result: Vec::new(),
                reject: None,
                state: Vec::new(),
            });
            continue;
        }
        let c = &mut out[index[name]];
        match kind {
            "set" => {
                let f: Vec<&str> = rest.splitn(5, ',').collect();
                (c.tolerate, c.versions, c.cluster, c.rebind) =
                    (f[0] == "1", f[1] == "1", f[2] == "1", f[3] == "1");
                c.externals = f[4]
                    .split(';')
                    .filter(|e| !e.is_empty())
                    .map(|e| {
                        let (id, label) = e.split_once('=').unwrap();
                        (id.parse().unwrap(), label.to_owned())
                    })
                    .collect();
            }
            "result" => {
                let (k, text) = rest.split_once(',').unwrap();
                assert_eq!(k.parse::<usize>().unwrap(), c.result.len());
                c.result.push(text.to_owned());
            }
            "reject" => c.reject = Some(rest.to_owned()),
            "state" => c.state = rest.split(',').map(str::to_owned).collect(),
            _ => panic!("unknown row {line}"),
        }
    }
    out
}

/// The model, its root, and a reader with the templates and the external objects of
/// the case.
fn setup(c: &Case) -> (Archive, usize, ArchiveIn) {
    setup_reader(c, ArchiveIn::json())
}

fn setup_reader(c: &Case, mut reader: ArchiveIn) -> (Archive, usize, ArchiveIn) {
    let j = Json::parse(MODEL).unwrap();
    let (archive, root) = archive_from_value(&j).unwrap();
    let templates: Vec<usize> = j
        .get("templates")
        .and_then(Json::as_array)
        .unwrap()
        .iter()
        .map(|t| t.as_i64().unwrap() as usize)
        .collect();
    reader.set_templates(&archive, &templates).unwrap();
    let tried = reader.try_tolerate_missing_tokens(c.tolerate);
    assert_eq!(tried, c.tolerate);
    reader.use_versions = c.versions;
    reader.cluster_class_versions = c.cluster;
    reader.set_on_external_conflict_rebind(c.rebind);
    let externals = j.get("externals").unwrap();
    for (id, label) in &c.externals {
        let object = externals.get(label).and_then(Json::as_i64).unwrap() as usize;
        reader.rebind_external_shared(object, *id, "");
    }
    (archive, root, reader)
}

fn dump(archive: &Archive, root: usize) -> Vec<String> {
    let mut out = ArchiveOutAscii::new();
    out.write(archive, &NameValue::new("root", Value::Object(root)))
        .unwrap();
    out.text().lines().map(str::to_owned).collect()
}

#[test]
fn documents_read_as_the_compiled_chachivein_json_reads_them() {
    let all = cases();
    assert_eq!(all.len(), 120);
    let counts = compare(&all, ArchiveIn::json, ArchiveIn::read_json);
    assert_eq!(counts, (59, 61));
}

/// ChArchiveInXML: the texts that each scalar type takes, the markup of rapidxml, the
/// attributes of pointers, and the messages of every refusal.
#[test]
fn documents_read_as_the_compiled_charchivein_xml_reads_them() {
    let all = xml_cases();
    assert_eq!(all.len(), 552);
    let counts = compare(&all, ArchiveIn::xml, ArchiveIn::read_xml);
    assert_eq!(counts, (290, 262));
}

fn unhex(text: &str) -> Vec<u8> {
    (0..text.len() / 2)
        .map(|k| u8::from_str_radix(&text[2 * k..2 * k + 2], 16).unwrap())
        .collect()
}

fn read_hex(
    reader: &mut ArchiveIn,
    archive: &mut Archive,
    value: &mut NameValue,
    doc: &str,
) -> Result<bool, String> {
    let bytes = unhex(doc);
    let used = reader.read_binary(archive, value, &bytes, LongWidth::Lp64)?;
    // Only the case "trailing" has bytes after the value.
    assert!(used == bytes.len() || bytes[used..] == *b"tail");
    Ok(true)
}

/// ChArchiveInBinary: the pointer tags, the IDs and the messages of the refusals. The
/// damaged streams, which the compiled reader takes, runs out of memory on or crashes
/// on, are refused with the model unchanged.
#[test]
fn streams_read_as_the_compiled_charchivein_binary_reads_them() {
    let (outcomes, rows): (Vec<&str>, Vec<&str>) =
        BINARY.lines().partition(|l| l.starts_with("damaged,"));
    let outcomes: HashMap<&str, &str> = outcomes
        .iter()
        .map(|l| l[8..].split_once(',').unwrap())
        .collect();
    let (damaged, sound): (Vec<Case>, Vec<Case>) = parse(&rows.join("\n"))
        .into_iter()
        .partition(|c| outcomes.contains_key(c.name.as_str()));
    let counts = compare(&sound, ArchiveIn::binary, read_hex);
    assert_eq!(counts, (10, 4));
    // Case, what the compiled reader does, and the message here.
    let messages = [
        ("ends-in-number", "taken", "Invalid number after 'f'"),
        ("ends-in-size", "std::bad_alloc", "Invalid string after 's'"),
        (
            "tag-unknown",
            "signal 11",
            "Invalid pointer tag after 'nul'",
        ),
        ("bool-two", "taken", "Invalid true/false flag after 'b'"),
        (
            "string-huge",
            "basic_string::_M_replace_aux",
            "Invalid string after 's'",
        ),
        (
            "class-derived",
            "std::bad_alloc",
            "Invalid string after 's'",
        ),
        (
            "class-unknown",
            "std::bad_alloc",
            "Invalid string after 's'",
        ),
    ];
    assert_eq!(damaged.len(), messages.len());
    for (c, (name, outcome, message)) in damaged.iter().zip(messages) {
        assert_eq!((c.name.as_str(), outcomes[name]), (name, outcome));
        let (mut archive, root, mut reader) = setup_reader(c, ArchiveIn::binary());
        let mut value = NameValue::new("root", Value::Object(root));
        let result = read_hex(&mut reader, &mut archive, &mut value, &c.doc);
        assert_eq!(result, Err(message.into()), "{name}");
        assert_eq!(archive, setup(c).0, "{name}");
    }
    // Every shorter stream is refused, and the largest stream is 1 MiB.
    let base = unhex(&sound[0].doc);
    for n in 0..base.len() {
        let (mut archive, root, mut reader) = setup_reader(&sound[0], ArchiveIn::binary());
        let mut value = NameValue::new("root", Value::Object(root));
        let long = LongWidth::Lp64;
        assert!(reader
            .read_binary(&mut archive, &mut value, &base[..n], long)
            .is_err());
    }
    let mut padded = base.clone();
    for (n, ok) in [(MAX_DOCUMENT, true), (MAX_DOCUMENT + 1, false)] {
        padded.resize(n, 0);
        let (mut archive, root, mut reader) = setup_reader(&sound[0], ArchiveIn::binary());
        let mut value = NameValue::new("root", Value::Object(root));
        let read = reader.read_binary(&mut archive, &mut value, &padded, LongWidth::Lp64);
        assert_eq!(read.is_ok(), ok);
        assert!(!ok || read == Ok(base.len()));
    }
}

type Read = fn(&mut ArchiveIn, &mut Archive, &mut NameValue, &str) -> Result<bool, String>;

/// Read every case; the counts of documents read and refused.
fn compare(all: &[Case], new: fn() -> ArchiveIn, read: Read) -> (usize, usize) {
    let (mut reads, mut rejects) = (0, 0);
    for c in all {
        let (mut archive, root, mut reader) = setup_reader(c, new());
        let mut value = NameValue::new("root", Value::Object(root));
        let result = read(&mut reader, &mut archive, &mut value, &c.doc);
        match (&c.reject, result) {
            (None, Ok(_)) => {
                reads += 1;
                assert_eq!(dump(&archive, root), c.result, "{}", c.name);
                let s = &c.state;
                assert_eq!(
                    s[0],
                    (reader.can_tolerate_missing_tokens() as u8).to_string()
                );
                assert_eq!(s[2], (reader.tolerate_missing_tokens() as u8).to_string());
                assert_eq!(
                    s[3],
                    reader.counter_external_conflict_rebind().to_string(),
                    "{}",
                    c.name
                );
                // Clustered versions; the reference prints "?" when missing tokens are
                // tolerated, since a missing token records an indeterminate int there (None
                // here).
                let expected: HashMap<&str, Option<i32>> = s[4]
                    .split(';')
                    .filter(|e| !e.is_empty())
                    .map(|e| {
                        let (k, v) = e.split_once('=').unwrap();
                        (k, v.parse().ok())
                    })
                    .collect();
                let got = reader.class_versions();
                assert_eq!(got.len(), expected.len(), "{}", c.name);
                for (class, version) in got {
                    let want = expected[class.as_str()];
                    if want.is_some() {
                        assert_eq!(want, *version, "{} {class}", c.name);
                    }
                }
            }
            (Some(message), Err(e)) => {
                rejects += 1;
                // The syntax error of the compiled reader quotes the text and names the
                // RapidJSON error code.
                if c.name != "syntax" {
                    assert_eq!(&e.replace('\n', " "), message, "{}", c.name);
                }
                // A refused read leaves the model and the reader as they were.
                let (fresh, _, _) = setup(c);
                assert_eq!(archive, fresh, "{}", c.name);
                assert_eq!(reader.counter_external_conflict_rebind(), 0);
                assert!(reader.class_versions().is_empty());
            }
            (expected, got) => panic!("{}: expected {expected:?}, got {got:?}", c.name),
        }
    }
    (reads, rejects)
}

/// The limits of an XML document, and the string that a model cannot hold.
#[test]
fn xml_documents_have_limits() {
    let read = |doc: &str| {
        let mut archive = Archive::default();
        let list = Value::list("v", vec![]);
        let root = archive.add(ClassObject::new(
            "E",
            vec![
                NameValue::new("s", Value::Text("old".into())),
                NameValue::new("v", list),
            ],
        ));
        if let Value::Container(c) = &mut archive.objects[root].members[1].value {
            c.item = Some(Box::new(Value::Int(0)));
        }
        let mut value = NameValue::new("e", Value::Object(root));
        let mut reader = ArchiveIn::xml();
        reader.try_tolerate_missing_tokens(true);
        reader
            .read_xml(&mut archive, &mut value, doc)
            .map(|_| archive.objects[root].members.clone())
    };
    let refused = Err("Invalid string after 's'".into());
    assert_eq!(read("<e><s>&#xD800;</s></e>"), refused);
    let padded = |n: usize| format!("<e/>{}", " ".repeat(n - 4));
    assert!(read(&padded(MAX_DOCUMENT)).is_ok());
    assert_eq!(
        read(&padded(MAX_DOCUMENT + 1)),
        Err("the document is over 1 MiB".into())
    );
    // The items of a long container are found by name in linear time, in any order.
    let n = 50_000;
    let items: String = (0..n).rev().map(|k| format!("<{k}>{k}</{k}>")).collect();
    let members = read(&format!("<e><v>{items}</v></e>")).unwrap();
    let Value::Container(c) = &members[1].value else {
        panic!("not a container")
    };
    assert!(c.items.iter().cloned().eq((0..n).map(Value::Int)));
    assert_eq!(c.items.len(), n as usize);
}

/// The first of repeated names counts in a large level too, and a tolerated missing item
/// is an empty container also when the item before the read stands for it.
#[test]
fn large_levels_and_missing_items() {
    let mut archive = Archive::default();
    let inner = Value::list("v", vec![Value::Int(4)]);
    let list = NameValue::new("v", Value::list("w", vec![inner]));
    let root = archive.add(ClassObject::new(
        "E",
        vec![NameValue::new("n", Value::Int(0)), list],
    ));
    let mut value = NameValue::new("e", Value::Object(root));
    let filler: String = (0..40).map(|k| format!("\"k{k}\":0,")).collect();
    let doc = format!("{{\"e\":{{{filler}\"n\":1,\"n\":2,\"v\":[]}}}}");
    let mut json = ArchiveIn::json();
    let mut copy = archive.clone();
    assert_eq!(json.read_json(&mut copy, &mut value, &doc), Ok(true));
    assert_eq!(copy.objects[root].members[0].value, Value::Int(1));
    let mut xml = ArchiveIn::xml();
    xml.try_tolerate_missing_tokens(true);
    let doc = "<e><v><x/></v></e>";
    assert_eq!(xml.read_xml(&mut archive, &mut value, doc), Ok(true));
    let empty = Value::list("v", vec![]);
    assert_eq!(
        archive.objects[root].members[1].value,
        Value::list("w", vec![empty])
    );
}

#[test]
fn reader_state_maps_and_limits() {
    let all = cases();
    let base = all.iter().find(|c| c.name == "base").unwrap();
    // ChArchiveInBinary cannot tolerate missing tokens; TryTolerateMissingTokens keeps false.
    let binary_row = CSV.lines().find(|l| l.starts_with("binary,")).unwrap();
    let mut bin = ArchiveIn::binary();
    assert_eq!(
        (bin.can_tolerate_missing_tokens() as u8).to_string(),
        binary_row[7..]
    );
    assert!(!bin.try_tolerate_missing_tokens(true) && !bin.tolerate_missing_tokens());
    let mut json = ArchiveIn::json();
    assert!(json.try_tolerate_missing_tokens(true) && json.tolerate_missing_tokens());
    assert!(!json.try_tolerate_missing_tokens(false));

    // The pointer maps after the base document: shared objects with the class names read,
    // and the external pointer rebound before the read.
    let (mut archive, root, mut reader) = setup(base);
    reader.rebind_external_pointer(4, 900);
    assert_eq!(reader.external_pointers().get(&900), Some(&4));
    let mut value = NameValue::new("root", Value::Object(root));
    assert!(reader
        .read_json(&mut archive, &mut value, &base.doc)
        .unwrap());
    let shared = reader.shared_pointers();
    let mut names: Vec<&str> = shared.values().map(String::as_str).collect();
    names.sort_unstable();
    // leafA, leafB, the Plain (no _type: not polymorphic), polyB, and extR rebound with "".
    assert_eq!(names, ["", "", "Leaf", "Leaf", "LeafB"]);
    assert_eq!(reader.class_versions().get("LeafB"), Some(&Some(3)));
    // sp refers to leafA, the first object of leafs; ext binds the external object 3.
    let members = &archive.objects[root].members;
    let pointer = |name: &str| match &members.iter().find(|m| m.name == name).unwrap().value {
        Value::Shared(p) | Value::Raw(p) => p.clone(),
        v => panic!("{v:?}"),
    };
    let leafs = match &members.iter().find(|m| m.name == "leafs").unwrap().value {
        Value::Container(c) => c.items.clone(),
        v => panic!("{v:?}"),
    };
    assert_eq!(leafs[0], Value::Shared(pointer("sp")));
    assert_eq!(
        (pointer("ext").target, pointer("ext").static_type.as_str()),
        (Some(3), "4Leaf")
    );
    assert_eq!(pointer("nul").target, None);
    assert!(
        reader.on_external_conflict_rebind && reader.use_versions && reader.cluster_class_versions
    );
    // A second read into the same reader: every object ID of the document is now known.
    let (mut again, root2, _) = setup(base);
    let mut value = NameValue::new("root", Value::Object(root2));
    assert_eq!(
        reader.read_json(&mut again, &mut value, &base.doc),
        Err("Expected to create a new object from pointer, but was already created.".into())
    );

    // A document level given directly, and the refusals that bind before the read.
    let (mut archive, root, mut reader) = setup(base);
    let level = Json::parse(&base.doc).unwrap();
    let mut value = NameValue::new("root", Value::Object(root));
    assert!(reader.read(&mut archive, &mut value, &level).unwrap());
    let before = archive.clone();
    let long = format!(
        "{{\"root\":{{}}}}{}",
        " ".repeat(chrono_rs::chrono_serialization::archive_in::MAX_DOCUMENT)
    );
    assert_eq!(
        reader.read_json(&mut archive, &mut value, &long),
        Err("the document is over 1 MiB".into())
    );
    let mut larger = archive.clone();
    let last = larger.add(archive.objects[0].clone());
    assert!(reader.set_templates(&archive, &[last]).is_err());
    reader.set_templates(&larger, &[last]).unwrap();
    assert!(reader.read(&mut archive, &mut value, &level).is_err());
    assert_eq!(archive, before);

    // The deepest object is at the depth of the model: a chain of pointers, whose stream
    // has no other limit.
    let chain = |links: usize| {
        let mut archive = Archive::default();
        let next = NameValue::new("n", Value::Shared(Pointer::null("1M")));
        let class = archive.add(ClassObject::new("1M", vec![next]));
        archive.objects[class].registered = Some("M".into());
        let number = |n: usize| (n as u64).to_le_bytes();
        let text = |bytes: &mut Vec<u8>, t: &str| {
            bytes.extend(number(t.len()));
            bytes.extend(t.as_bytes());
        };
        let mut stream = Vec::new();
        for id in 1..=links {
            text(&mut stream, "typ");
            text(&mut stream, "M");
            text(&mut stream, "oID");
            stream.extend(number(id));
        }
        text(&mut stream, "rID");
        stream.extend(number(0));
        let mut reader = ArchiveIn::binary();
        reader.set_templates(&archive, &[class]).unwrap();
        let mut value = NameValue::new("p", Value::Shared(Pointer::null("1M")));
        let before = archive.clone();
        let result = reader.read_binary(&mut archive, &mut value, &stream, LongWidth::Lp64);
        assert_eq!(archive == before, result.is_err());
        result.map(|used| assert_eq!(used, stream.len()))
    };
    let deepest = (1..100).take_while(|links| chain(*links).is_ok()).count();
    assert_eq!(deepest, MAX_DEPTH);
    assert_eq!(
        chain(MAX_DEPTH + 1),
        Err("the archive nests too deep".into())
    );

    // Nesting beyond the depth of the model and a container with no item to read into.
    let mut deep = Archive::default();
    let mut grid = Value::list("v", vec![]);
    for _ in 0..70 {
        grid = Value::list("v", vec![grid]);
    }
    let holder = deep.add(ClassObject::new("H", vec![NameValue::new("g", grid)]));
    let doc = format!("{{\"h\":{{\"g\":{}0{}}}}}", "[".repeat(60), "]".repeat(60));
    let mut reader = ArchiveIn::json();
    let mut value = NameValue::new("h", Value::Object(holder));
    let result = reader.read_json(&mut deep, &mut value, &doc);
    assert_eq!(result, Err("the archive nests too deep".into()));
    let mut empty = Archive::default();
    let o = empty.add(ClassObject::new(
        "E",
        vec![NameValue::new("v", Value::list("v", vec![]))],
    ));
    let mut value = NameValue::new("e", Value::Object(o));
    assert_eq!(
        ArchiveIn::json().read_json(&mut empty, &mut value, "{\"e\":{\"v\":[1]}}"),
        Err("the container 'v' has no item to read into".into())
    );
    assert_eq!(
        ArchiveIn::json().read_json(&mut empty, &mut value, "{\"e\":{\"v\":[]}}"),
        Ok(true)
    );
}

/// in_version (ChArchive.cpp:61-71) replaces '<', '>', ' ' and ':' of the class name by
/// '_' in the version token.
#[test]
fn version_tokens_replace_the_characters_that_xml_and_fmu_names_refuse() {
    let class = "ns::Leaf<int> x";
    let mut archive = Archive::default();
    let root = archive.add(ClassObject::new(
        "4Root",
        vec![
            NameValue::new("_", Value::Version(class.into(), 1)),
            NameValue::new("n", Value::Int(0)),
        ],
    ));
    let mut value = NameValue::new("root", Value::Object(root));
    let mut reader = ArchiveIn::json();
    let doc = r#"{"root":{"_version_ns__Leaf_int__x":3,"n":5}}"#;
    assert_eq!(reader.read_json(&mut archive, &mut value, doc), Ok(true));
    assert_eq!(reader.class_versions().get(class), Some(&Some(3)));
    let mut reader = ArchiveIn::json();
    let doc = r#"{"root":{"_version_ns::Leaf_int__x":3,"n":5}}"#;
    assert_eq!(
        reader.read_json(&mut archive, &mut value, doc),
        Err("Cannot find '_version_ns__Leaf_int__x'".into())
    );
}
