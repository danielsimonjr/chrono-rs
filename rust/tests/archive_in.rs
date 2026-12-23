//! ChArchiveIn and ChArchiveInJSON over the archive model against
//! src/tests/rust/archive-in.sh: each document read into the default-constructed object
//! of archive-in.json gives the ChArchiveOutASCII lines, the rejection text and the
//! reader state of the compiled classes. Exact: every line and message is text.

use chrono_rs::chrono_serialization::archive_in::ArchiveIn;
use chrono_rs::chrono_serialization::ascii::ArchiveOutAscii;
use chrono_rs::chrono_serialization::model::*;
use chrono_rs::chrono_serialization::model_json::archive_from_value;
use chrono_rs::json::Value as Json;
use std::collections::HashMap;

const CSV: &str = include_str!("archive-in.csv");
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

fn cases() -> Vec<Case> {
    let mut out: Vec<Case> = Vec::new();
    let mut index: HashMap<String, usize> = HashMap::new();
    for line in CSV.lines() {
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
    let j = Json::parse(MODEL).unwrap();
    let (archive, root) = archive_from_value(&j).unwrap();
    let mut reader = ArchiveIn::json();
    reader.templates = j
        .get("templates")
        .and_then(Json::as_array)
        .unwrap()
        .iter()
        .map(|t| t.as_i64().unwrap() as usize)
        .collect();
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
    let (mut reads, mut rejects) = (0, 0);
    for c in &all {
        let (mut archive, root, mut reader) = setup(c);
        let mut value = NameValue::new("root", Value::Object(root));
        let result = reader.read_json(&mut archive, &mut value, &c.doc);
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
                    assert_eq!(&e, message, "{}", c.name);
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
    assert_eq!((reads, rejects), (59, 61));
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
    reader.templates.push(archive.objects.len());
    assert!(reader.read(&mut archive, &mut value, &level).is_err());
    assert_eq!(archive, before);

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
