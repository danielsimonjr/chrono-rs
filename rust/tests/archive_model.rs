//! The generic archive of chrono/serialization against archive-model.sh:
//! ChArchiveOutASCII text with every setting of ChArchive and ChArchiveOut,
//! ChObjectExplorer searches, ChArchivePointerMap and ChArchiveSetUniqueTags.
//! The model is archive-model.json, the JSON form of the class that the
//! generator archives. Text compares exactly; doubles of FetchValue exactly.
use chrono_rs::chrono_serialization::ascii::ArchiveOutAscii;
use chrono_rs::chrono_serialization::explorer::{wildcard_compare, ObjectExplorer};
use chrono_rs::chrono_serialization::model::*;
use chrono_rs::chrono_serialization::model_json::archive_from_json;
use chrono_rs::chrono_serialization::utils::{PointerMap, SetUniqueTags};

const CSV: &str = include_str!("archive-model.csv");

fn model() -> (Archive, usize) {
    archive_from_json(include_str!("archive-model.json")).unwrap()
}

fn rows(kind: &str, case: &str, limit: usize) -> Vec<Vec<String>> {
    CSV.lines()
        .map(|l| l.splitn(limit, ',').map(str::to_owned).collect::<Vec<_>>())
        .filter(|f| f[0] == kind && f[1] == case)
        .map(|f| f[2..].to_vec())
        .collect()
}

fn text(case: &str) -> String {
    rows("ascii", case, 4)
        .iter()
        .map(|r| r[1].clone() + "\n")
        .collect()
}

fn object(archive: &Archive, label: &str) -> usize {
    archive
        .objects
        .iter()
        .position(|o| o.container_name.as_deref() == Some(label))
        .unwrap()
}

fn dump(
    archive: &Archive,
    root: usize,
    setup: impl FnOnce(&mut ArchiveOutAscii),
) -> Result<String, String> {
    let mut out = ArchiveOutAscii::new();
    setup(&mut out);
    out.write(archive, &NameValue::new("root", Value::Object(root)))?;
    Ok(out.text().to_owned())
}

#[test]
fn ascii_dumps_match_the_compiled_class() {
    let (archive, root) = model();
    let mut lines = 0;
    type Setup = Box<dyn Fn(&mut ArchiveOutAscii)>;
    let cases: [(&str, Setup); 9] = [
        ("default", Box::new(|_| {})),
        ("versions", Box::new(|a| a.archive.use_versions = true)),
        (
            "versions-unclustered",
            Box::new(|a| {
                a.archive.use_versions = true;
                a.archive.cluster_class_versions = false;
            }),
        ),
        ("suppress", Box::new(|a| a.set_suppress_names(true))),
        ("cut-all", Box::new(|a| a.archive.cut_all_pointers = true)),
        (
            "cut-shallow",
            Box::new(|a| {
                a.archive.cut_shallow_pointers = true;
                a.archive.empty_shallow_containers = true;
            }),
        ),
        (
            "cut-some",
            Box::new(|a| {
                let (archive, _) = model();
                a.archive.cut_pointers.insert(object(&archive, "leafB"));
                a.archive.cut_pointers.insert(object(&archive, "free"));
            }),
        ),
        (
            "external",
            Box::new(|a| {
                let (archive, _) = model();
                a.archive
                    .unbind_external_pointer(object(&archive, "leafA"), 77);
            }),
        ),
        (
            "gettag",
            Box::new(|a| {
                a.archive.use_gettag_as_id = true;
                a.archive.compiled_quirks = true;
            }),
        ),
    ];
    for (case, setup) in cases {
        let want = text(case);
        assert!(!want.is_empty(), "{case}");
        let got = dump(&archive, root, setup).unwrap();
        assert_eq!(got, want, "{case}");
        lines += want.lines().count();
    }
    // External tags: the generator leaves out the null pointer, which the compiled class reads through.
    let mut no_null = archive.clone();
    no_null.objects[root].members.retain(|m| m.name != "nul");
    let got = dump(&no_null, root, |a| {
        a.archive.external_tags.extend([12, 7]);
    })
    .unwrap();
    assert_eq!(got, text("external-tags"));
    let crash = &rows("ascii-crash", "external-tags-null", 3)[0][0];
    assert_eq!(crash, "11");
    let quirk = dump(&archive, root, |a| {
        a.archive.external_tags.insert(12);
        a.archive.compiled_quirks = true;
    });
    assert!(quirk.is_err());
    // Without the quirk the null pointer has no tag: the dump is the default one.
    let documented = dump(&archive, root, |a| {
        a.archive.external_tags.insert(12345);
    })
    .unwrap();
    assert_eq!(documented, text("default"));
    // GetTag as ID: the documentation of SetUseGetTagAsID says the tag is written with a negative sign.
    let negative = dump(&archive, root, |a| a.archive.use_gettag_as_id = true).unwrap();
    assert_eq!(
        negative,
        text("gettag")
            .replace("ID=7\n", "ID=-7\n")
            .replace("ID=9\n", "ID=-9\n")
            .replace("ID= 40 ", "ID= -40 ")
            .replace("ID=40\n", "ID=-40\n")
            .replace("ID=12\n", "ID=-12\n")
    );
    println!("ascii: {lines} lines");
}

#[test]
fn a_tracked_object_after_its_pointer_is_refused() {
    let mut archive = Archive::default();
    let mut late = ClassObject::new("4Leaf", vec![NameValue::new("x", Value::Double(1.))]);
    late.registered = Some("Leaf".into());
    let obj = archive.add(late);
    let holder = archive.add(ClassObject::new(
        "Late",
        vec![
            NameValue::new("ptr", Value::Raw(Pointer::to(obj, "4Leaf"))),
            NameValue::new("obj", Value::Object(obj)).with_flags(NVP_TRACK_OBJECT),
        ],
    ));
    let mut out = ArchiveOutAscii::new();
    let message = &rows("ascii-reject", "late", 3)[0][0];
    assert_eq!(
        out.write(&archive, &NameValue::new("late", Value::Object(holder))),
        Err(message.clone())
    );
    // A missing object, an unknown nesting and a model over the limit are refused before any text.
    let mut fresh = ArchiveOutAscii::new();
    assert!(fresh
        .write(&archive, &NameValue::new("x", Value::Object(9)))
        .is_err());
    assert_eq!(fresh.text(), "");
    let mut deep = Archive::default();
    let mut next = None;
    for _ in 0..=MAX_DEPTH + 1 {
        let members = next
            .map(|i| vec![NameValue::new("o", Value::Object(i))])
            .unwrap_or_default();
        next = Some(deep.add(ClassObject::new("D", members)));
    }
    assert!(fresh
        .write(&deep, &NameValue::new("d", Value::Object(next.unwrap())))
        .is_err());
}

#[test]
fn explorer_searches_match_the_compiled_class() {
    let (archive, root) = model();
    let mut checked = 0;
    let mut paths: Vec<(String, String)> = CSV
        .lines()
        .filter(|l| l.starts_with("fetch,"))
        .map(|l| {
            let f: Vec<&str> = l.splitn(4, ',').collect();
            (f[1].to_owned(), f[2].to_owned())
        })
        .collect();
    paths.dedup();
    for (path, flags) in paths {
        let want: Vec<Vec<String>> = CSV
            .lines()
            .map(|l| l.split(',').map(str::to_owned).collect::<Vec<_>>())
            .filter(|f| f[0] == "fetch" && f[1] == path && f[2] == flags)
            .map(|f| f[3..].to_vec())
            .collect();
        let mut ex = ObjectExplorer::new();
        ex.compiled_quirks = true;
        ex.set_use_wildcards(&flags[0..1] == "1");
        ex.set_use_user_names(&flags[1..2] == "1");
        if want[0][0] == "crash" {
            // The compiled search follows the null pointer: the Rust form returns an error, and without the quirk
            // the search succeeds.
            assert!(ex.fetch_values(&archive, root, &path).is_err(), "{path}");
            ex.compiled_quirks = false;
            assert!(ex.fetch_values(&archive, root, &path).is_ok(), "{path}");
            checked += 1;
            continue;
        }
        if want[0][0] == "value" {
            let got = ex.fetch_double(&archive, root, &path).unwrap();
            let (ok, value) = (&want[0][1], want[0][2].parse::<f64>().unwrap());
            assert_eq!(got.is_some(), ok == "1", "{path}");
            if let Some(x) = got {
                assert_eq!(x, value, "{path}");
            }
            checked += 1;
            continue;
        }
        let results = ex.fetch_values(&archive, root, &path).unwrap().to_vec();
        let count: usize = want.last().unwrap()[1].parse().unwrap();
        assert_eq!(results.len(), count, "{path}");
        for (r, w) in results.iter().zip(&want) {
            assert_eq!(r.name, w[1], "{path}");
            assert_eq!(r.type_name, w[2], "{path}");
            let flags = format!(
                "{}{}{}",
                u8::from(r.is_array()),
                u8::from(r.is_class()),
                u8::from(r.is_pointer())
            );
            assert_eq!(
                flags,
                format!("{}{}{}", w[3], w[4], w[5]),
                "{path} {}",
                r.name
            );
            let value = match &r.value {
                Value::Double(x) => format!("{x:?}")
                    .parse::<f64>()
                    .map(|x| x.to_string())
                    .unwrap(),
                Value::Float(x) => {
                    assert_eq!(*x, w[6].parse::<f32>().unwrap(), "{path} {}", r.name);
                    continue;
                }
                Value::Int(i) => i.to_string(),
                Value::Bool(b) => u8::from(*b).to_string(),
                Value::Char(c) => c.to_string(),
                Value::Unsigned(u) => u.to_string(),
                Value::UnsignedLong(u) | Value::UnsignedLongLong(u) => u.to_string(),
                Value::Text(s) => s.clone(),
                _ => String::new(),
            };
            let want_value = w[6..].join(",");
            if let (Ok(a), Ok(b)) = (value.parse::<f64>(), want_value.parse::<f64>()) {
                assert_eq!(a, b, "{path} {}", r.name);
            } else {
                assert_eq!(value, want_value, "{path} {}", r.name);
            }
        }
        checked += 1;
    }
    assert_eq!(checked, 20);
    // The four quirks: without them a bool is found, a string after another match, no spurious inner
    // containers, and the null pointer is skipped.
    let mut ex = ObjectExplorer::new();
    let all: Vec<String> = ex
        .fetch_values(&archive, root, "*")
        .unwrap()
        .iter()
        .map(|f| f.name.clone())
        .collect();
    assert_eq!(all.len(), 29 + 3 - 2, "{all:?}");
    assert!(
        all.iter().any(|n| n == "b")
            && all.iter().any(|n| n == "s")
            && all.iter().any(|n| n == "ull")
    );
    assert!(!all.iter().any(|n| n == "1" || n == "2"));
    assert_eq!(ex.fetch_values(&archive, root, "b").unwrap().len(), 1);
    // IsObject, a search below a found value and the reuse of one explorer.
    let isobject = |key: &str| rows("isobject", key, 3)[0][0] == "1";
    let mut ex = ObjectExplorer::new();
    ex.compiled_quirks = true;
    assert_eq!(
        ex.is_object(&archive, &Value::Object(root)).unwrap(),
        isobject("root")
    );
    assert_eq!(
        ex.is_object(&archive, &Value::Double(0.)).unwrap(),
        isobject("double")
    );
    let reuse = &rows("reuse", "reject", 3)[0][0];
    assert_eq!(
        ex.fetch_values(&archive, root, "nested").map(|r| r.len()),
        Err(reuse.clone())
    );
    let mut fresh = ObjectExplorer::new();
    let nested = fresh.fetch_values(&archive, root, "nested").unwrap()[0].clone();
    let mut sub = ObjectExplorer::new();
    assert_eq!(
        sub.is_object(&archive, &nested.value).unwrap(),
        isobject("nested")
    );
    let found = sub.fetch_values_in(&archive, &nested, "*").unwrap();
    let want = CSV
        .lines()
        .filter(|l| l.starts_with("subfetch,"))
        .collect::<Vec<_>>();
    assert_eq!(found.len(), want.len());
    assert_eq!(format!("subfetch,{},{}", found[0].name, 0.25), want[0]);
    // Without the quirk one explorer serves many searches.
    let mut again = ObjectExplorer::new();
    for _ in 0..3 {
        assert_eq!(
            again.fetch_values(&archive, root, "nested").unwrap().len(),
            1
        );
    }
    assert_eq!(again.fetch_results().len(), 1);
    // The wildcard rules.
    for (w, s, m) in [
        ("*", "", true),
        ("a*c", "abc", true),
        ("a*c", "abd", false),
        ("a?c", "abc", true),
        ("", "a", false),
        ("**", "x", true),
        ("*b*", "abc", true),
        ("a*b*c", "aXbYbZc", true),
    ] {
        assert_eq!(wildcard_compare(w, s), m, "{w} {s}");
    }
    assert!(ex.match_name("lea?s", "leafs") && !ex.use_wildcards() == ex.match_name("l*", "zz"));
    assert!(ex.use_user_names());
    // A path over the limit is refused.
    assert!(fresh
        .fetch_values(&archive, root, &"a/".repeat(3000))
        .is_err());
}

#[test]
fn pointer_maps_and_unique_tags_match_the_compiled_classes() {
    let (archive, root) = model();
    let label = |i: usize| archive.objects[i].container_name.clone().unwrap();
    for (case, byval) in [("byref", false), ("byval", true)] {
        let mut map = PointerMap::new();
        map.process_objects_byval = byval;
        map.write(&archive, &NameValue::new("root", Value::Object(root)))
            .unwrap();
        let mut got: Vec<(usize, String)> = map
            .id_to_object
            .iter()
            .map(|(t, i)| (*t, label(*i)))
            .collect();
        got.sort();
        let want: Vec<(usize, String)> = rows("pointermap", case, 4)
            .iter()
            .filter(|r| r[0] != "count")
            .map(|r| (r[0].parse().unwrap(), r[1].clone()))
            .collect();
        assert_eq!(got, want, "{case}");
        assert_eq!(map.object_to_id.len(), map.id_to_object.len());
        // Each map is built only when asked for.
        let mut only = PointerMap::new();
        only.process_objects_byval = byval;
        only.build_map_id_ptr = false;
        only.write(&archive, &NameValue::new("root", Value::Object(root)))
            .unwrap();
        assert!(only.id_to_object.is_empty() && only.object_to_id.len() == got.len());
        let mut other = PointerMap::new();
        other.build_map_ptr_id = false;
        other
            .write(&archive, &NameValue::new("root", Value::Object(root)))
            .unwrap();
        assert!(other.object_to_id.is_empty() && !other.id_to_object.is_empty());
        if !byval {
            assert_eq!(
                rows("pointermap", "byref", 4).last().unwrap()[1],
                format!("{},{}", got.len(), got.len())
            );
            // leafA and shallowLeaf come through shared pointers, free through a raw pointer.
            assert_eq!(map.shared.len(), 2);
        }
    }
    for mode in 0..3 {
        let (mut archive, root) = model();
        let mut tags = SetUniqueTags::new(100);
        tags.skip_already_tagged = mode == 1;
        tags.process_objects_byval = mode != 2;
        tags.compiled_quirks = true;
        tags.write(&mut archive, &NameValue::new("root", Value::Object(root)))
            .unwrap();
        for row in rows("tags", &mode.to_string(), 4) {
            if row[0] == "next" {
                assert_eq!(tags.current_id.to_string(), row[1], "mode {mode}");
            } else {
                let i = object(&archive, &row[0]);
                assert_eq!(
                    archive.objects[i].tag.unwrap().to_string(),
                    row[1],
                    "mode {mode} {}",
                    row[0]
                );
            }
        }
    }
    // Without the quirk, process_objects_byref decides for pointed objects.
    let (mut archive, root) = model();
    let mut tags = SetUniqueTags::new(100);
    tags.skip_already_tagged = false;
    tags.process_objects_byval = false;
    tags.write(&mut archive, &NameValue::new("root", Value::Object(root)))
        .unwrap();
    let tag = |l: &str| archive.objects[object(&archive, l)].tag.unwrap();
    assert_eq!(
        (
            tag("leafA"),
            tag("leafB"),
            tag("free"),
            tag("shallowLeaf"),
            tag("tracked")
        ),
        (100, 101, 102, 103, 40)
    );
    assert_eq!(tags.current_id, 104);
}

#[test]
fn json_models_are_bounded_and_strict() {
    let (archive, root) = model();
    assert_eq!(archive.objects.len(), 13);
    assert!(archive.objects[root]
        .members
        .iter()
        .any(|m| m.value.is_null()));
    for bad in [
        "{\"objects\":[],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"object\",\"value\":5}]}],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"nope\"}]}],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"int\",\"value\":1.5}]}],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"char\",\"value\":300}]}],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"int\",\"value\":1,\"flags\":8}]}],\"root\":0}",
        "{\"objects\":[{\"type\":\"A\",\"members\":[{\"name\":\"x\",\"kind\":\"unsigned_long\",\"value\":\"1e3\"}]}],\"root\":0}",
    ] {
        assert!(archive_from_json(bad).is_err(), "{bad}");
    }
    // The largest text: 4 MiB pass the size test and one byte more is refused before parsing.
    let pad = |n: usize| {
        format!(
            "{{\"objects\":[{{\"type\":\"{}\",\"members\":[]}}],\"root\":0}}",
            "x".repeat(n)
        )
    };
    let base = pad(0).len();
    assert!(archive_from_json(&pad((4 << 20) - base)).is_ok());
    assert!(archive_from_json(&pad((4 << 20) - base + 1)).is_err());
    // MAX_VALUES values pass and one more is refused.
    let mut big = Archive::default();
    big.add(ClassObject::new(
        "A",
        vec![NameValue::new(
            "l",
            Value::list("v", vec![Value::Int(0); MAX_VALUES - 2]),
        )],
    ));
    assert!(big.validate().is_ok());
    let Value::Container(c) = &mut big.objects[0].members[0].value else {
        unreachable!()
    };
    c.items.push(Value::Int(0));
    assert!(big.validate().is_err());
    let mut out = ArchiveOutAscii::new();
    assert!(out
        .write(&big, &NameValue::new("a", Value::Object(0)))
        .is_err());
    assert_eq!(out.text(), "");
}

#[test]
fn values_report_their_types_as_the_compiled_chvalue() {
    let mut archive = Archive::default();
    let leaf = archive.add(ClassObject::new("4Leaf", vec![]));
    let pair = archive.pair("P", Value::Int(1), Value::Double(2.));
    let cx = archive.complex("C", 1., -2.);
    let map = archive.map("M", "P2", vec![(Value::Int(3), Value::Text("c".into()))]);
    assert_eq!(archive.objects.len(), 4);
    assert_eq!(archive.objects[3].members[1].value, Value::Text("c".into()));
    assert!(matches!(map, Value::Container(ref c) if c.items.len() == 1 && !c.fixed));
    assert!(pair.is_class() && cx.is_class() && !pair.is_array());
    assert!(Value::fixed_array("A3_d", vec![]).is_array() && !Value::list("v", vec![]).is_array());
    let null = Value::Shared(Pointer::null("4Leaf"));
    assert!(
        null.is_null() && null.type_name(&archive) == "4Leaf" && !null.is_polymorphic(&archive)
    );
    let raw = Value::Raw(Pointer::to(leaf, "4Base").with_version(3));
    assert_eq!(raw.type_name(&archive), "4Base");
    assert!(!raw.is_pointer() && !raw.is_null());
    archive.objects[leaf].registered = Some("Leaf".into());
    assert!(raw.is_polymorphic(&archive) && archive.objects[leaf].registered_name() == "Leaf");
    assert_eq!(
        Value::UnsignedLongLong(1).type_name(&archive),
        type_names::UNSIGNED_LONG_LONG
    );
    let nv = NameValue::new("g", Value::GetSet(GetSet::Double)).with_flags(NVP_SHALLOW);
    assert_eq!((nv.name(), nv.flags), ("g", NVP_SHALLOW));
    assert_eq!(
        (nv.causality(), nv.variability()),
        (
            chrono_rs::fmi3::Causality::Local,
            chrono_rs::fmi3::Variability::Continuous
        )
    );
    // A getter and setter pair writes nothing in ASCII, as the base archive ignores it.
    let holder = archive.add(ClassObject::new("H", vec![nv]));
    let mut out = ArchiveOutAscii::new();
    out.write(&archive, &NameValue::new("h", Value::Object(holder)))
        .unwrap();
    assert_eq!(out.text(), "h  [H] \n");
    let o = &archive.objects[leaf];
    assert!(
        !o.has_get_tag()
            && !o.has_set_tag()
            && !o.has_container_name()
            && o.registered_version() == 0
    );
    let mut bookkeeping = ArchiveOut::new();
    assert_eq!(bookkeeping.object_id(leaf), None);
    bookkeeping.unbind_external_pointer(leaf, 5);
    assert_eq!(bookkeeping.external_pointers.get(&leaf), Some(&5));
}

#[test]
fn a_walk_over_repeated_objects_is_bounded() {
    // Ten levels of 64 references by value to the next level: 64^10 visits for a model of 650 values.
    let mut archive = Archive::default();
    let mut next = archive.add(ClassObject::new(
        "L",
        vec![NameValue::new("x", Value::Double(1.))],
    ));
    for _ in 0..10 {
        let members = (0..64)
            .map(|i| NameValue::new(&i.to_string(), Value::Object(next)))
            .collect();
        next = archive.add(ClassObject::new("L", members));
    }
    let mut out = ArchiveOutAscii::new();
    assert!(out
        .write(&archive, &NameValue::new("r", Value::Object(next)))
        .is_err());
    let mut ex = ObjectExplorer::new();
    assert!(ex
        .fetch_values(&archive, next, "*/*/*/*/*/*/*/*/*/*/x")
        .is_err());
    let mut map = PointerMap::new();
    map.process_objects_byval = true;
    assert!(map
        .write(&archive, &NameValue::new("r", Value::Object(next)))
        .is_err());
    let mut tags = SetUniqueTags::new(1);
    let before = archive.clone();
    assert!(tags
        .write(&mut archive, &NameValue::new("r", Value::Object(next)))
        .is_err());
    assert_eq!(archive, before);
}

/// A head that records the calls of the traversal of ArchiveOut, as a ChArchiveOut subclass sees them.
#[derive(Default)]
struct Recorder(Vec<String>);

impl Sink for Recorder {
    fn scalar(&mut self, value: &NameValue) -> Result<(), String> {
        self.0.push(format!("scalar {}", value.name));
        Ok(())
    }
    fn begin_object(
        &mut self,
        value: &NameValue,
        index: usize,
        _o: &ClassObject,
        tracked: bool,
        id: i64,
    ) -> Result<bool, String> {
        self.0.push(format!(
            "begin_object {} {index} {tracked} {id}",
            value.name
        ));
        Ok(true)
    }
    fn end_object(&mut self) {
        self.0.push("end_object".into());
    }
    fn begin_ref(
        &mut self,
        value: &NameValue,
        index: Option<usize>,
        _o: Option<&ClassObject>,
        already: bool,
        id: i64,
        external: usize,
    ) -> Result<bool, String> {
        self.0.push(format!(
            "begin_ref {} {index:?} {already} {id} {external}",
            value.name
        ));
        Ok(!already && index.is_some())
    }
    fn end_ref(&mut self) {
        self.0.push("end_ref".into());
    }
    fn array_pre(&mut self, value: &NameValue, size: usize) {
        self.0.push(format!("array_pre {} {size}", value.name));
    }
    fn array_between(&mut self, value: &NameValue, size: usize) {
        self.0.push(format!("array_between {} {size}", value.name));
    }
    fn array_end(&mut self, value: &NameValue, size: usize) {
        self.0.push(format!("array_end {} {size}", value.name));
    }
}

#[test]
fn a_recording_sink_sees_the_traversal_of_archive_out() {
    let mut archive = Archive::default();
    let leaf = archive.add(ClassObject::new(
        "4Leaf",
        vec![NameValue::new("x", Value::Double(1.))],
    ));
    let root = archive.add(ClassObject::new(
        "4Root",
        vec![
            NameValue::new("_", Value::Version("4Root".into(), 3)),
            NameValue::new("v", Value::list("v", vec![Value::Int(1), Value::Int(2)])),
            NameValue::new("p", Value::Shared(Pointer::to(leaf, "4Leaf"))),
            NameValue::new("q", Value::Raw(Pointer::to(leaf, "4Leaf"))),
            NameValue::new("n", Value::Raw(Pointer::null("4Leaf"))),
            NameValue::new("_", Value::Version("4Root".into(), 3)),
            NameValue::new("g", Value::GetSet(GetSet::Int)),
        ],
    ));
    let mut out = ArchiveOut::new();
    let mut rec = Recorder::default();
    out.write(
        &archive,
        &mut rec,
        &NameValue::new("r", Value::Object(root)),
    )
    .unwrap();
    assert_eq!(
        rec.0,
        [
            "begin_object r 1 false 0",
            "scalar _version_4Root",
            "array_pre v 2",
            "scalar 0",
            "array_between v 2",
            "scalar 1",
            "array_between v 2",
            "array_end v 2",
            "begin_ref p Some(0) false 1000000001 0",
            "scalar x",
            "end_ref",
            "begin_ref q Some(0) true 1000000001 0",
            "begin_ref n None true 0 0",
            "scalar g",
            "end_object",
        ]
    );
    assert_eq!(out.object_id(leaf), Some(FIRST_ID + 1));
    // FetchValue returns the first match with its type.
    let mut ex = ObjectExplorer::new();
    let found = ex.fetch_value(&archive, root, "p/x").unwrap().unwrap();
    assert_eq!(
        (
            found.name.as_str(),
            found.value.clone(),
            found.type_name.as_str()
        ),
        ("x", Value::Double(1.), "d")
    );
    assert_eq!(
        ex.fetch_value(&archive, root, "v")
            .unwrap()
            .map(|f| f.is_class()),
        Some(true)
    );
}

#[test]
fn enum_mappers_and_flags_as_the_compiled_mapper_class() {
    // CH_ENUM_MAPPER_BEGIN / CH_ENUM_VAL: the Mode enum of the reference class.
    let mut m = EnumMapper::new(1);
    m.add_mapping("SLOW", 0);
    m.add_mapping_custom("FAST", 1, "fast!");
    m.add_mapping("OFF", 5);
    assert_eq!(m.mappings().len(), 3);
    assert_eq!(m.value_as_string(), "fast!");
    m.set_value_as_int(5);
    assert_eq!(
        (m.value_as_int(), m.value_as_string()),
        (5, "OFF".to_owned())
    );
    assert!(m.set_value_as_string("SLOW") && m.value_as_int() == 0);
    assert!(!m.set_value_as_string("nope") && m.value_as_int() == 0);
    // The dump of the model writes the name of its mode, as the compiled class does.
    let (archive, root) = model();
    let mode = archive.objects[root]
        .members
        .iter()
        .find(|n| n.name == "mode")
        .unwrap();
    assert!(matches!(&mode.value, Value::Enum(e) if e.value_as_string() == "fast!"));
    // The NVP_* bits of ChArchive.h.
    assert_eq!(
        (NVP_TRACK_OBJECT, NVP_SHALLOW, NVP_SHALLOWCONTAINER),
        (1, 2, 4)
    );
    let shallowvec = archive.objects[root]
        .members
        .iter()
        .find(|n| n.name == "shallowvec")
        .unwrap();
    assert_eq!(shallowvec.flags, NVP_SHALLOWCONTAINER);
}

#[test]
fn json_models_keep_64_bit_values_above_i64() {
    // A number above i64::MAX is exact as a decimal string or as a JSON number.
    for value in ["\"18446744073709551615\"", "18446744073709551615"] {
        let text = format!(
            "{{\"objects\":[{{\"type\":\"R\",\"members\":[{{\"name\":\"u\",\"kind\":\"unsigned_long_long\",\"value\":{value}}}]}}],\"root\":0}}"
        );
        let (archive, _) = archive_from_json(&text).unwrap();
        assert_eq!(
            archive.objects[0].members[0].value,
            Value::UnsignedLongLong(u64::MAX)
        );
    }
}

/// The nine `out(ChNameValue<FunGetSet<T>>)` of ChArchiveOut (ChArchive.h:1044-1052) are
/// empty: GetSet::Bool, GetSet::Int, GetSet::Double, GetSet::Float, GetSet::Char,
/// GetSet::Unsigned, GetSet::Text, GetSet::UnsignedLong and GetSet::UnsignedLongLong
/// write nothing in ChArchiveOutASCII, and the members around them are written as
/// without them.
#[test]
fn every_getter_and_setter_pair_writes_nothing() {
    let kinds = [
        GetSet::Bool,
        GetSet::Int,
        GetSet::Double,
        GetSet::Float,
        GetSet::Char,
        GetSet::Unsigned,
        GetSet::Text,
        GetSet::UnsignedLong,
        GetSet::UnsignedLongLong,
    ];
    let dump = |with: bool| {
        let mut archive = Archive::default();
        let mut members = vec![NameValue::new("a", Value::Int(1))];
        if with {
            for (k, kind) in kinds.iter().enumerate() {
                members.push(NameValue::new(&format!("g{k}"), Value::GetSet(*kind)));
            }
        }
        members.push(NameValue::new("z", Value::Double(2.5)));
        let holder = archive.add(ClassObject::new("H", members));
        let mut out = ArchiveOutAscii::new();
        out.write(&archive, &NameValue::new("h", Value::Object(holder)))
            .unwrap();
        out.text().to_owned()
    };
    assert_eq!(dump(true), dump(false));
    assert_eq!(dump(true), "h  [H] \n\ta\t1\n\tz\t2.5\n");
}
