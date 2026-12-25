//! ChArchiveOutJSON and ChArchiveOutBinary over the archive model against archive-heads.csv
//! (src/tests/rust/archive-model.sh): the text, byte for byte, and the stream of the
//! class that archive-model.json describes, under nine settings of ChArchive and
//! ChArchiveOut, at full precision and with six digits; strings and numbers that JSON
//! cannot hold; the limits and the state after a refusal. Exact: no tolerance.

use chrono_rs::chrono_serialization::archive_in::{self, ArchiveIn};
use chrono_rs::chrono_serialization::binary::LongWidth;
use chrono_rs::chrono_serialization::binary_out::{self, ArchiveOutBinary};
use chrono_rs::chrono_serialization::json_out::{self, ArchiveOutJson};
use chrono_rs::chrono_serialization::model::*;
use chrono_rs::chrono_serialization::model_json::archive_from_json;

const CSV: &str = include_str!("archive-heads.csv");

fn model() -> (Archive, usize) {
    archive_from_json(include_str!("archive-model.json")).unwrap()
}

fn unhex(text: &str) -> Vec<u8> {
    (0..text.len() / 2)
        .map(|k| u8::from_str_radix(&text[2 * k..2 * k + 2], 16).unwrap())
        .collect()
}

fn json_rows(case: &str, full: bool) -> String {
    let start = format!("json,{case},{},", u8::from(full));
    CSV.lines()
        .filter_map(|l| l.strip_prefix(&start))
        .map(|l| l.split_once(',').unwrap().1.to_owned() + "\n")
        .collect()
}

fn binary_row(case: &str) -> Vec<u8> {
    let start = format!("binary,{case},");
    unhex(CSV.lines().find_map(|l| l.strip_prefix(&start)).unwrap())
}

fn object(archive: &Archive, label: &str) -> usize {
    archive
        .objects
        .iter()
        .position(|o| o.container_name.as_deref() == Some(label))
        .unwrap()
}

/// The settings of each case of the generator.
fn configure(case: &str, archive: &Archive, out: &mut ArchiveOut) {
    match case {
        "default" => {}
        "no-versions" => out.use_versions = false,
        "versions-unclustered" => out.cluster_class_versions = false,
        "cut-all" => out.cut_all_pointers = true,
        "cut-shallow" => {
            out.cut_shallow_pointers = true;
            out.empty_shallow_containers = true;
        }
        "cut-some" => {
            out.cut_pointers.insert(object(archive, "leafB"));
            out.cut_pointers.insert(object(archive, "free"));
        }
        "external" => out.unbind_external_pointer(object(archive, "leafA"), 77),
        "external-tags" => out.external_tags.extend([12, 7]),
        "gettag" => {
            out.use_gettag_as_id = true;
            out.compiled_quirks = true;
        }
        _ => panic!("unknown case {case}"),
    }
}

const CASES: [&str; 9] = [
    "default",
    "no-versions",
    "versions-unclustered",
    "cut-all",
    "cut-shallow",
    "cut-some",
    "external",
    "external-tags",
    "gettag",
];

fn root_of(case: &str) -> (Archive, NameValue) {
    let (mut archive, root) = model();
    if case == "external-tags" {
        // The generator leaves out the null pointer, whose tag the compiled class reads.
        archive.objects[root].members.retain(|m| m.name != "nul");
    }
    (archive, NameValue::new("root", Value::Object(root)))
}

#[test]
fn json_text_and_binary_stream_match_the_compiled_classes() {
    let (mut lines, mut bytes) = (0, 0);
    for case in CASES {
        let (archive, root) = root_of(case);
        for full in [true, false] {
            if !full && case != "default" {
                continue;
            }
            let want = json_rows(case, full);
            assert!(want.starts_with("{ \n\t\"root\"\t: \n\t{"), "{case}");
            let mut out = ArchiveOutJson::new(full);
            configure(case, &archive, &mut out.archive);
            out.write(&archive, &root).unwrap();
            let got = out.finish();
            assert_eq!(got, want, "{case} {full}");
            lines += want.lines().count();
        }
        let want = binary_row(case);
        let mut out = ArchiveOutBinary::new(LongWidth::Lp64);
        configure(case, &archive, &mut out.archive);
        out.write(&archive, &root).unwrap();
        assert_eq!(out.bytes(), want, "{case}");
        bytes += want.len();
    }
    assert_eq!(
        lines,
        CSV.lines().filter(|l| l.starts_with("json,")).count()
    );
    println!("{lines} JSON lines, {bytes} binary bytes");
}

/// The class `Odd` of the generator.
fn odd(s: &str, d: f64, f: f32) -> (Archive, NameValue) {
    let mut archive = Archive::default();
    let members = vec![
        NameValue::new("s\"q", Value::Text(s.into())),
        NameValue::new("d", Value::Double(d)),
        NameValue::new("f", Value::Float(f)),
    ];
    let object = archive.add(ClassObject::new("3Odd", members));
    (archive, NameValue::new("o", Value::Object(object)))
}

#[test]
fn values_that_json_cannot_hold() {
    let cases = [
        ("quote", "a\"b\\c\n", 1., 2.),
        ("nul", "ab\0cd", 1., 2.),
        ("infinite", "x", f64::NEG_INFINITY, f32::INFINITY),
        ("nan", "x", f64::NAN, 1.),
    ];
    for (name, s, d, f) in cases {
        let (archive, root) = odd(s, d, f);
        let row = |kind: &str| {
            let start = format!("text,{name},{kind},");
            let row = CSV.lines().find_map(|l| l.strip_prefix(&start)).unwrap();
            let (hex, read) = row.split_once(',').unwrap();
            (unhex(hex), read == "1")
        };
        for (kind, full) in [("json", true), ("six", false)] {
            let (want, read) = row(kind);
            let mut out = ArchiveOutJson::new(full);
            out.compiled_quirks = true;
            out.write(&archive, &root).unwrap();
            assert_eq!(out.finish().into_bytes(), want, "{name} {kind}");
            // The compiled reader does not take its own text back.
            assert!(!read, "{name} {kind}");
            // As documented: the text is JSON and holds the value, or the number is refused.
            let mut out = ArchiveOutJson::new(full);
            let result = out.write(&archive, &root);
            if d.is_finite() {
                result.unwrap();
                let (mut back, mut value) = odd("", 0., 0.);
                let text = out.finish();
                let mut reader = ArchiveIn::json();
                assert_eq!(reader.read_json(&mut back, &mut value, &text), Ok(true));
                assert_eq!(back, archive, "{name}");
            } else {
                assert!(result.is_err());
                // The refused value left nothing.
                assert_eq!(out.finish(), "{ \n}\n");
            }
        }
        let (want, read) = row("binary");
        let mut quirk = ArchiveOutBinary::new(LongWidth::Lp64);
        quirk.compiled_quirks = true;
        quirk.write(&archive, &root).unwrap();
        assert_eq!(quirk.bytes(), want, "{name}");
        // The stream is exact but for a string that is cut at its NUL.
        assert_eq!(read, name != "nul");
        let mut out = ArchiveOutBinary::new(LongWidth::Lp64);
        out.write(&archive, &root).unwrap();
        assert_eq!(out.bytes() == want, read);
        let (mut back, mut value) = odd("", 0., 0.);
        let used = ArchiveIn::binary()
            .read_binary(&mut back, &mut value, out.bytes(), LongWidth::Lp64)
            .unwrap();
        assert_eq!(used, out.bytes().len());
        assert_eq!(format!("{back:?}"), format!("{archive:?}"), "{name}");
    }
}

#[test]
fn several_values_getters_and_state_after_a_refusal() {
    let archive = Archive::default();
    let number = |k: i32| NameValue::new(&format!("n{k}"), Value::Int(k));
    let mut json = ArchiveOutJson::default();
    let mut binary = ArchiveOutBinary::new(LongWidth::Llp64);
    json.write(&archive, &number(1)).unwrap();
    binary.write(&archive, &number(1)).unwrap();
    // ChArchiveOut::out ignores getter and setter pairs in both heads.
    let pair = NameValue::new("g", Value::GetSet(GetSet::Double));
    json.write(&archive, &pair).unwrap();
    binary.write(&archive, &pair).unwrap();
    // A refused value (its object is missing, or a tracked object follows its pointer)
    // leaves the text, the stream and the pointer maps.
    let missing = NameValue::new("x", Value::Object(3));
    assert!(json.write(&archive, &missing).is_err());
    assert!(binary.write(&archive, &missing).is_err());
    let mut late = Archive::default();
    let leaf = late.add(ClassObject::new("4Leaf", vec![number(5)]));
    let holder = late.add(ClassObject::new(
        "4Late",
        vec![
            NameValue::new("p", Value::Raw(Pointer::to(leaf, "4Leaf"))),
            NameValue::new("o", Value::Object(leaf)).with_flags(NVP_TRACK_OBJECT),
        ],
    ));
    let holder = NameValue::new("late", Value::Object(holder));
    assert!(json.write(&late, &holder).is_err());
    assert!(binary.write(&late, &holder).is_err());
    assert_eq!(json.archive.object_id(leaf), None);
    assert_eq!(binary.archive.object_id(leaf), None);
    json.write(&archive, &number(2)).unwrap();
    binary.write(&archive, &number(2)).unwrap();
    assert_eq!(json.finish(), "{ \n\t\"n1\"\t: 1,\n\t\"n2\"\t: 2\n}\n");
    assert_eq!(binary.bytes(), [1, 0, 0, 0, 2, 0, 0, 0]);
    // A value of unsigned long that four bytes cannot hold.
    let long = NameValue::new("u", Value::UnsignedLong(1 << 32));
    assert!(binary.write(&archive, &long).is_err());
    assert_eq!(binary.bytes().len(), 8);
}

#[test]
fn the_largest_text_and_stream() {
    let archive = Archive::default();
    let text = |n: usize| NameValue::new("s", Value::Text("x".repeat(n)));
    let overhead = "{ \n\t\"s\"\t: \"\"\n}\n".len();
    let mut json = ArchiveOutJson::default();
    assert!(json
        .write(&archive, &text(json_out::MAX_TEXT - overhead + 1))
        .is_err());
    json.write(&archive, &text(json_out::MAX_TEXT - overhead))
        .unwrap();
    assert_eq!(json.finish().len(), json_out::MAX_TEXT);
    let mut binary = ArchiveOutBinary::new(LongWidth::Lp64);
    assert!(binary
        .write(&archive, &text(binary_out::MAX_BYTES - 7))
        .is_err());
    assert!(binary.bytes().is_empty());
    binary
        .write(&archive, &text(binary_out::MAX_BYTES - 8))
        .unwrap();
    assert_eq!(binary.bytes().len(), binary_out::MAX_BYTES);
    assert!(binary
        .write(&archive, &NameValue::new("b", Value::Bool(true)))
        .is_err());
}

#[test]
fn the_largest_stream_that_is_read() {
    let archive = Archive::default();
    let value = |n: usize| NameValue::new("s", Value::Text("x".repeat(n)));
    for (extra, accepted) in [(0, true), (1, false)] {
        let written = value(archive_in::MAX_DOCUMENT - 8 + extra);
        let mut out = ArchiveOutBinary::new(LongWidth::Lp64);
        out.write(&archive, &written).unwrap();
        let (mut back, mut read) = (Archive::default(), value(1));
        let mut reader = ArchiveIn::binary();
        let result = reader.read_binary(&mut back, &mut read, out.bytes(), LongWidth::Lp64);
        if accepted {
            assert_eq!(result, Ok(archive_in::MAX_DOCUMENT));
            assert_eq!(read, written);
        } else {
            assert_eq!(result.unwrap_err(), "the document is over 1 MiB");
            assert_eq!(read, value(1));
        }
    }
}
