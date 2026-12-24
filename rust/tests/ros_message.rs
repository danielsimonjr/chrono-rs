//! ros::Schema, MessageBuilder and MessageReader against ros-message.csv
//! (src/tests/rust/ros-message.sh): core::Schema, ChROSMessage and ChROSMessageView compiled
//! from their sources. Every blob, message, value and exception text is the same.
use chrono_rs::ros::*;
use std::collections::HashMap;
use std::sync::Arc;

const CSV: &str = include_str!("ros-message.csv");

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(text: &str) -> Vec<u8> {
    (0..text.len() / 2)
        .map(|i| u8::from_str_radix(&text[2 * i..2 * i + 2], 16).unwrap())
        .collect()
}

/// A text as the generator prints it.
fn text(s: &str) -> String {
    s.replace(',', "\t").replace('\n', "|")
}

/// An error text. A CDR error of C++ also has the byte position: only its start is compared.
fn same(got: &str, want: &str, at: &str) {
    if let Some(w) = want.strip_prefix("CDR error: ") {
        let kind = [
            "input truncated",
            "unsupported CDR encapsulation",
            "malformed CDR string",
        ]
        .into_iter()
        .find(|k| w.starts_with(k))
        .unwrap();
        assert_eq!(got, format!("CDR error: {kind}"), "{at}");
    } else {
        assert_eq!(got, want, "{at}");
    }
}

fn result<T>(r: Result<T, FieldError>, show: impl Fn(T) -> String) -> String {
    text(&r.map_or_else(|e| e.to_string(), show))
}

fn schema(types: &str, root: i32) -> Result<Schema, FieldError> {
    let mut b = SchemaBuilder::new();
    for t in types.split('/').filter(|_| !types.is_empty()) {
        let mut parts = t.split(';');
        let index = b.add_type(parts.next().unwrap())?;
        for f in parts {
            let w: Vec<&str> = f.split(' ').collect();
            let field = FieldRecord {
                name: w[0].into(),
                kind: w[1].parse().unwrap(),
                array_kind: w[2].parse().unwrap(),
                array_size: w[3].parse().unwrap(),
                nested_type: w[4].parse().unwrap(),
            };
            b.add_field(index, field)?;
        }
    }
    b.finalize(root)
}

fn schemas() -> HashMap<&'static str, Arc<Schema>> {
    rows("schema")
        .filter_map(|r| Some((r[1], Arc::new(schema(r[2], r[3].parse().unwrap()).ok()?))))
        .collect()
}

fn rows(kind: &'static str) -> impl Iterator<Item = Vec<&'static str>> {
    CSV.lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(move |r| r[0] == kind)
}

#[test]
fn schemas_blobs_and_texts_equal_cpp() {
    let mut built = 0;
    for r in rows("schema") {
        let s = schema(r[2], r[3].parse().unwrap());
        built += usize::from(s.is_ok());
        let got = result(s.and_then(|s| s.encode_blob()), |b| hex(&b));
        assert_eq!(got, r[4], "{}", r[1]);
    }
    assert_eq!(built, rows("text").count());
    let all = schemas();
    for r in rows("text") {
        assert_eq!(text(&all[r[1]].to_text()), r[2], "{}", r[1]);
    }
    for r in rows("blob") {
        let bytes = unhex(r[2]);
        match Schema::decode_blob(&bytes) {
            Ok(s) => {
                // "changed": a padding byte that is not 0 is read and written back as 0.
                let same = s.encode_blob().unwrap() == bytes;
                assert_eq!(r[3], if same { "ok" } else { "changed" }, "{}", r[2]);
            }
            Err(e) => same(&text(&e.to_string()), r[3], r[2]),
        }
    }
}

// TypeRecord (TypeDef with its name and fields), ArrayKind (Shape) and
// kBlobVersion (BLOB_VERSION): every schema that C++ built has the types and
// fields of its specification, and every blob starts with the version.
#[test]
fn type_records_shapes_and_blob_version_equal_cpp() {
    let all = schemas();
    let mut fields = 0;
    let mut kinds = [0; 4];
    for r in rows("schema").filter(|r| all.contains_key(r[1])) {
        let s = &all[r[1]];
        let specs: Vec<&str> = r[2].split('/').filter(|t| !t.is_empty()).collect();
        assert_eq!(s.type_count(), specs.len(), "{}", r[1]);
        for (i, spec) in specs.iter().enumerate() {
            let mut parts = spec.split(';');
            let t: &TypeDef = s.at(i).unwrap();
            assert_eq!(t.name, parts.next().unwrap(), "{}", r[1]);
            let records: Vec<Vec<&str>> = parts.map(|f| f.split(' ').collect()).collect();
            assert_eq!(t.fields.len(), records.len(), "{}", r[1]);
            for (f, w) in t.fields.iter().zip(&records) {
                let size: usize = w[3].parse().unwrap();
                let (code, want) = match w[2] {
                    "0" => (0, Shape::Single),
                    "1" => (1, Shape::Array(size)),
                    "2" => (2, Shape::Sequence(Some(size))),
                    _ => (3, Shape::Sequence(None)),
                };
                assert_eq!((f.name.as_str(), f.shape), (w[0], want), "{}", r[1]);
                kinds[code] += 1;
                fields += 1;
            }
        }
        let blob = unhex(r[4]);
        assert_eq!(
            u16::from_le_bytes([blob[0], blob[1]]),
            BLOB_VERSION,
            "{}",
            r[1]
        );
    }
    assert_eq!(fields, 86);
    assert!(kinds.iter().all(|&n| n > 0), "{kinds:?}");
    // Another version is refused with the C++ text of the blob rows.
    let mut blob = all["root-last"].encode_blob().unwrap();
    blob[0] = (BLOB_VERSION + 1) as u8;
    let text = Schema::decode_blob(&blob).unwrap_err().to_string();
    assert!(text.starts_with("schema error: schema blob version mismatch: got 2, expected 1"));
}

#[test]
fn schema_lookups_equal_cpp() {
    let all = schemas();
    let (s, last) = (&all["all"], &all["root-last"]);
    let bare = Arc::new(Schema::parse("type A\n  uint8 x").unwrap());
    for r in rows("lookup") {
        let kind = || {
            let code: u8 = r[2].parse().unwrap();
            Kind::from_code(code).or((code == 16).then_some(Kind::Msg(0)))
        };
        let got = match r[1] {
            "FindType" => s.find(r[2]).map_or(-1, |i| i as i64).to_string(),
            "TypeCount" => s.type_count().to_string(),
            "RootIndex" => last.root_index().unwrap().to_string(),
            "Root" => last.root().unwrap().name.clone(),
            "At" => result(s.at(r[2].parse().unwrap()), |t| t.name.clone()),
            "EncodeBlob" => result(bare.encode_blob(), |_| String::new()),
            "MessageBuilder" => result(MessageBuilder::root(&bare), |_| String::new()),
            "MessageReader" => result(MessageReader::new(&bare, &[]), |_| String::new()),
            "FieldKindName" => kind().map_or("unknown", Kind::name).to_owned(),
            "IsPrimitive" => u8::from(kind().unwrap().primitive()).to_string(),
            "PrimitiveSize" => result(kind().unwrap().primitive_size(), |n| n.to_string()),
            other => panic!("{other}"),
        };
        assert_eq!(got, r[3], "{r:?}");
    }
    assert_eq!(Kind::from_code(0), None);
}

/// Run calls on `m` until its "up", collecting the errors.
fn set(m: &mut MessageBuilder, calls: &[&str], next: &mut usize, errors: &mut Vec<String>) {
    while *next < calls.len() {
        let index = *next;
        *next += 1;
        let mut w = calls[index].split(' ');
        let name = w.next().unwrap();
        let (path, v, last) = (
            w.next().unwrap_or(""),
            w.next().unwrap_or(""),
            w.next().unwrap_or(""),
        );
        let done = match name {
            "" => Ok(()),
            "up" => return,
            "clear" => {
                m.clear();
                Ok(())
            }
            "nested" => m.nested(path).map(|m| set(m, calls, next, errors)),
            "append" => m.append(path).map(|m| set(m, calls, next, errors)),
            "bool" => m.set_bool(path, v == "1"),
            "int" => m.set_i64(path, v.parse().unwrap()),
            "uint" => m.set_u64(path, v.parse().unwrap()),
            "double" => m.set_f64(path, v.parse().unwrap()),
            "time" => m.set_time(path, v.parse().unwrap()),
            "string" => m.set_string(path, v),
            "strings" if v == "-" => m.set_strings(path, &[]),
            "strings" => m.set_strings(path, &v.split('/').collect::<Vec<_>>()),
            "blob" | "blobcopy" => m.set_blob(path, &unhex(last), v.parse().unwrap()),
            "bytes" => m.set_bytes(path, &unhex(v)),
            other => panic!("{other}"),
        };
        if let Err(e) = done {
            errors.push(format!("{index},{}", text(&e.to_string())));
        }
    }
}

#[test]
fn built_messages_and_errors_equal_cpp() {
    let all = schemas();
    for r in rows("build") {
        let mut m = MessageBuilder::root(&all[r[2]]).unwrap();
        let calls: Vec<&str> = r[3].split(';').collect();
        let mut errors = Vec::new();
        set(&mut m, &calls, &mut 0, &mut errors);
        assert_eq!(result(m.encode(), |b| hex(&b)), r[4], "{}", r[1]);
        assert_eq!(m.describe_type(), all[r[2]].to_text());
        assert_eq!(m.schema().root_index(), Some(m.type_index()));
        // The rows come in the order of the failures; a failure inside a nested message
        // has a higher index than the call that went in.
        let want: Vec<String> = rows("fail")
            .filter(|f| f[1] == r[1])
            .map(|f| format!("{},{}", f[2], f[3]))
            .collect();
        assert_eq!(errors, want, "{}", r[1]);
    }
}

#[test]
fn read_values_and_errors_equal_cpp() {
    let all = schemas();
    let mut values = 0;
    for r in rows("read") {
        let bytes = unhex(r[3]);
        let mut at = vec![MessageReader::new(&all[r[2]], &bytes).unwrap()];
        assert_eq!(at[0].describe_type(), at[0].schema().to_text());
        let want: Vec<_> = rows("got").filter(|g| g[1] == r[1]).collect();
        let calls: Vec<&str> = r[4].split(';').collect();
        assert_eq!(want.len(), calls.len());
        for (call, want) in calls.iter().zip(&want) {
            let mut w = call.split(' ');
            let (name, path) = (w.next().unwrap(), w.next().unwrap_or(""));
            let m = at.last().unwrap().clone();
            let number = |v: f64| {
                assert_eq!(v, want[3].parse::<f64>().unwrap(), "{} {call}", r[1]);
                want[3].to_owned()
            };
            let got = match name {
                "bool" => m.bool(path).map(|v| u8::from(v).to_string()),
                "int" => m.i64(path).map(|v| v.to_string()),
                "uint" => m.u64(path).map(|v| v.to_string()),
                "double" => m.f64(path).map(number),
                "time" => m.time_sec(path).map(number),
                "string" => m.string(path),
                "strings" => m.strings(path).map(|v| v.join("/")),
                "count" => m.count(path).map(|v| v.to_string()),
                "blob" => m.blob(path).map(|b: BlobView| {
                    assert_eq!(b.size_bytes(), b.data.len());
                    format!("{} {} {}", b.count, b.element_size, hex(b.data))
                }),
                "message" => {
                    let index = w.next().map_or(0, |i| i.parse().unwrap());
                    m.message(path, index).map(|inner| {
                        at.push(inner);
                        "in".to_owned()
                    })
                }
                "up" => {
                    at.pop();
                    Ok("out".to_owned())
                }
                other => panic!("{other}"),
            };
            let place = format!("{} {call}", r[1]);
            match got {
                Ok(v) => {
                    assert_eq!(v, want[3], "{place}");
                    values += 1;
                }
                Err(e) => same(&text(&e.to_string()), want[3], &place),
            }
        }
    }
    assert!(values > 150, "{values}");
}

#[test]
fn hostile_schemas_and_messages_are_refused() {
    // A type that holds itself, on which C++ overflows its stack.
    let itself = Arc::new(schema("A;x 16 0 0 0;n 5 0 0 -1", 0).unwrap());
    let mut m = MessageBuilder::root(&itself).unwrap();
    assert!(matches!(m.encode(), Err(FieldError::Mismatch(_))));
    assert!(m.set_i64(&["x"; 40].join("."), 1).is_err());
    let bytes = [0, 1, 0, 0, 1, 2, 3, 4];
    let r = MessageReader::new(&itself, &bytes).unwrap();
    assert!(matches!(r.u64("n"), Err(FieldError::Mismatch(_))));
    assert!(r.u64(&["x"; 40].join(".")).is_err());
    assert!(itself.decode("A", &bytes).is_err());
    // Fixed arrays far above any message, and four billion messages without a field.
    let huge = Arc::new(schema("A;x 13 1 4294967295 -1", 0).unwrap());
    let m = MessageBuilder::root(&huge).unwrap();
    assert!(matches!(m.encode(), Err(FieldError::Range(_))));
    let r = MessageReader::new(&huge, &bytes).unwrap();
    assert_eq!(r.blob("x").err(), Some(FieldError::Cdr(CdrError::Short)));
    let none = Arc::new(schema("A;x 16 1 4294967295 1;n 5 0 0 -1/B", 0).unwrap());
    let m = MessageBuilder::root(&none).unwrap();
    assert!(matches!(m.encode(), Err(FieldError::Range(_))));
    let r = MessageReader::new(&none, &bytes).unwrap();
    assert!(matches!(r.u64("n"), Err(FieldError::Range(_))));
    assert!(matches!(
        none.decode("A", &bytes),
        Err(FieldError::Range(_))
    ));
    // A string array that counts more strings than the data holds.
    let strings = Arc::new(schema("A;x 14 3 0 -1", 0).unwrap());
    let r = MessageReader::new(&strings, &[0, 1, 0, 0, 255, 255, 255, 255]).unwrap();
    assert_eq!(r.strings("x").err(), Some(FieldError::Cdr(CdrError::Short)));
    // The size limit of an encoded message: exactly its size, and one byte less.
    let bytes = Arc::new(schema("A;x 5 1 100 -1", 0).unwrap());
    let m = MessageBuilder::root(&bytes).unwrap();
    assert_eq!(m.encode_within(104).unwrap().len(), 104);
    assert!(m.encode_within(103).is_err());
    // A fixed array of no elements in the interface text, and blob bytes that do not fit.
    assert!(matches!(
        Schema::parse("type A\n  uint8[0] x"),
        Err(FieldError::Syntax(_))
    ));
    let mut m = m.clone();
    assert!(matches!(
        m.set_blob("x", &[0; 99], 100),
        Err(FieldError::Mismatch(_))
    ));
}

#[test]
fn a_standard_type_is_the_schema_of_one_message() {
    let header = Schema::standard().rooted("std_msgs/msg/Header").unwrap();
    assert_eq!((header.root_index(), header.type_count()), (Some(0), 2));
    let again = Arc::new(Schema::decode_blob(&header.encode_blob().unwrap()).unwrap());
    assert_eq!(
        again.to_text(),
        Schema::standard().describe("std_msgs/msg/Header").unwrap()
    );
    let mut m = MessageBuilder::root(&again).unwrap();
    m.set_time("stamp", 1.5).unwrap();
    m.set_string("frame_id", "map").unwrap();
    let bytes = m.encode().unwrap();
    let mut standard = MessageBuilder::standard("std_msgs/msg/Header").unwrap();
    standard.set_time("stamp", 1.5).unwrap();
    standard.set_string("frame_id", "map").unwrap();
    assert_eq!(bytes, standard.encode().unwrap());
    let r = MessageReader::new(&again, &bytes).unwrap();
    assert_eq!(
        (r.time_sec("stamp"), r.string("frame_id")),
        (Ok(1.5), Ok("map".into()))
    );
}
