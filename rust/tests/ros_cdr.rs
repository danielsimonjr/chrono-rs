//! core::CdrWriter and core::CdrReader against src/tests/rust/ros-cdr.sh: the bytes of a
//! stream with every scalar type, a string, raw bytes, a blob and an alignment, with and
//! without the encapsulation header, the values, positions and remaining counts read
//! back, and the errors of truncated and malformed streams. Exact.

use chrono_rs::ros::{CdrError, CdrReader, CdrWriter};

const CSV: &str = include_str!("ros-cdr.csv");

fn rows(kind: &str) -> Vec<Vec<&'static str>> {
    CSV.lines()
        .filter(|l| l.starts_with(kind) && l.as_bytes().get(kind.len()) == Some(&b','))
        .map(|l| l.split(',').skip(1).collect())
        .collect()
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn write(mut w: CdrWriter) -> CdrWriter {
    w.bool(true);
    w.i16(-2);
    w.u8(200);
    w.u64(u64::MAX);
    w.i8(-7);
    w.u16(65535);
    w.i32(-123456789);
    w.u32(4_000_000_000);
    w.i64(i64::MIN);
    w.f32(0.1);
    w.f64(-1.0 / 3.0);
    w.string("hi").unwrap();
    w.bytes(&[9, 8, 7]);
    w.blob(&[9, 8]).unwrap();
    w.align(8);
    w.string("").unwrap();
    w.bool(false);
    w
}

/// The values of the stream as the reference prints them, with position and remaining.
fn read(r: &mut CdrReader) -> Result<Vec<String>, CdrError> {
    let mut out = Vec::new();
    let mut row = |kind: &str, v: String, r: &CdrReader| {
        out.push(format!("{kind},{v},{},{}", r.position(), r.remaining()));
    };
    let b = r.bool()?;
    row("bool", u8::from(b).to_string(), r);
    let v = r.i16()?;
    row("i16", v.to_string(), r);
    let v = r.u8()?;
    row("u8", v.to_string(), r);
    let v = r.u64()?;
    row("u64", v.to_string(), r);
    let v = r.i8()?;
    row("i8", v.to_string(), r);
    let v = r.u16()?;
    row("u16", v.to_string(), r);
    let v = r.i32()?;
    row("i32", v.to_string(), r);
    let v = r.u32()?;
    row("u32", v.to_string(), r);
    let v = r.i64()?;
    row("i64", v.to_string(), r);
    let v = r.f32()?;
    row("f32", format!("{v:.9}").trim_end_matches('0').to_owned(), r);
    let v = r.f64()?;
    row("f64", format!("{v:.17}"), r);
    let s = r.string()?;
    row("string", hex(s.as_bytes()), r);
    let s = r.take(3)?;
    row("bytes", hex(s), r);
    let s = r.blob()?;
    row("blob", hex(s), r);
    r.align(8)?;
    row("align", "8".into(), r);
    let s = r.string()?;
    row("string", hex(s.as_bytes()), r);
    let b = r.bool()?;
    row("bool", u8::from(b).to_string(), r);
    Ok(out)
}

#[test]
fn streams_match_the_compiled_cdr_writer_and_reader() {
    for (case, w) in [
        ("all", CdrWriter::new()),
        ("bare", CdrWriter::without_encapsulation()),
    ] {
        let want = rows("write").into_iter().find(|r| r[0] == case).unwrap();
        let w = write(w);
        assert_eq!(w.bytes_written().to_string(), want[1]);
        let bytes = w.finish();
        assert_eq!(hex(&bytes), want[2], "{case}");
        let mut r = if case == "all" {
            CdrReader::new(&bytes).unwrap()
        } else {
            CdrReader::without_encapsulation(&bytes)
        };
        let got = read(&mut r).unwrap();
        let expected: Vec<String> = rows("read")
            .into_iter()
            .filter(|r| r[0] == case)
            .map(|r| r[2..].join(","))
            .collect();
        // The f32 row prints %.9g: 0.100000001.
        assert_eq!(got.len(), expected.len());
        for (g, e) in got.iter().zip(&expected) {
            if e.starts_with("f32") {
                let (gv, ev): (Vec<&str>, Vec<&str>) =
                    (g.split(',').collect(), e.split(',').collect());
                assert_eq!(gv[1].parse::<f32>().unwrap(), ev[1].parse::<f32>().unwrap());
                assert_eq!(gv[2..], ev[2..]);
            } else if e.starts_with("f64") {
                let (gv, ev): (Vec<&str>, Vec<&str>) =
                    (g.split(',').collect(), e.split(',').collect());
                assert_eq!(gv[1].parse::<f64>().unwrap(), ev[1].parse::<f64>().unwrap());
                assert_eq!(gv[2..], ev[2..]);
            } else {
                assert_eq!(g, e, "{case}");
            }
        }
    }
}

#[test]
fn skips_and_errors_match_the_compiled_reader() {
    let bytes = write(CdrWriter::new()).finish();
    let skip = &rows("read").into_iter().find(|r| r[0] == "skip").unwrap();
    let mut r = CdrReader::new(&bytes).unwrap();
    r.skip(3).unwrap();
    assert_eq!(
        (r.position().to_string(), r.remaining().to_string()),
        (skip[4].to_owned(), skip[5].to_owned())
    );
    assert_eq!(r.skip(bytes.len()), Err(CdrError::Short));
    assert_eq!(r.position(), 7);
    // The C++ message names the error; here the kind.
    let kind = |text: &str| {
        if text == "ok" {
            None
        } else if text.contains("input truncated") {
            Some(CdrError::Short)
        } else if text.contains("encapsulation") {
            Some(CdrError::Encapsulation)
        } else if text.contains("NUL") {
            Some(CdrError::String)
        } else {
            panic!("{text}")
        }
    };
    let errors = rows("error");
    let mut truncated = 0;
    for e in errors.iter().filter(|e| e[0] == "truncated") {
        let n: usize = e[1].parse().unwrap();
        let part = &bytes[..n];
        let got = CdrReader::new(part).and_then(|mut r| read(&mut r)).err();
        assert_eq!(got, kind(e[2]), "{n}");
        truncated += 1;
    }
    assert_eq!(truncated, bytes.len());
    let mut wrong = bytes.clone();
    wrong[1] = 0;
    let e = errors.iter().find(|e| e[0] == "encapsulation").unwrap();
    assert_eq!(CdrReader::new(&wrong).err(), kind(e[2]));
    let e = errors.iter().find(|e| e[0] == "nonul").unwrap();
    let nonul = [0, 1, 0, 0, 2, 0, 0, 0, b'a', b'b'];
    assert_eq!(CdrReader::new(&nonul).unwrap().string().err(), kind(e[2]));
    // A length of 0 reads as the empty string (ChROSCdr.cpp:217).
    let empty = [0, 1, 0, 0, 0, 0, 0, 0];
    let mut r = CdrReader::new(&empty).unwrap();
    assert_eq!(r.string(), Ok(String::new()));
    assert_eq!(r.remaining(), 0);
}

/// ReadString keeps every byte before the last NUL (ChROSCdr.cpp:226): a NUL inside and
/// bytes that are not UTF-8. A string without its NUL throws before the read position
/// passes the text, so the position stays after the length.
#[test]
fn strings_keep_the_bytes_that_the_compiled_reader_keeps() {
    let inner = [0, 1, 0, 0, 4, 0, 0, 0, b'a', 0, b'b', 0];
    let mut r = CdrReader::new(&inner).unwrap();
    assert_eq!(r.string().as_deref(), Ok("a\0b"));
    assert_eq!(r.remaining(), 0);
    let mut r = CdrReader::new(&inner).unwrap();
    assert_eq!(r.string_bytes(), Ok(&b"a\0b"[..]));
    let latin = [0, 1, 0, 0, 2, 0, 0, 0, 0xff, 0];
    let mut r = CdrReader::new(&latin).unwrap();
    assert_eq!(r.string_bytes(), Ok(&[0xff][..]));
    assert_eq!(r.position(), 10);
    // Text that is not UTF-8 has no Rust String: refused with the position unchanged.
    let mut r = CdrReader::new(&latin).unwrap();
    assert_eq!(r.string(), Err(CdrError::String));
    assert_eq!(r.position(), 4);
    let nonul = [0, 1, 0, 0, 2, 0, 0, 0, b'a', b'b'];
    let mut r = CdrReader::new(&nonul).unwrap();
    assert_eq!(r.string_bytes(), Err(CdrError::String));
    assert_eq!(r.position(), 8);
    let mut r = CdrReader::new(&nonul).unwrap();
    assert_eq!(r.string(), Err(CdrError::String));
    assert_eq!(r.position(), 8);
}
