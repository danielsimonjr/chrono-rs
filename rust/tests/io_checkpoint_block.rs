//! ChCheckpointWriter, ChCheckpointReader and the block lines of ChCheckpointASCII against
//! src/tests/rust/io-checkpoint-block.sh: the WriteBlock text byte for byte, the values read
//! back to the bit and the messages of the failures.
use chrono_rs::{
    chrono_io::checkpoint_block::{
        CheckpointEntry, CheckpointError, CheckpointReader, CheckpointWriter, MAX_BYTES,
        MAX_ENTRIES, MAX_TEXT,
    },
    math::{Quat, Vec3},
};

const TABLE: &str = include_str!("io-checkpoint-block.txt");

fn line(kind: &str, name: &str) -> &'static str {
    let prefix = format!("{kind} {name} ");
    let found = TABLE.lines().find_map(|l| l.strip_prefix(prefix.as_str()));
    found.unwrap_or_else(|| panic!("{prefix}"))
}

fn inner() -> CheckpointWriter {
    let mut w = CheckpointWriter::default();
    w.write(2.5).unwrap();
    w.write_bytes(&[0xde, 0xad]).unwrap();
    w
}

fn main_writer() -> CheckpointWriter {
    let mut w = CheckpointWriter::default();
    for v in [0.1, -0.0, 1e300, -1.0 / 3.0, -2.5e-308] {
        w.write(v).unwrap();
    }
    w.write_int(42).unwrap();
    w.write_int(-7).unwrap();
    w.write_int(9007199254740993).unwrap();
    w.write_vec3(Vec3::new(1., -2.25, 1e-9)).unwrap();
    w.write_quat(Quat {
        w: 0.5,
        x: 0.5,
        y: -0.5,
        z: 0.5,
    })
    .unwrap();
    w.write_values(&[]).unwrap();
    w.write_values(&[3., 0.125, -1e-300]).unwrap();
    w.write_matrix(2, 3, &[1., 4., 2., 5., 3., 6.]).unwrap();
    w.write_bytes(&[]).unwrap();
    w.write_bytes(&[0x00, 0x0f, 0xf0, 0xff, 0x7a]).unwrap();
    w.write_block(&inner()).unwrap();
    w.write_block(&CheckpointWriter::default()).unwrap();
    w.write_indexed_blocks(4, |i, b| {
        if i == 1 || i == 3 {
            b.write(10. * i as f64)?;
            b.write_vec3(Vec3::new(i as f64, 0., -1.))?;
        }
        Some(())
    })
    .unwrap();
    w
}

fn hex(bytes: &[u8]) -> String {
    format!(
        "x{}",
        bytes.iter().map(|b| format!("{b:02x}")).collect::<String>()
    )
}

// A number as the shortest text that reads back to the same bits; the C++ table prints 17
// digits, which this normalizes.
fn g(v: f64) -> String {
    format!("{v:?}")
}

fn normalized(text: &str) -> String {
    let token = |t: &str| t.parse::<f64>().map_or(t.to_string(), g);
    text.split(' ').map(token).collect::<Vec<_>>().join(" ")
}

#[test]
fn writer_text_equals_cpp() {
    assert_eq!(
        CheckpointWriter::default().to_text(),
        line("block", "empty")
    );
    let w = main_writer();
    assert_eq!(w.to_text(), line("block", "main"));
    let counts: Vec<&str> = line("count", "main").split(' ').collect();
    assert_eq!(counts, [w.entries().len().to_string().as_str(), "0", "1"]);
    assert!(!w.is_empty() && CheckpointWriter::default().is_empty());
    assert_eq!(w.entries()[0], CheckpointEntry::Number(0.1));
    let mut tiny = CheckpointWriter::default();
    tiny.write(f64::from_bits(1)).unwrap();
    tiny.write(-1e-310).unwrap();
    assert_eq!(tiny.to_text(), line("block", "subnormal"));
}

#[test]
fn reader_values_equal_cpp() {
    let mut r = CheckpointReader::parse(&main_writer().to_text(), false).unwrap();
    let mut out: Vec<String> = Vec::new();
    for _ in 0..5 {
        out.push(g(r.read().unwrap()));
    }
    for _ in 0..3 {
        out.push(g(r.read_int().unwrap() as f64));
    }
    let v = r.read_vec3().unwrap();
    out.extend([v.x, v.y, v.z].map(g));
    let q = r.read_quat().unwrap();
    out.extend([q.w, q.x, q.y, q.z].map(g));
    let (e, f) = (r.read_values().unwrap(), r.read_values().unwrap());
    out.extend([e.len().to_string(), f.len().to_string()]);
    out.extend(f.iter().map(|&x| g(x)));
    let (rows, cols, m) = r.read_matrix(None, None).unwrap();
    out.extend([rows.to_string(), cols.to_string()]);
    out.extend(m.iter().map(|&x| g(x)));
    out.push(hex(&r.read_bytes().unwrap()));
    out.push(hex(&r.read_bytes().unwrap()));
    let (mut nested, none) = (r.read_block().unwrap(), r.read_block().unwrap());
    out.push(g(nested.read().unwrap()));
    out.push(hex(&nested.read_bytes().unwrap()));
    out.push(u8::from(nested.is_at_end()).to_string());
    out.push(u8::from(none.is_at_end()).to_string());
    r.read_indexed_blocks(4, |i, b| {
        let s = b.read()?;
        let p = b.read_vec3()?;
        out.extend([i.to_string(), g(s), g(p.x), g(p.y), g(p.z)]);
        Ok(())
    })
    .unwrap();
    out.push(u8::from(r.is_at_end()).to_string());
    assert_eq!(normalized(&out.join(" ")), normalized(line("read", "main")));
    r.check_at_end().unwrap();
}

fn message(result: Result<(), CheckpointError>) -> String {
    result.err().map_or("none".into(), |e| e.to_string())
}

#[test]
fn failures_give_the_cpp_messages() {
    let parse = |text: &str| CheckpointReader::parse(text, false).unwrap();
    type Case<'a> = Box<dyn Fn() -> Result<(), CheckpointError> + 'a>;
    let cases: [(&str, Case<'_>); 13] = [
        (
            "number-from-bytes",
            Box::new(|| parse("1 xab").read().map(drop)),
        ),
        (
            "bytes-from-number",
            Box::new(|| parse("1 2.5").read_bytes().map(drop)),
        ),
        (
            "past-end",
            Box::new(|| parse("2 1 2").read_vec3().map(drop)),
        ),
        (
            "nested-past-end",
            Box::new(|| parse("3 5 1 2").read_block().map(drop)),
        ),
        (
            "index-range",
            Box::new(|| parse("4 1 7 1 0.5").read_indexed_blocks(4, |_, b| b.read().map(drop))),
        ),
        (
            "unread-in-indexed",
            Box::new(|| {
                parse("5 1 2 2 0.5 0.25").read_indexed_blocks(4, |_, b| b.read().map(drop))
            }),
        ),
        (
            "unread",
            Box::new(|| {
                let mut r = parse("2 1 2");
                r.read()?;
                r.check_at_end()
            }),
        ),
        (
            "matrix-dimensions",
            Box::new(|| {
                parse("4 1 2 0.5 0.25")
                    .read_matrix(Some(2), Some(2))
                    .map(drop)
            }),
        ),
        (
            "vector-dimensions",
            Box::new(|| parse("4 1 2 0.5 0.25").read_matrix(None, Some(1)).map(drop)),
        ),
        (
            "number-overflow",
            Box::new(|| CheckpointReader::parse("1 1e400", true).map(drop)),
        ),
        (
            "number-underflow",
            Box::new(|| CheckpointReader::parse("1 -0.1e-400", true).map(drop)),
        ),
        (
            "truncated",
            Box::new(|| CheckpointReader::parse("3 1 2", false).map(drop)),
        ),
        (
            "subnormal",
            Box::new(|| CheckpointReader::parse(line("block", "subnormal"), true).map(drop)),
        ),
    ];
    for (name, case) in cases {
        assert_eq!(message(case()), line("error", name), "{name}");
    }
    // The documented behaviour reads the subnormal numbers back exactly.
    let mut r = CheckpointReader::parse(line("block", "subnormal"), false).unwrap();
    assert_eq!(r.read().unwrap(), f64::from_bits(1));
    assert_eq!(r.read().unwrap(), -1e-310);
    assert_eq!(
        CheckpointError::fail("x").to_string(),
        "Checkpoint data does not match: x"
    );
}

#[test]
fn rejections_leave_the_state_unchanged() {
    let mut r = CheckpointReader::parse("3 1 xff 2", false).unwrap();
    assert_eq!(r.next_entry(false).unwrap(), CheckpointEntry::Number(1.));
    let before = r.clone();
    assert!(r.next_entry(false).is_err());
    assert!(r.read_vec3().is_err());
    assert!(r.read_values().is_err());
    assert!(r.read_block().is_err());
    assert_eq!(r, before);
    assert_eq!(r.position(), 1);
    assert_eq!(
        r.next_entry(true).unwrap(),
        CheckpointEntry::Bytes(vec![0xff])
    );
    let mut r = CheckpointReader::parse("5 1 3 2 0.5 0.25", false).unwrap();
    let before = r.clone();
    assert!(r.read_indexed_blocks(4, |_, b| b.read().map(drop)).is_err());
    assert_eq!(r, before);
    assert_eq!(CheckpointReader::default().entries().len(), 0);
    let mut given = CheckpointReader::new(vec![CheckpointEntry::Number(1.)]);
    assert_eq!((given.read(), given.is_at_end()), (Ok(1.), true));
    // Malformed lines.
    for bad in [
        "",
        "   ",
        "1 0 999",
        "0 x",
        "1 x123",
        "1 x1g",
        "x",
        "2 1 nope",
        "1 xabc",
        "1 xzz",
        "-1",
        "1 x+f",
        "1 xé",
        "1 1.5abc",
        "1 1e400",
        "1 -1e400",
        "1 -0.1e-400",
    ] {
        assert_eq!(
            CheckpointReader::parse(bad, false),
            Err(CheckpointError::Malformed),
            "{bad}"
        );
    }
    // The values that WriteBlock writes for infinite numbers and zeros are numbers.
    let mut r = CheckpointReader::parse("5 inf -inf nan 0e-400 -0", false).unwrap();
    assert_eq!(r.read(), Ok(f64::INFINITY));
    assert_eq!(r.read(), Ok(f64::NEG_INFINITY));
    assert!(r.read().unwrap().is_nan());
    assert_eq!(r.read_values(), Ok(vec![]));
    // A row vector is not a column vector, and the reader stays where it was.
    let mut r = CheckpointReader::parse("4 1 2 0.5 0.25", false).unwrap();
    assert!(r.read_matrix(Some(2), None).is_err());
    assert_eq!(r.position(), 0);
    assert_eq!(r.read_matrix(Some(1), None), Ok((1, 2, vec![0.5, 0.25])));
    // An integral read truncates toward zero, as the C++ static_cast.
    let mut r = CheckpointReader::parse("3 2.7 -2.7 1e300", false).unwrap();
    let whole = [r.read_int(), r.read_int(), r.read_int()];
    assert_eq!(whole, [Ok(2), Ok(-2), Ok(i64::MAX)]);
    // A count that is negative, fractional or above the limit.
    for bad in ["2 1.5 3", "2 -1 3", "2 nan 3", "2 2097152 3"] {
        let mut r = CheckpointReader::parse(bad, false).unwrap();
        assert_eq!(
            r.read_values(),
            Err(CheckpointError::fail("not enough data"))
        );
        assert!(r.read_block().is_err());
        assert_eq!(r.position(), 0, "{bad}");
    }
    // The first index above the objects, and negative ones in the six digits of a C++ stream.
    for (line, index) in [
        ("4 1 4 1 0.5", "4"),
        ("4 1 -2.5 1 0.5", "-2.5"),
        ("4 1 -1234567.5 1 0.5", "-1.23457e+06"),
    ] {
        let mut r = CheckpointReader::parse(line, false).unwrap();
        let message = format!("block index {index} out of range (4 objects)");
        assert_eq!(
            r.read_indexed_blocks(4, |_, b| b.read().map(drop)),
            Err(CheckpointError::fail(&message))
        );
    }
    let over = format!("{} 1", MAX_ENTRIES + 1);
    let refused = CheckpointReader::parse(&over, false);
    assert_eq!(refused, Err(CheckpointError::Malformed));
    let long = " ".repeat(MAX_TEXT + 1);
    assert_eq!(
        CheckpointReader::parse(&long, false),
        Err(CheckpointError::Malformed)
    );
    assert!(CheckpointReader::parse("0", false).unwrap().is_at_end());
    assert!(CheckpointReader::parse("", true).unwrap().is_at_end());
    let mut legacy = CheckpointReader::parse("1 0 999", true).unwrap();
    assert_eq!(legacy.read(), Ok(0.));
    assert!(legacy.is_at_end());
    // Writer limits: a refused write leaves the writer unchanged.
    let mut w = CheckpointWriter::default();
    assert!(w.write_matrix(2, 2, &[1., 2., 3.]).is_none());
    assert!(w.write_values(&vec![0.; MAX_ENTRIES]).is_none());
    assert!(w.is_empty());
    w.write_values(&vec![0.; MAX_ENTRIES - 1]).unwrap();
    assert_eq!(w.entries().len(), MAX_ENTRIES);
    // Room for the count and the index of a block, but not for the block.
    w.rewind(MAX_ENTRIES - 3).unwrap();
    assert!(w.write_indexed_blocks(1, |_, b| b.write(1.)).is_none());
    assert_eq!(w.entries().len(), MAX_ENTRIES - 3);
    w.write_vec3(Vec3::X).unwrap();
    assert!(w.write(1.).is_none());
    assert!(w.write_indexed_blocks(2, |_, b| b.write(1.)).is_none());
    assert_eq!(w.entries().len(), MAX_ENTRIES);
    // The longest line that a writer gives is read back.
    let mut longest = CheckpointWriter::default();
    longest.write_bytes(&vec![0xa5; MAX_BYTES]).unwrap();
    assert!(longest.write_bytes(&[1]).is_none());
    let mut over = CheckpointWriter::default();
    over.write_bytes(&[1]).unwrap();
    assert!(over.write_block(&longest).is_none());
    assert_eq!(over.entries().len(), 1);
    longest
        .write_values(&vec![-2.5e-308; MAX_ENTRIES - 2])
        .unwrap();
    let text = longest.to_text();
    assert!(
        text.len() > 30 << 20 && text.len() <= MAX_TEXT,
        "{}",
        text.len()
    );
    let mut back = CheckpointReader::parse(&text, false).unwrap();
    assert_eq!(back.read_bytes().unwrap().len(), MAX_BYTES);
    assert_eq!(back.read_values().unwrap().len(), MAX_ENTRIES - 2);
    assert!(back.is_at_end());
    // A block given as its line is the same as the block, and a refused line changes nothing.
    let mut nested = CheckpointWriter::default();
    nested.write(0.5).unwrap();
    nested.write_bytes(&[7, 8]).unwrap();
    let (mut a, mut b) = (nested.clone(), nested.clone());
    a.write_block(&nested).unwrap();
    b.write_block_text(&nested.to_text()).unwrap();
    assert_eq!(a, b);
    let one = format!("1 x{}", "00".repeat(MAX_BYTES - 3));
    for bad in ["2 1", "2 xaa nope", "x", "1 0 999", &one] {
        assert!(b.write_block_text(bad).is_none());
        assert_eq!(a, b);
    }
    let full = format!("{} 1", MAX_ENTRIES - a.entries().len());
    assert!(b.write_block_text(&full).is_none());
    b.write_block_text(&format!("1 x{}", "00".repeat(MAX_BYTES - 4)))
        .unwrap();
    // A rewind frees the bytes of the entries that it removes.
    assert!(b.rewind(b.entries().len() + 1).is_none());
    b.rewind(a.entries().len()).unwrap();
    assert_eq!(a, b);
    let mut r = CheckpointReader::new(a.entries().to_vec());
    r.read().unwrap();
    r.read_bytes().unwrap();
    assert!(r.rewind(3).is_none());
    assert_eq!(r.read_block_text().unwrap(), nested.to_text());
    r.rewind(2).unwrap();
    assert_eq!(r.read_block().unwrap().entries(), nested.entries());
    let copy = CheckpointWriter::from_entries(longest.entries().to_vec()).unwrap();
    assert_eq!(copy, longest);
    let too_many = vec![CheckpointEntry::Number(0.); MAX_ENTRIES + 1];
    assert!(CheckpointWriter::from_entries(too_many).is_none());
}
