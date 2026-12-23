//! ChOutputFMU and AddFmuVisualShapes of chrono_fmi/fmi2/ChFmuForgeExport.h
//! against fmi2-visual-shapes.sh: the exported description rows, the values of
//! the getters, the moved frames and the refusals of the compiled class.
//! Frames agree within 1e-15 m (or 1e-15 for quaternion components); the
//! description rows and archived values agree exactly.
use chrono_rs::fmi3::{Causality as C, Exporter, Value, Variability as V, Version};
use chrono_rs::fmi_output::*;
use chrono_rs::math::{Frame, Quat, Vec3};

fn rows(case: &str, kind: &str) -> Vec<Vec<String>> {
    include_str!("fmi2-visual-shapes.csv")
        .lines()
        .filter_map(|line| {
            let fields: Vec<&str> = line
                .splitn(if kind == "get" { 4 } else { usize::MAX }, ',')
                .collect();
            (fields[0] == case && fields[1] == kind)
                .then(|| fields[2..].iter().map(|s| s.to_string()).collect())
        })
        .collect()
}

fn exporter() -> Exporter {
    Exporter::new(Version::Fmi2, "probe", "probe-guid", true, false)
}

fn var_rows(e: &Exporter) -> Vec<Vec<String>> {
    e.description()
        .unwrap()
        .rows()
        .into_iter()
        .filter(|r| r[0] == "var")
        .map(|r| r[1..].to_vec())
        .collect()
}

fn inner() -> Member {
    Member::Object(vec![
        Entry::new("a", Member::Real(1.5)),
        Entry::new(
            "list",
            Member::Array(vec![Member::Real(2.), Member::Real(-3.25)]),
        ),
    ])
}

/// The members of the C++ Outer of the generator, in its order.
fn outer() -> Vec<Entry> {
    vec![
        Entry::new("x", Member::Real(0.125)),
        Entry::new("f", Member::Float(0.1)),
        Entry::new("flag", Member::Bool(true)).with(C::Input, V::Discrete),
        Entry::new("count", Member::Int(-7)).with(C::Parameter, V::Fixed),
        Entry::new("letter", Member::Char(b'A' as i8)).with(C::Local, V::Discrete),
        Entry::new("big", Member::Unsigned(4_000_000_000)).with(C::Local, V::Tunable),
        Entry::new("wide", Member::UnsignedLong(5_000_000_000)).with(C::Local, V::Discrete),
        Entry::new("huge", Member::UnsignedLong(12_345_678_901_234)).with(C::Local, V::Constant),
        Entry::new("label", Member::Text("tag 7".into())).with(C::Parameter, V::Fixed),
        Entry::new("gain", Member::Real(2.)).with(C::Parameter, V::Tunable),
        Entry::new("in", Member::Real(3.)).with(C::Input, V::Continuous),
        Entry::new("inner", inner()),
        Entry::new("nested", Member::Array(vec![inner(), inner()])),
    ]
}

#[test]
fn archived_members_match_choutputfmu() {
    let mut e = exporter();
    let entries = [
        Entry::new("root_x", Member::Real(-0.5)),
        Entry::new("outer", Member::Object(outer())),
        Entry::new("root_f", Member::Float(0.25)),
        Entry::new("mode", Member::Enum),
    ];
    let added = write_members(&mut e, &entries).unwrap();
    assert_eq!(added.len(), 22);
    assert_eq!(var_rows(&e), rows("archive", "var"));
    let gets = rows("archive", "get");
    assert_eq!(gets.len(), 23);
    for row in &gets {
        let (name, want) = (&row[0], &row[1]);
        match e.value(name).unwrap() {
            Value::Real(x) => assert_eq!(*x, want.parse::<f64>().unwrap(), "{name}"),
            Value::Integer(i) => assert_eq!(i.to_string(), *want, "{name}"),
            Value::Boolean(b) => assert_eq!(u8::from(*b).to_string(), *want, "{name}"),
            Value::Text(s) => assert_eq!(s, want, "{name}"),
        }
    }
}

#[test]
fn refusals_leave_the_exporter_unchanged() {
    // A continuous Integer, as the compiled class refuses after adding "bad.before".
    let mut e = exporter();
    let bad = Entry::new(
        "bad",
        Member::Object(vec![
            Entry::new("before", Member::Real(1.)),
            Entry::new("n", Member::Int(2)),
        ]),
    );
    let message = &rows("archive-integer", "reject")[0][0];
    assert_eq!(write_members(&mut e, &[bad]), Err(message.clone()));
    assert_eq!(e.len(), 1);
    // A duplicate name, nesting past MAX_DEPTH and an FMI 3 exporter.
    let x = Entry::new("x", Member::Real(1.));
    assert!(write_members(&mut e, &[x.clone(), x.clone()]).is_err());
    // MAX_DEPTH levels pass (checked on a copy), one more is refused.
    let mut deep = Member::Real(1.);
    for _ in 0..MAX_DEPTH {
        deep = Member::Object(vec![Entry::new("o", deep)]);
    }
    assert_eq!(
        write_members(&mut e.clone(), &[Entry::new("o", deep.clone())]).map(|v| v.len()),
        Ok(1)
    );
    deep = Member::Object(vec![Entry::new("o", deep)]);
    assert!(write_members(&mut e, &[Entry::new("o", deep)]).is_err());
    let mut fmi3 = Exporter::new(Version::Fmi3, "probe", "probe-guid", true, false);
    assert!(write_members(&mut fmi3, std::slice::from_ref(&x)).is_err());
    assert_eq!((e.len(), fmi3.len()), (1, 1));
    assert_eq!(write_members(&mut e, &[x]).unwrap(), [".x"]);
}

fn frame(v: &[String]) -> Frame {
    let n: Vec<f64> = v.iter().map(|s| s.parse().unwrap()).collect();
    Frame {
        position: Vec3::new(n[0], n[1], n[2]),
        rotation: Quat {
            w: n[3],
            x: n[4],
            y: n[5],
            z: n[6],
        },
    }
}

fn items() -> (Vec<VisualItem>, Vec<String>) {
    let shapes = rows("visual", "shape");
    rows("visual", "item")
        .iter()
        .map(|r| {
            let list: Vec<ShapeInstance> = shapes
                .iter()
                .filter(|s| s[0] == r[0])
                .map(|s| ShapeInstance {
                    kind: ShapeKind::of_class(&s[1]),
                    frame: frame(&s[2..]),
                })
                .collect();
            let count: i32 = r[4].parse().unwrap();
            assert_eq!(count, if count < 0 { -1 } else { list.len() as i32 });
            let item = VisualItem {
                name: r[1].clone(),
                identifier: r[2].parse().unwrap(),
                model_frame: frame(&r[5..]),
                shapes: (count >= 0).then_some(list),
            };
            (item, r[3].clone())
        })
        .unzip()
}

#[test]
fn visual_shapes_match_addfmuvisualshapes_and_follow_their_items() {
    let (items, custom) = items();
    let mut e = exporter();
    let mut shapes = VisualShapes::new();
    let list: Vec<(&VisualItem, &str)> = items
        .iter()
        .zip(&custom)
        .map(|(i, c)| (i, c.as_str()))
        .collect();
    assert_eq!(shapes.add(&mut e, &list).unwrap(), 13);
    let want = rows("visual", "var");
    assert_eq!(want.len(), 129);
    assert_eq!(var_rows(&e), want);
    let values = rows("visual", "value");
    assert_eq!(values.len(), 13 * 7);
    let real = |e: &Exporter, name: &str| match e.value(name) {
        Some(Value::Real(x)) => *x,
        other => panic!("{name}: {other:?}"),
    };
    // Before the move: the frames of registration, which the compiled getters keep.
    let mut largest = 0f64;
    for v in &values {
        largest = largest.max((real(&e, &v[0]) - v[1].parse::<f64>().unwrap()).abs());
    }
    // After the move: GetVisualModelFrame() * shape frame of each moved item.
    for m in rows("visual", "move") {
        let item = &items[m[0].parse::<usize>().unwrap()];
        let n = shapes
            .update(&mut e, item.identifier, frame(&m[1..]))
            .unwrap();
        assert_eq!(n, item.shapes.as_ref().unwrap().len());
    }
    for v in &values {
        largest = largest.max((real(&e, &v[0]) - v[2].parse::<f64>().unwrap()).abs());
    }
    assert!(largest <= 1e-15, "largest error {largest:e}");
    println!("largest frame error {largest:e}");
    // An unknown identifier updates nothing.
    assert_eq!(shapes.update(&mut e, -5, Frame::IDENTITY), Ok(0));
}

#[test]
fn compiled_quirks_give_the_refusal_of_the_real_shapes() {
    let message = &rows("visual-real", "reject")[0][0];
    let item = VisualItem {
        name: "real".into(),
        identifier: 1,
        model_frame: Frame::IDENTITY,
        shapes: Some(vec![ShapeInstance {
            kind: ShapeKind::Box,
            frame: Frame::IDENTITY,
        }]),
    };
    let bare = VisualItem {
        shapes: None,
        ..item.clone()
    };
    let mut e = exporter();
    let mut quirks = VisualShapes::new();
    quirks.compiled_quirks = true;
    assert_eq!(
        quirks.add(&mut e, &[(&bare, ""), (&item, "")]),
        Err(message.clone())
    );
    assert_eq!((e.len(), quirks.len()), (1, 0));
    // An item without a visual model adds nothing either way.
    assert_eq!(quirks.add(&mut e, &[(&bare, "")]), Ok(0));
    let mut shapes = VisualShapes::new();
    assert_eq!(shapes.add(&mut e, &[(&item, "")]), Ok(1));
    assert_eq!(e.len(), 1 + 7 + 3);
    // A second component numbering from zero would repeat the names: refused.
    assert!(VisualShapes::new().add(&mut e, &[(&item, "")]).is_err());
    assert_eq!(
        (e.len(), ShapeKind::of_class("ChVisualShapeCone")),
        (11, ShapeKind::Unknown)
    );
}
