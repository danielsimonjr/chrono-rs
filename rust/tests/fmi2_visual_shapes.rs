//! ChOutputFMU and AddFmuVisualShapes of chrono_fmi/fmi2/ChFmuForgeExport.h
//! against fmi2-visual-shapes.sh: the exported description rows, the values of
//! the getters, the moved frames, the archived members of the real shapes and
//! the refusals of the compiled class.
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
                    archive: None,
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
    // Over many steps the frames follow the item without drift: each update composes the moved model frame with
    // the shape frame of registration.
    let item = &items[0];
    let locals: Vec<Frame> = item
        .shapes
        .as_ref()
        .unwrap()
        .iter()
        .map(|s| s.frame)
        .collect();
    let mut drift = 0f64;
    for step in 1..=2000 {
        let t = f64::from(step) * 1e-3;
        let model = Frame {
            position: Vec3::new(t.sin(), -2. * t, 0.5 * t * t),
            rotation: Quat::from_axis_angle(Vec3::new(0.3, -0.4, 0.866).normalized(), 7. * t),
        };
        assert_eq!(
            shapes.update(&mut e, item.identifier, model),
            Ok(locals.len())
        );
        for (k, local) in locals.iter().enumerate() {
            let want = Frame {
                position: model.position + model.rotation.rotate(local.position),
                rotation: model.rotation * local.rotation,
            };
            let base = format!("VISUALIZER[{k}].frame.");
            let w = [want.position.x, want.position.y, want.position.z];
            for (part, x) in ["pos.x", "pos.y", "pos.z"].iter().zip(w) {
                drift = drift.max((real(&e, &(base.clone() + part)) - x).abs());
            }
            let q = [
                want.rotation.w,
                want.rotation.x,
                want.rotation.y,
                want.rotation.z,
            ];
            for (part, x) in ["rot.e0", "rot.e1", "rot.e2", "rot.e3"].iter().zip(q) {
                drift = drift.max((real(&e, &(base.clone() + part)) - x).abs());
            }
        }
    }
    assert_eq!(drift, 0., "frame drift {drift:e}");
    // An unknown identifier updates nothing.
    assert_eq!(shapes.update(&mut e, -5, Frame::IDENTITY), Ok(0));
}

/// The real shapes of the "members" case: the archives that the generator builds, with the semi-axes of the
/// ellipsoid and the half axes of the barrel that the C++ constructors store.
fn member_shapes() -> Vec<ShapeInstance> {
    let hidden = ShapeArchive {
        visible: false,
        mutable: true,
        double_faced: true,
        geometry: ShapeGeometry::Box {
            lengths: Vec3::new(0.5, 1.25, 4.),
        },
    };
    [
        ShapeArchive::new(ShapeGeometry::Box {
            lengths: Vec3::new(1., 2., 3.),
        }),
        hidden,
        ShapeArchive::new(ShapeGeometry::Sphere { radius: 0.7 }),
        ShapeArchive::new(ShapeGeometry::Ellipsoid {
            semiaxes: Vec3::new(0.5, 1.25, -1.5),
        }),
        ShapeArchive::new(ShapeGeometry::Cylinder {
            radius: 0.4,
            height: 1.5,
        }),
        ShapeArchive::new(ShapeGeometry::Capsule {
            radius: 0.3,
            height: 0.8,
        }),
        ShapeArchive::new(ShapeGeometry::Barrel {
            h_low: -0.5,
            h_sup: 0.75,
            r_vert: 0.75,
            r_hor: 0.125,
            r_offset: -0.125,
        }),
    ]
    .into_iter()
    .map(|a| ShapeInstance {
        kind: a.kind(),
        frame: Frame::IDENTITY,
        archive: Some(a),
    })
    .collect()
}

#[test]
fn shape_members_match_the_archive_of_the_real_shapes() {
    let want = rows("members", "member");
    assert_eq!(want.len(), 46);
    let shapes = member_shapes();
    let item = VisualItem {
        name: "real".into(),
        identifier: 3,
        model_frame: Frame::IDENTITY,
        shapes: Some(shapes.clone()),
    };
    let mut e = exporter();
    assert_eq!(VisualShapes::new().add(&mut e, &[(&item, "")]), Ok(7));
    let vars = var_rows(&e);
    let var = |name: &str| {
        vars.iter()
            .find(|v| v[1] == name)
            .unwrap_or_else(|| panic!("{name}"))
    };
    // The members of each shape come first, then its seven frame variables and its type, owner id and owner: the
    // value reference of each type counts in that order (time is Real 1).
    let mut next = std::collections::HashMap::from([
        ("Real", 1),
        ("Boolean", 0),
        ("Integer", 0),
        ("String", 0),
    ]);
    let mut reference = |kind: &'static str| {
        let n = next.get_mut(kind).unwrap();
        *n += 1;
        n.to_string()
    };
    for (index, shape) in shapes.iter().enumerate() {
        let class = shape.kind.type_name();
        let mine: Vec<&Vec<String>> = want
            .iter()
            .filter(|r| r[0] == class && r[1].starts_with(&format!("VISUALIZER[{index}].")))
            .collect();
        assert!(!mine.is_empty());
        for row in mine {
            // ChCausalityType 4 and ChVariabilityType 4: local and continuous.
            assert_eq!((row[3].as_str(), row[4].as_str()), ("4", "4"));
            if row[2] == "Enum" {
                assert!(vars.iter().all(|v| v[1] != row[1]), "{row:?}");
                continue;
            }
            let v = var(&row[1]);
            assert_eq!((&v[3], &v[4]), (&row[2], &"local".to_owned()), "{row:?}");
            match e.value(&row[1]).unwrap() {
                Value::Real(x) => {
                    assert_eq!(
                        (v[2].clone(), v[5].as_str()),
                        (reference("Real"), "continuous")
                    );
                    assert_eq!(*x, row[5].parse::<f64>().unwrap(), "{row:?}");
                }
                // FMI 2 allows only a Real to be continuous: the flags are discrete.
                Value::Boolean(b) => {
                    assert_eq!(
                        (v[2].clone(), v[5].as_str()),
                        (reference("Boolean"), "discrete")
                    );
                    assert_eq!(u8::from(*b).to_string(), row[5], "{row:?}");
                }
                other => panic!("{other:?}"),
            }
        }
        for part in [
            "pos.x", "pos.y", "pos.z", "rot.e0", "rot.e1", "rot.e2", "rot.e3",
        ] {
            assert_eq!(
                var(&format!("VISUALIZER[{index}].frame.{part}"))[2],
                reference("Real")
            );
        }
        assert_eq!(
            var(&format!("VISUALIZER[{index}].shape.type"))[2],
            reference("String")
        );
        assert_eq!(
            var(&format!("VISUALIZER[{index}].shape.owner_id"))[2],
            reference("Integer")
        );
        assert_eq!(
            var(&format!("VISUALIZER[{index}].shape.owner"))[2],
            reference("String")
        );
    }
    assert_eq!(vars.len(), 1 + 40 + 7 * 10);
    // The compiled call throws at is_visible, also without class versions.
    let message = &rows("visual-unversioned", "reject")[0][0];
    let mut quirks = VisualShapes::new();
    quirks.compiled_quirks = true;
    let mut fresh = exporter();
    assert_eq!(quirks.add(&mut fresh, &[(&item, "")]), Err(message.clone()));
    assert_eq!((fresh.len(), quirks.len()), (1, 0));
    // An archive of another class than the shape kind is refused, with the exporter unchanged.
    let mut wrong = item.clone();
    wrong.shapes.as_mut().unwrap()[2].kind = ShapeKind::Box;
    assert!(VisualShapes::new()
        .add(&mut fresh, &[(&wrong, "")])
        .is_err());
    assert_eq!(fresh.len(), 1);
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
            archive: Some(ShapeArchive::new(ShapeGeometry::Box {
                lengths: Vec3::new(1., 2., 3.),
            })),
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
    // The stand-in shapes of the "visual" case archive nothing: the compiled function runs to its end for them.
    let (stand_ins, custom) = items();
    let list: Vec<(&VisualItem, &str)> = stand_ins
        .iter()
        .zip(&custom)
        .map(|(i, c)| (i, c.as_str()))
        .collect();
    let mut all = exporter();
    assert_eq!(quirks.clone().add(&mut all, &list), Ok(13));
    assert_eq!(var_rows(&all), rows("visual", "var"));
    // An item without a visual model adds nothing either way.
    assert_eq!(quirks.add(&mut e, &[(&bare, "")]), Ok(0));
    let mut shapes = VisualShapes::new();
    assert_eq!(shapes.add(&mut e, &[(&item, "")]), Ok(1));
    assert_eq!(e.len(), 1 + 6 + 7 + 3);
    // A second component numbering from zero would repeat the names: refused.
    assert!(VisualShapes::new().add(&mut e, &[(&item, "")]).is_err());
    assert_eq!(
        (e.len(), ShapeKind::of_class("ChVisualShapeCone")),
        (17, ShapeKind::Unknown)
    );
}
