//! utils::WriteVisualizationAssets and the static functions of ChOutput against
//! src/tests/rust/exchange-assets.sh, which describes the files. The texts are compared byte for
//! byte. Tolerance of GetMeshNodeState, declared before the comparison: exact, but 1e-15 for the
//! angular velocity in the absolute frame (rad/s, largest value 3; measured 8.9e-16).
use chrono_rs::{
    chrono_io::{
        output::{print_info, NodeState, OutputFormat, OutputMode},
        utils::*,
    },
    color::Color,
    fea::elements::{
        node::{FeaNode, NodeKind},
        node_rot::FeaFrameNode,
    },
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::OutputSettings,
};

fn numbers(v: &Value, key: &str) -> Vec<f64> {
    let cells = v.get(key).unwrap().as_array().unwrap();
    cells.iter().map(|x| x.as_f64().unwrap()).collect()
}

fn point(v: &Value, key: &str) -> Vec3 {
    let p = numbers(v, key);
    Vec3::new(p[0], p[1], p[2])
}

fn turn(v: &Value, key: &str) -> Quat {
    let q = numbers(v, key);
    Quat::new(q[0], q[1], q[2], q[3])
}

fn frame(v: &Value) -> Frame {
    Frame::new(point(v, "position"), turn(v, "rotation"))
}

fn kind(v: &Value) -> &str {
    v.get("type").unwrap().as_str().unwrap()
}

fn shape(v: &Value) -> AssetShape {
    let name = || v.get("name").unwrap().as_str().unwrap().to_owned();
    let solid =
        |shape: fn(&[f64]) -> CollisionShape| AssetGeometry::Solid(shape(&numbers(v, "values")));
    let geometry = match kind(v) {
        "mesh" => AssetGeometry::TriangleMesh(name()),
        "bezier" => AssetGeometry::Bezier(name()),
        "sphere" => solid(|d| CollisionShape::Sphere { radius: d[0] }),
        "ellipsoid" => solid(|d| CollisionShape::Ellipsoid {
            axes: Vec3::new(d[0], d[1], d[2]),
        }),
        "box" => solid(|d| CollisionShape::Box {
            half_lengths: Vec3::new(d[0], d[1], d[2]),
        }),
        "capsule" => solid(|d| CollisionShape::Capsule {
            radius: d[0],
            height: d[1],
        }),
        "cylinder" => solid(|d| CollisionShape::Cylinder {
            radius: d[0],
            height: d[1],
        }),
        "cone" => solid(|d| CollisionShape::Cone {
            radius: d[0],
            height: d[1],
        }),
        "roundedBox" => solid(|d| CollisionShape::RoundedBox {
            half_lengths: Vec3::new(d[0], d[1], d[2]),
            sweep_radius: d[3],
        }),
        "roundedCylinder" => solid(|d| CollisionShape::RoundedCylinder {
            radius: d[0],
            height: d[1],
            sweep_radius: d[2],
        }),
        other => panic!("{other}"),
    };
    AssetShape {
        frame: frame(v),
        color: v.get("color").map(|_| {
            let c = numbers(v, "color");
            Color::new(c[0] as f32, c[1] as f32, c[2] as f32)
        }),
        geometry,
    }
}

fn link(v: &Value) -> AssetLink {
    let ends = || (point(v, "point1"), point(v, "point2"));
    match kind(v) {
        "revolute" => AssetLink::Revolute(frame(v)),
        "spherical" => AssetLink::Spherical(frame(v)),
        "prismatic" => AssetLink::Prismatic(frame(v)),
        "cylindrical" => AssetLink::Cylindrical(frame(v)),
        "universal" => AssetLink::Universal(frame(v), turn(v, "rotation2")),
        "distance" => AssetLink::Distance(ends().0, ends().1),
        "revoluteSpherical" => AssetLink::RevoluteSpherical(ends().0, ends().1),
        "tsda" => {
            let visuals = v.get("visuals").map_or(&[][..], |v| v.as_array().unwrap());
            let visuals = visuals.iter().map(|v| match v.as_str().unwrap() {
                "segment" => SpringVisual::Segment,
                "coil" => SpringVisual::Coil,
                other => panic!("{other}"),
            });
            AssetLink::Tsda(ends().0, ends().1, visuals.collect())
        }
        other => panic!("{other}"),
    }
}

fn system() -> (Vec<AssetBody>, Vec<AssetLink>) {
    let doc = Value::parse(include_str!("exchange-assets.json")).unwrap();
    let bodies = doc.get("bodies").unwrap().as_array().unwrap();
    let bodies = bodies.iter().map(|b| AssetBody {
        id: b.get("id").unwrap().as_i64().unwrap() as i32,
        active: b.get("active").unwrap().as_bool().unwrap(),
        frame: frame(b),
        shapes: (b.get("shapes").unwrap().as_array().unwrap().iter())
            .map(shape)
            .collect(),
    });
    let links = doc.get("links").unwrap().as_array().unwrap();
    (bodies.collect(), links.iter().map(link).collect())
}

#[test]
fn write_visualization_assets_matches_cpp() {
    let (bodies, links) = system();
    assert_eq!((bodies.len(), links.len()), (4, 9));
    let all = write_visualization_assets(&bodies, &links, |_| true, true, ",");
    assert_eq!(all.unwrap(), include_str!("exchange-assets-all.txt"));
    // The body with the tag 9 is the last one.
    let left_out = bodies[3].id;
    let some = write_visualization_assets(&bodies, &links, |b| b.id != left_out, false, " ; ");
    assert_eq!(some.unwrap(), include_str!("exchange-assets-selected.txt"));
}

/// The last number of the first line counts the shapes of the springs, not the springs (ChUtilsInputOutput.cpp:506-523).
#[test]
fn a_spring_with_two_shapes_counts_twice() {
    let shapes = vec![SpringVisual::Coil, SpringVisual::Segment];
    let spring = AssetLink::Tsda(Vec3::ZERO, Vec3::X, shapes);
    let text = write_visualization_assets(&[], &[spring], |_| true, true, ",").unwrap();
    let ends = "0,0,0,1,0,0,";
    let lines = [
        "0,0,1,2,",
        "",
        &format!("7,{ends}"),
        &format!("1,{ends}"),
        &format!("0,{ends}"),
    ];
    assert_eq!(text.split_terminator('\n').collect::<Vec<_>>(), lines);
}

#[test]
fn write_visualization_assets_refuses_bad_records() {
    let (bodies, links) = system();
    let write = |bodies: &[AssetBody], links: &[AssetLink], delimiter| {
        write_visualization_assets(bodies, links, |_| true, true, delimiter)
    };
    assert_eq!(write(&[], &[], ",").unwrap(), "0,0,0,0,\n\n");
    assert_eq!(write(&bodies, &links, ""), None);
    assert_eq!(write(&bodies, &links, "\n"), None);
    for name in ["a\"b", "a\nb"] {
        let mut bad = bodies.clone();
        bad[0].shapes[8].geometry = AssetGeometry::TriangleMesh(name.into());
        assert_eq!(write(&bad, &links, ","), None);
        bad[0].shapes[8].geometry = AssetGeometry::Bezier(name.into());
        assert_eq!(write(&bad, &links, ","), None);
    }
    let mut bad = bodies.clone();
    bad[1].frame.position.x = f64::NAN;
    assert_eq!(write(&bad, &links, ","), None);
    let far = AssetLink::Distance(Vec3::ZERO, f64::INFINITY * Vec3::X);
    assert_eq!(write(&bodies, &[far], ","), None);
}

#[test]
fn body_records_keep_their_numbers() {
    for (method, text) in [
        (
            ContactMethod::Nsc,
            include_str!("exchange-checkpoint-nsc.txt"),
        ),
        (
            ContactMethod::Smc,
            include_str!("exchange-checkpoint-smc.txt"),
        ),
    ] {
        let bodies = read_body_shapes_checkpoint(text, method).unwrap();
        let v = records_to_numbers(&bodies);
        assert_eq!(v.len(), 4 * 24 + 8 * 23);
        assert_eq!(records_from_numbers(method, &v).unwrap(), bodies);
        assert_eq!(records_from_numbers(method, &[]).unwrap(), []);
        // Tag, flag, family, shape count, shape type, second radius of a cylinder, unused
        // dimension, and a value that is not finite.
        let first_shape = 24 + 18;
        let changes = [
            (0, 0.5),
            (0, 3e9),
            (1, 2.),
            (3, 4e4),
            (23, 3.),
            (23, -1.),
            (first_shape, 7.),
            (first_shape + 2, 1.),
            (5, f64::NAN),
            (24 + 7, 1e300),
        ];
        for (at, value) in changes {
            let mut bad = v.clone();
            bad[at] = value;
            assert_eq!(records_from_numbers(method, &bad), None, "{at} {value}");
        }
        assert_eq!(records_from_numbers(method, &v[..v.len() - 1]), None);
        // The mass of the first body as text that is a number without a finite value.
        for word in ["nan", "inf", "1e999"] {
            let bad = text.replacen(" 2.5 ", &format!(" {word} "), 1);
            assert_ne!(bad, text);
            assert_eq!(read_body_shapes_checkpoint(&bad, method), None, "{word}");
        }
    }
}

fn rows(prefix: &str) -> Vec<&'static str> {
    let table = include_str!("exchange-assets-output.txt").lines();
    let rows: Vec<_> = table.filter_map(|l| l.strip_prefix(prefix)).collect();
    assert!(!rows.is_empty(), "{prefix}");
    rows
}

#[test]
fn output_names_and_settings_match_cpp() {
    let formats = [OutputFormat::Ascii, OutputFormat::Hdf5, OutputFormat::None];
    let modes = [OutputMode::Frames, OutputMode::Series];
    let names: Vec<_> = (formats.iter().enumerate())
        .map(|(i, f)| format!("{i} {}", f.as_str()))
        .collect();
    assert_eq!(rows("format "), names);
    let names: Vec<_> = (modes.iter().enumerate())
        .map(|(i, m)| format!("{i} {}", m.as_str()))
        .collect();
    assert_eq!(rows("mode "), names);

    let read = |text: &str| {
        let v: Vec<f64> = text.split(' ').map(|x| x.parse().unwrap()).collect();
        OutputSettings {
            format: formats[v[0] as usize].as_str(),
            mode: modes[v[1] as usize].as_str(),
            fps: v[2],
        }
    };
    let ours = OutputSettings::default();
    let cpp = read(rows("settings ")[0]);
    assert_eq!((ours.format, ours.mode), (cpp.format, cpp.mode));
    assert_eq!(ours.fps, cpp.fps);
    for row in rows("info ") {
        let (settings, text) = row.split_once('|').unwrap();
        assert_eq!(print_info(&read(settings)), text.replace("\\n", "\n"));
    }
}

#[test]
fn mesh_node_state_matches_cpp() {
    let mut seen = 0;
    for row in rows("node ") {
        let (input, output) = row.split_once(" | ").unwrap();
        let (name, input) = input.split_once(' ').unwrap();
        let list =
            |text: &str| -> Vec<f64> { text.split(' ').map(|x| x.parse().unwrap()).collect() };
        let (v, expected) = (list(input), list(output));
        let v3 = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let state = if name == "xyzrot" {
            let mut node = FeaFrameNode::new(Frame::IDENTITY).unwrap();
            node.set_pos(v3(0)).unwrap();
            node.set_rot(Quat::new(v[3], v[4], v[5], v[6])).unwrap();
            node.set_pos_dt(v3(7)).unwrap();
            node.set_ang_vel_local(v3(10)).unwrap();
            Some(NodeState::from_frame_node(5, &node))
        } else {
            let mut node = match name {
                "xyz" => FeaNode::new(NodeKind::Xyz),
                "xyzD" => FeaNode::new(NodeKind::XyzD),
                "xyzDD" => FeaNode::new(NodeKind::XyzDD),
                "xyzDDD" => FeaNode::new(NodeKind::XyzDDD),
                "xyzP" => FeaNode::xyz_p(v3(0)).unwrap(),
                "curv" => FeaNode::new(NodeKind::Curv),
                other => panic!("{other}"),
            };
            for k in 0..v.len() / 6 {
                node.set_value(k, v3(6 * k)).unwrap();
                node.set_rate(k, v3(6 * k + 3)).unwrap();
            }
            NodeState::from_node(5, &node)
        };
        let flag = |b: bool| f64::from(u8::from(b));
        let mut ours = vec![flag(state.is_some())];
        ours.push(flag(state.as_ref().is_some_and(|s| s.rot.is_some())));
        ours.push(flag(state.as_ref().is_some_and(|s| s.slope.is_some())));
        if let Some(s) = state {
            assert_eq!(s.id, 5);
            for v in [s.pos, s.lin_vel] {
                ours.extend([v.x, v.y, v.z]);
            }
            if let Some((q, w)) = s.rot {
                ours.extend([q.w, q.x, q.y, q.z, w.x, w.y, w.z]);
            }
            if let Some(d) = s.slope {
                ours.extend([d.x, d.y, d.z]);
            }
        }
        assert_eq!(ours.len(), expected.len(), "{name}");
        for (k, (a, b)) in ours.iter().zip(&expected).enumerate() {
            let bound = if name == "xyzrot" && k >= 13 {
                1e-15
            } else {
                0.
            };
            assert!((a - b).abs() <= bound, "{name} {k}: {a} {b}");
        }
        seen += 1;
    }
    assert_eq!(seen, 7);
}
