//! Replays chrono-io-readers.txt: what the compiled ReadVectorJSON, ReadBodyGeometry and the other
//! readers of ChUtilsJSON.h and ChUtilsYAML.h return for 210 small documents.
use chrono_rs::{
    chrono_io::{
        json_reader::{self as json, MapData},
        reader_record::{read_json, read_yaml},
        yaml_reader::*,
    },
    color::Colormap,
    data_path::DataPaths,
    functions::Interpolator,
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::{
        description::{IntegratorType, JointType, SolverType},
        utils::{FunctionSpec, VisualizationType},
    },
};

const TABLE: &str = include_str!("chrono-io-readers.txt");
/// Relative to max(1, |C++|); the largest error is 4.0e-16.
const TOLERANCE: f64 = 1e-15;

struct Case {
    format: &'static str,
    name: &'static str,
    options: Value,
    document: String,
    result: Value,
}

fn cases() -> Vec<Case> {
    TABLE
        .lines()
        .map(|line| {
            let c: Vec<&str> = line.split('\t').collect();
            Case {
                format: c[0],
                name: c[1],
                options: Value::parse(c[2]).unwrap(),
                document: c[3].replace("\\n", "\n"),
                result: Value::parse(c[4]).unwrap(),
            }
        })
        .collect()
}

fn with(options: &Value, more: &str) -> Value {
    let (Value::Object(mut a), Value::Object(b)) = (options.clone(), Value::parse(more).unwrap())
    else {
        panic!()
    };
    a.extend(b);
    Value::Object(a)
}

/// The largest difference relative to max(1, |C++|); panics for another structure.
fn difference(a: &Value, b: &Value, at: &str) -> f64 {
    if let (Some(x), Some(y)) = (a.as_f64(), b.as_f64()) {
        return (x - y).abs() / y.abs().max(1.);
    }
    match (a, b) {
        (Value::Array(x), Value::Array(y)) => {
            assert_eq!(x.len(), y.len(), "{at}");
            let each = x.iter().zip(y).map(|(x, y)| difference(x, y, at));
            each.fold(0., f64::max)
        }
        (Value::Object(x), Value::Object(y)) => {
            let names = |o: &[(String, Value)]| o.iter().map(|f| f.0.clone()).collect::<Vec<_>>();
            assert_eq!(names(x), names(y), "{at}");
            let each = x.iter().zip(y);
            let each = each.map(|(x, y)| difference(&x.1, &y.1, &format!("{at}.{}", x.0)));
            each.fold(0., f64::max)
        }
        _ => {
            assert_eq!(a, b, "{at}");
            0.
        }
    }
}

/// C++ moves the vertices of a mesh and keeps no names: replace the pose by the images of four corners.
fn as_cpp(record: &mut Value) {
    let Value::Object(fields) = record else {
        return;
    };
    for (key, list) in fields {
        let (Value::Array(items), true) = (list, key.ends_with("meshes") || key.ends_with("hulls"))
        else {
            continue;
        };
        for item in items {
            let frame = item.get("pos").map(|pos| Frame {
                position: json::read_vector(pos).unwrap(),
                rotation: json::read_quaternion(item.get("rot").unwrap()).unwrap(),
            });
            let scale = item.get("scale").and_then(Value::as_f64);
            let Value::Object(shape) = item else { panic!() };
            assert!(
                matches!(&shape[0], (k, Value::Str(f)) if k == "filename" && f.ends_with("/box.obj"))
            );
            shape.retain(|(k, _)| !["filename", "pos", "rot", "scale"].contains(&k.as_str()));
            if let Some(f) = frame {
                let corners = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(|v| {
                    let p = f.position + f.rotation.rotate(v * scale.unwrap());
                    Value::Array([p.x, p.y, p.z].map(Value::Float).to_vec())
                });
                shape.insert(0, ("corners".into(), Value::Array(corners.to_vec())));
            }
        }
    }
}

const FORCES: &str = "ReadTSDAFunctorJSON";
const TORQUES: &str = "ReadRSDAFunctorJSON";

fn samples(name: &str) -> String {
    let lengths: &[f64] = if name == FORCES {
        &[0.3, 0.35, 0.4, 0.5, 0.57, 0.6, 0.68]
    } else {
        &[0.3, 0.45, 0.5, 0.57, 0.68]
    };
    let rows = lengths.iter();
    let rows = rows.flat_map(|l| [-1., -0.3, 0., 0.6].map(|v| format!("[{l},{v}]")));
    format!("{{\"samples\":[{}]}}", rows.collect::<Vec<_>>().join(","))
}

fn replay_json(c: &Case, quirks: bool) -> Value {
    let quirk = format!("{{\"compiled_quirks\":{quirks}}}");
    let run = |more: &str| read_json(c.name, &with(&with(&c.options, &quirk), more), &c.document);
    let error = || Value::Str("error".into());
    match c.name {
        // C++ returns a null pointer.
        FORCES | TORQUES => run(&samples(c.name)).unwrap_or(Value::Null),
        "ReadBodyGeometryJSON" => run(r#"{"data_path":"data/"}"#).unwrap_or_else(error),
        "ChMapData" => {
            let mut record = run("{}").unwrap();
            let quirk = Value::parse(&quirk).unwrap();
            let set = |pairs: &Value, more: &str| {
                let options = with(
                    &with(&quirk, more),
                    &format!("{{\"pairs\":{}}}", pairs.to_text()),
                );
                read_json(c.name, &options, &c.document)
                    .unwrap()
                    .get("pairs")
                    .unwrap()
                    .clone()
            };
            let start = Value::parse("[[100,200]]").unwrap();
            let pairs = set(&set(&start, r#"{"x_factor":0.1,"y_factor":3}"#), "{}");
            let Value::Object(fields) = &mut record else {
                panic!()
            };
            fields[1].1 = pairs;
            record
        }
        _ => run("{}").unwrap_or_else(error),
    }
}

/// The files of the folder that the reference program runs in.
const FILES: &str =
    r#""files":["model/./box.obj","model/box.obj","model/../data/box.obj","data/box.obj"]"#;

fn replay_yaml(c: &Case, quirks: bool) -> Value {
    let path = if c.name.starts_with("ChYaml") {
        ""
    } else {
        "v"
    };
    let mut more = format!("{{\"path\":\"{path}\",\"compiled_quirks\":{quirks},{FILES}");
    if let Some(Value::Str(reference)) = c.options.get("reference") {
        more += &match reference.as_str() {
            "model" => r#","reference_directory":"model""#.to_owned(),
            // The setter of a handler without a path on the disk is in rejections().
            "missing" => return Value::Str("error".into()),
            file => format!(",\"reference_file\":\"{file}\""),
        };
    }
    more += "}";
    let mut result = match read_yaml(c.name, &with(&c.options, &more), &c.document) {
        Ok(v) => v,
        Err(message) => {
            assert!(!message.is_empty());
            return Value::Str("error".into());
        }
    };
    if c.name == "PrintNodeType" {
        return Value::Str(format!(" {}", result.as_str().unwrap()));
    }
    if let Value::Object(fields) = &mut result {
        if let Some((key, value)) = fields.iter_mut().find(|(k, _)| k == "error") {
            *key = "filename".into();
            *value = Value::Str("error".into());
        }
    }
    result
}

fn replay(c: &Case, quirks: bool) -> Value {
    let mut result = match c.format {
        "json" => replay_json(c, quirks),
        _ => replay_yaml(c, quirks),
    };
    as_cpp(&mut result);
    result
}

/// Rows where the documented behaviour differs from the compiled one.
fn is_quirk(c: &Case) -> bool {
    match c.name {
        "ReadJointTypeJSON" => matches!(c.document.as_str(), "\"Screw\"" | "\"lock\""),
        "ChMapData" => c.document.contains("[[7, 8]"),
        "ReadBodyGeometry" => c.options.get("materials") == Some(&Value::Bool(false)),
        _ => false,
    }
}

#[test]
fn every_reader_returns_what_cpp_returns() {
    let cases = cases();
    assert_eq!(cases.len(), 210);
    let (mut largest, mut quirks) = (0f64, 0);
    for c in &cases {
        let at = format!("{} {}", c.name, c.document);
        largest = largest.max(difference(&replay(c, true), &c.result, &at));
        if is_quirk(c) {
            quirks += 1;
        } else {
            largest = largest.max(difference(&replay(c, false), &c.result, &at));
        }
    }
    println!("largest relative error {largest:e}");
    assert!(largest <= TOLERANCE, "{largest:e}");
    assert_eq!(quirks, 4);
}

#[test]
fn documented_behaviour_of_the_three_defects() {
    let parse = |t| Value::parse(t).unwrap();
    assert_eq!(json::read_joint_type(&parse("\"Screw\""), false), None);
    let mut data = MapData::new();
    data.read(&parse("[[0,1],[2,5],[1,-3]]"), false).unwrap();
    data.read(&parse("[[7,8],[9,10]]"), false).unwrap();
    let mut pairs = vec![(100., 200.)];
    data.set_pairs(&mut pairs, 2., -1.).unwrap();
    assert_eq!(pairs, [(100., 200.), (14., -8.), (18., -10.)]);
    let all = cases();
    let c = all
        .iter()
        .find(|c| c.name == "ReadBodyGeometry" && is_quirk(c));
    let c = c.unwrap();
    let doc = YamlDocument::parse(&c.document).unwrap();
    let mut files = YamlFileHandler::new();
    let model = "model/model.yaml";
    files
        .set_reference_directory(model, Some(PathKind::File))
        .unwrap();
    let options = GeometryOptions {
        read_contact_materials: false,
        ..GeometryOptions::default()
    };
    let read = |o| doc.read_body_geometry("v", &files, o, &|_| true);
    let g = read(options).unwrap();
    let full = read(GeometryOptions::default()).unwrap();
    assert!(g.materials.is_empty());
    assert_eq!(
        (g.coll_boxes[0].material, full.coll_boxes[0].material),
        (-1, 1)
    );
    assert_eq!(g.coll_boxes[0].dims, full.coll_boxes[0].dims);
    assert_eq!((g.coll_meshes.len(), g.coll_hulls.len()), (2, 1));
    assert_eq!(g.vis_meshes, full.vis_meshes);
}

#[test]
fn typed_readers() {
    let v = |t: &str| Value::parse(t).unwrap();
    assert_eq!(
        json::read_vector(&v("[1,-2.5,3]")),
        Some(Vec3::new(1., -2.5, 3.))
    );
    assert_eq!(json::read_vector2(&v("[1,2]")), Some([1., 2.]));
    assert_eq!(
        json::read_quaternion(&v("[2,0,1,0]")),
        Some(Quat::new(2., 0., 1., 0.))
    );
    let q = Quat::new(0., 1., 0., 0.);
    let f = Frame {
        position: Vec3::X,
        rotation: q,
    };
    let text = r#"{"Position":[1,0,0],"KEY":[0,1,0,0]}"#;
    let frame = v(&text.replace("KEY", "Orientation"));
    let csys = v(&text.replace("KEY", "Rotation"));
    assert_eq!(json::read_frame(&frame), Some(f));
    assert_eq!(json::read_coordinate_system(&csys), Some(f));
    assert_eq!(json::read_frame(&csys), None);
    assert_eq!(json::read_coordinate_system(&frame), None);
    assert_eq!(json::read_color(&v("[0.1,0.5,1]")), Some([0.1, 0.5, 1.]));
    assert_eq!(
        json::read_joint_type(&v("\"Point Plane\""), false),
        Some(JointType::PointPlane)
    );
    let (law, angle) =
        json::read_rsda_functor(&v(r#"{"Free Angle":0.5,"Spring Coefficient":90}"#)).unwrap();
    assert_eq!((angle, law.evaluate(0., angle, 1.5, 0.)), (0.5, -90.));
    let law =
        json::read_tsda_functor(&v(r#"{"Free Length":0.5,"Spring Coefficient":90}"#)).unwrap();
    assert_eq!((law.rest_length, law.force(1.5, 0.)), (0.5, -90.));
    assert!(json::read_tsda_geometry(&v("{}")).unwrap().is_none());
    let mat = r#"{"Coefficient of Friction":0.25,"Coefficient of Restitution":0.5}"#;
    let mat = json::read_material_info(&v(mat)).unwrap();
    assert_eq!((mat.mu, mat.cr, mat.kn), (0.25, 0.5, 2e5));
    let bushing = r#"{"Stiffness Linear":1,"Damping Linear":2,"Stiffness Rotational":3,"Damping Rotational":4}"#;
    let b = json::read_bushing_data(&v(bushing)).unwrap();
    assert_eq!(
        [b.k_lin, b.d_lin, b.k_rot, b.d_rot, b.k_lin_dof],
        [1., 2., 3., 4., 0.]
    );

    let doc = "a:\n  - [1, 2, 3]\n  - [90, 0, 0]\nn: MINRES\nm: plasma\ni: HHT\nvis: MODEL_FILE\nc: [0, 1, 0.5]\nf:\n  type: RAMP\n  slope: 2\nr:\n  location: [1, 0, 0]\n  orientation: [0, 1, 0, 0]\nmat:\n  coefficient_of_friction: 0.25\nversion: 11.0\ndata_path:\n  type: ABSOLUTE\n";
    let doc = YamlDocument::parse(doc).unwrap();
    assert_eq!(doc.read_vector("a.0"), Ok(Vec3::new(1., 2., 3.)));
    let turn = doc.read_cardan_angles("a.1", true).unwrap();
    assert_eq!(doc.read_rotation("a.1", true), Ok(turn));
    assert!((turn.rotate(Vec3::X) - Vec3::Y).norm() < 1e-15);
    assert_eq!(doc.read_quaternion("r.orientation"), Ok(q));
    assert_eq!(doc.read_coordinate_system("r", true), Ok(f));
    assert_eq!(doc.read_color("c"), Ok([0., 1., 0.5]));
    assert_eq!(doc.read_solver_type("n"), Ok(SolverType::Minres));
    assert_eq!(doc.read_integrator_type("i"), Ok(IntegratorType::Hht));
    assert_eq!(doc.read_color_map_type("m"), Ok(Colormap::Plasma));
    assert_eq!(
        doc.read_visualization_type("vis"),
        Ok(VisualizationType::Mesh)
    );
    assert_eq!(doc.read_contact_material_data("mat").unwrap().mu, 0.25);
    let ramp = FunctionSpec::Ramp {
        intercept: 0.,
        slope: 2.,
    };
    assert_eq!(doc.read_function("f", true), Ok(ramp));
    assert_eq!(doc.check_version("version"), Ok(()));
    assert_eq!(
        (doc.node_type("a"), doc.node_type("a.2")),
        ("Sequence", "Undefined")
    );
    assert_eq!((doc.node_type("f"), doc.node_type("n")), ("Map", "Scalar"));

    let mut h = YamlFileHandler::new();
    assert_eq!(
        (h.path_type(), h.reference_directory(), h.relative_path()),
        (PathType::Rel, "", ".")
    );
    for (path, kind, expected) in [
        ("a/b/c.yaml", PathKind::File, "a/b"),
        ("c.yaml", PathKind::File, "."),
        ("/c.yaml", PathKind::File, "/"),
        ("a//c.yaml", PathKind::File, "a"),
        ("a/b", PathKind::Directory, "a/b"),
    ] {
        h.set_reference_directory(path, Some(kind)).unwrap();
        assert_eq!(h.reference_directory(), expected);
    }
    h.set_relative_path("../x");
    assert_eq!(h.filename("m.obj", &|_| true).unwrap(), "a/b/../x/m.obj");
    assert_eq!(h.info(), "using file paths relative to: 'a/b/../x'");
    let before = h.clone();
    assert!(h.set_reference_directory("missing", None).is_err());
    assert!(h
        .read(&YamlDocument::parse("data_path:\n  root: x\n").unwrap(), "")
        .is_err());
    assert!(h.filename("m.obj", &|_| false).is_err());
    assert_eq!(h, before);
    h.read(&doc, "").unwrap();
    assert_eq!((h.path_type(), h.relative_path()), (PathType::Abs, "."));
    assert_eq!(h.filename("m.obj", &|_| true).unwrap(), "m.obj");
    let hull = YamlDocument::parse("s:\n  - type: HULL\n    filename: m.obj\n").unwrap();
    let g = hull
        .read_collision_geometry("s", &h, true, &|name| name == "m.obj")
        .unwrap();
    assert_eq!(
        (g.coll_hulls[0].filename.as_str(), g.coll_hulls[0].material),
        ("m.obj", -1)
    );
    assert!(hull
        .read_collision_geometry("s", &h, true, &|_| false)
        .is_err());
    h.set_type(PathType::Rel);
    assert_eq!(h.path_type(), PathType::Rel);
}

#[test]
fn two_laws_in_one_element_are_refused() {
    let v = |t: &str| Value::parse(t).unwrap();
    let linear = r#"{"Free Length":0.5,"Free Angle":0.5,"Spring Coefficient":90"#;
    let two = format!(r#"{linear},"Spring Curve Data":[[0,0],[1,5]]}}"#);
    let one = v(&format!("{linear}}}"));
    assert!(json::read_tsda_functor(&one).is_some());
    assert!(json::read_rsda_functor(&one).is_some());
    assert!(json::read_tsda_functor(&v(&two)).is_none());
    assert!(json::read_rsda_functor(&v(&two)).is_none());
}

#[test]
fn yaml_outside_the_subset_is_refused() {
    let read = |text: &str| YamlDocument::parse(text).and_then(|d| d.read_vector("v"));
    assert_eq!(read("v: [1, 2, 3]\n"), Ok(Vec3::new(1., 2., 3.)));
    for text in [
        "v: !!seq [1, 2, 3]\n",
        "v: &a [1, 2, 3]\n",
        "w: &a [1, 2, 3]\nv: *a\n",
    ] {
        assert!(read(text).is_err(), "{text}");
    }
    let flow = YamlDocument::parse("r: {location: [1, 0, 0], orientation: [1, 0, 0, 0]}\n");
    assert!(flow
        .and_then(|d| d.read_coordinate_system("r", true))
        .is_err());
}

#[test]
fn invalid_json_is_refused() {
    for (name, documents) in [
        (
            "ReadVectorJSON",
            &[
                "[1,2]",
                "[1,2,3,4]",
                "[1,\"a\",3]",
                "{}",
                "3",
                "[1,2,1e999]",
            ][..],
        ),
        ("ReadVector2JSON", &["[1]", "[1,null]"]),
        ("ReadQuaternionJSON", &["[1,2,3]", "[1,2,3,true]"]),
        (
            "ReadCoordinateSystemJSON",
            &["{}", r#"{"Position":[1,2,3]}"#],
        ),
        (
            "ReadFrameJSON",
            &["[]", r#"{"Position":[1,2],"Orientation":[1,0,0,0]}"#],
        ),
        ("ReadColorJSON", &["[1,2]", "[0,0,1e39]"]),
        (
            "ReadMaterialInfoJSON",
            &[
                "{}",
                r#"{"Coefficient of Friction":1,"Coefficient of Restitution":0,"Properties":{}}"#,
                r#"{"Coefficient of Friction":1e39,"Coefficient of Restitution":0}"#,
            ],
        ),
        (
            "ReadBushingDataJSON",
            &[
                "{}",
                r#"{"Stiffness Linear":1,"Damping Linear":1,"Stiffness Rotational":1,"Damping Rotational":1,"DOF":{}}"#,
            ],
        ),
        ("ReadJointTypeJSON", &["3", "\"\""]),
        (
            "ReadBodyGeometryJSON",
            &[
                r#"{"Contact":{}}"#,
                r#"{"Contact":{"Materials":[],"Shapes":[{"Type":"SPHERE","Material Index":0,"Location":[0,0,0],"Radius":1}]}}"#,
                r#"{"Contact":{"Materials":[],"Shapes":[{"Type":"SPHERE","Material Index":-1,"Location":[0,0,0],"Radius":1}]}}"#,
                r#"{"Visualization":{"Primitives":[{"Type":"SPHERE"}]}}"#,
                r#"{"Visualization":{"Mesh":3}}"#,
            ],
        ),
        (
            "ReadTSDAGeometryJSON",
            &[
                r#"{"Visualization":{}}"#,
                r#"{"Visualization":{"Type":"SPRING","Resolution":-1}}"#,
            ],
        ),
        (
            FORCES,
            &[
                "{}",
                r#"{"Spring Coefficient":1}"#,
                r#"{"Free Length":1,"Spring Coefficient":1,"Damping Curve Data":[[0,0],[1,1]]}"#,
            ],
        ),
        (
            TORQUES,
            &[
                "{}",
                r#"{"Spring Coefficient":1}"#,
                r#"{"Free Angle":1,"Spring Coefficient":1,"Damping Curve Data":[[0,0],[1,1]]}"#,
                r#"{"Damping Coefficient":1,"Preload":2}"#,
                r#"{"Damping Curve Data":[[0,0],[0,1]]}"#,
                r#"{"Damping Curve Data":[[0,0,1]]}"#,
            ],
        ),
        ("ChMapData", &["3", "[3]", "[[[1,2,3]]]", "[[[1,2],[1,3]]]"]),
        (
            "ReadFileJSON",
            &["null", "{", "{} {}", "{\"a\":1,\"a\":2}", "/* open"],
        ),
        ("ReadNothing", &["{}"]),
    ] {
        for document in documents {
            let options = Value::parse("{}").unwrap();
            assert_eq!(
                read_json(name, &options, document),
                None,
                "{name} {document}"
            );
        }
    }
    let paths = DataPaths::default();
    let hull = r#"{"Contact":{"Materials":[{"Coefficient of Friction":1,"Coefficient of Restitution":0}],"Shapes":[{"Type":"HULL","Material Index":0,"Filename":"a.obj"}]}}"#;
    let g = json::read_body_geometry(&Value::parse(hull).unwrap(), &paths).unwrap();
    assert_eq!(g.coll_hulls[0].filename, "../data/a.obj");
}

#[test]
fn a_refused_call_changes_nothing() {
    let v = |t: &str| Value::parse(t).unwrap();
    let mut data = MapData::new();
    data.read(&v("[[0,1],[2,5]]"), false).unwrap();
    let before = data.clone();
    assert!(data.read(&v("[[0,1],[2]]"), false).is_none());
    assert!(data.read(&v("7"), true).is_none());
    assert_eq!(data, before);
    let mut map = Interpolator::new(vec![(2., 7.)], false).unwrap();
    assert!(data.set(&mut map, 1., 1.).is_none());
    assert!(data.set(&mut map, f64::NAN, 1.).is_none());
    assert_eq!(map.table(), [(2., 7.)]);
    let mut pairs = vec![(1., 1.)];
    assert!(data.set_pairs(&mut pairs, 1e308, 1e308).is_none());
    assert_eq!(pairs, [(1., 1.)]);
    data.set(&mut map, 0.5, 1.).unwrap();
    assert_eq!(map.table(), [(0., 1.), (1., 5.), (2., 7.)]);
}

#[test]
fn invalid_yaml_is_refused() {
    let none = Value::parse("{\"path\":\"v\"}").unwrap();
    for (name, document) in [
        ("ReadVector", "v: [1, 2, .inf]"),
        ("ReadVector2", "v: [1, .nan]"),
        ("ReadQuaternion", "v: [1, 2, 3, 1e999]"),
        ("ReadCardanAngles", "v: [.inf, 0, 0]"),
        (
            "ReadCoordinateSystem",
            "v:\n  location: [.nan, 0, 0]\n  orientation: [0, 0, 0]",
        ),
        ("ReadFunction", "v:\n  type: CONSTANT\n  value: .inf"),
        ("ReadFunction", "v:\n  type: DATA\n  data: [[0, 1], [0, 2]]"),
        (
            "ReadContactMaterialData",
            "v:\n  coefficient_of_friction: .nan",
        ),
        (
            "ReadContactMaterialData",
            "v:\n  coefficient_of_friction: 1e39",
        ),
        (
            "ReadCollisionGeometry",
            "v:\n  - type: SPHERE\n    location: [0, 0, 0]\n    radius: .inf",
        ),
        ("ReadCollisionGeometry", "v: 3"),
        ("ReadColor", "v: [1, .inf, 0]"),
        ("ReadColorMapType", "v: [1]"),
        ("ReadVisualizationType", "w: NONE"),
        ("ReadSolverType", "v: ~"),
        ("ReadIntegratorType", "v:\n  a: 1"),
        ("ReadNothing", "v: 1"),
        ("ReadVector", "- 1"),
    ] {
        let error = read_yaml(name, &none, document).unwrap_err();
        assert!(!error.is_empty(), "{name} {document}");
    }
    for options in [
        r#"{"degrees":1}"#,
        r#"{"type":"X"}"#,
        r#"{"files":3}"#,
        r#"{"files":[3]}"#,
        r#"{"path":3}"#,
    ] {
        let options = Value::parse(options).unwrap();
        assert_eq!(
            read_yaml("CheckVersion", &options, "v: 1").unwrap_err(),
            "invalid options"
        );
    }
}

#[test]
fn size_limits() {
    let mut text = format!("[{}]", "0,".repeat((json::MAX_BYTES - 4) / 2) + "0");
    text.push(' ');
    assert_eq!(text.len(), json::MAX_BYTES);
    assert!(json::read_file_json(&text).is_some());
    text.push(' ');
    assert!(json::read_file_json(&text).is_none());
    assert_eq!(read_json("ReadVectorJSON", &Value::Null, &text), None);
    let mut text = "a: 1\n".to_owned();
    text.push_str(&" ".repeat((1 << 20) - text.len()));
    assert!(YamlDocument::parse(&text).is_ok());
    text.push(' ');
    assert!(YamlDocument::parse(&text).is_err());
}
