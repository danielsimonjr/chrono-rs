// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.
//! The results of [super::json_reader] and [super::yaml_reader] as JSON records, by the name of the C++
//! function: what a page receives. A vector is `[x, y, z]`, a quaternion `[e0, e1, e2, e3]`, an
//! enumeration its name in the YAML files, and a shape without a color has the color null.
use super::{json_reader as json, yaml_reader::*};
use crate::{
    assets::point_point::PointPointKind,
    data_path::DataPaths,
    functions::Interpolator,
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::{BodyGeometry, ContactMaterial, FunctionSpec, MeshShape},
};

fn num(v: impl Into<f64>) -> Value {
    Value::Float(v.into())
}

fn text(s: &str) -> Value {
    Value::Str(s.to_owned())
}

fn list(v: &[f64]) -> Value {
    Value::Array(v.iter().map(|&x| num(x)).collect())
}

fn vec3(v: Vec3) -> Value {
    list(&[v.x, v.y, v.z])
}

fn quat(q: Quat) -> Value {
    list(&[q.w, q.x, q.y, q.z])
}

fn frame(f: Frame) -> Value {
    Value::object(vec![("pos", vec3(f.position)), ("rot", quat(f.rotation))])
}

fn rgb(c: [f32; 3]) -> Value {
    list(&c.map(f64::from))
}

fn pairs(points: impl IntoIterator<Item = (f64, f64)>) -> Value {
    Value::Array(points.into_iter().map(|(x, y)| list(&[x, y])).collect())
}

fn array<T>(items: &[T], f: impl Fn(&T) -> Value) -> Value {
    Value::Array(items.iter().map(f).collect())
}

/// The members `mu`, `cr`, `young` and `kt` in N/m² and N/m, `poisson`, `kn`, and `gn` and `gt` in N·s/m.
pub fn material(m: &ContactMaterial) -> Value {
    Value::object(vec![
        ("mu", num(m.mu)),
        ("cr", num(m.cr)),
        ("young", num(m.young)),
        ("poisson", num(m.poisson)),
        ("kn", num(m.kn)),
        ("gn", num(m.gn)),
        ("kt", num(m.kt)),
        ("gt", num(m.gt)),
    ])
}

/// The lists of ChBodyGeometry. A mesh or hull has the resolved name of its file.
pub fn body_geometry(g: &BodyGeometry) -> Value {
    let record = |mut fields: Vec<(&str, Value)>, id: i32, color: Option<[f32; 3]>| {
        fields.push(("material", Value::Int(id.into())));
        fields.push(("color", color.map_or(Value::Null, rgb)));
        Value::object(fields)
    };
    let spheres = |items| {
        array(items, |s: &crate::mbs_yaml::utils::SphereShape| {
            let fields = vec![("pos", vec3(s.pos)), ("radius", num(s.radius))];
            record(fields, s.material, s.color)
        })
    };
    let boxes = |items| {
        array(items, |s: &crate::mbs_yaml::utils::BoxShape| {
            let fields = vec![
                ("pos", vec3(s.pos)),
                ("rot", quat(s.rot)),
                ("dims", vec3(s.dims)),
            ];
            record(fields, s.material, s.color)
        })
    };
    let cylinders = |items| {
        array(items, |s: &crate::mbs_yaml::utils::CylinderShape| {
            let fields = vec![
                ("pos", vec3(s.pos)),
                ("rot", quat(s.rot)),
                ("radius", num(s.radius)),
                ("length", num(s.length)),
            ];
            record(fields, s.material, s.color)
        })
    };
    let meshes = |items| {
        array(items, |s: &MeshShape| {
            let fields = vec![
                ("filename", text(&s.filename)),
                ("pos", vec3(s.pos)),
                ("rot", quat(s.rot)),
                ("scale", num(s.scale)),
                ("radius", num(s.contact_radius)),
            ];
            record(fields, s.material, s.color)
        })
    };
    let hulls = array(&g.coll_hulls, |s| {
        Value::object(vec![
            ("filename", text(&s.filename)),
            ("material", Value::Int(s.material.into())),
        ])
    });
    let file = g.vis_model_file.as_deref().map_or(Value::Null, text);
    Value::object(vec![
        ("materials", array(&g.materials, material)),
        ("coll_spheres", spheres(&g.coll_spheres)),
        ("coll_boxes", boxes(&g.coll_boxes)),
        ("coll_cylinders", cylinders(&g.coll_cylinders)),
        ("coll_hulls", hulls),
        ("coll_meshes", meshes(&g.coll_meshes)),
        ("vis_model_file", file),
        ("vis_spheres", spheres(&g.vis_spheres)),
        ("vis_boxes", boxes(&g.vis_boxes)),
        ("vis_cylinders", cylinders(&g.vis_cylinders)),
        ("vis_meshes", meshes(&g.vis_meshes)),
    ])
}

/// The type of the YAML file and its parameters, with the phase in rad.
pub fn function(f: &FunctionSpec) -> Value {
    let (kind, mut fields) = match f {
        FunctionSpec::Constant(v) => ("CONSTANT", vec![("value", num(*v))]),
        FunctionSpec::Polynomial(c) => ("POLYNOMIAL", vec![("coefficients", list(c))]),
        FunctionSpec::Sine {
            amplitude,
            frequency,
            phase,
            shift,
        } => (
            "SINE",
            vec![
                ("amplitude", num(*amplitude)),
                ("frequency", num(*frequency)),
                ("phase", num(*phase)),
                ("shift", num(*shift)),
            ],
        ),
        FunctionSpec::Ramp { intercept, slope } => (
            "RAMP",
            vec![("intercept", num(*intercept)), ("slope", num(*slope))],
        ),
        FunctionSpec::Data(points) => ("DATA", vec![("data", array(points, |p| list(p)))]),
        FunctionSpec::Controller => ("CONTROLLER", Vec::new()),
        FunctionSpec::Repeat {
            base,
            start,
            width,
            shift,
        } => (
            "REPEAT",
            vec![
                ("start", num(*start)),
                ("width", num(*width)),
                ("shift", num(*shift)),
                ("base", function(base)),
            ],
        ),
    };
    fields.insert(0, ("type", text(kind)));
    Value::object(fields)
}

/// Points `[x, y]` of an option, or none.
fn option_pairs(options: &Value, key: &str) -> Option<Vec<(f64, f64)>> {
    let Some(rows) = options.get(key) else {
        return Some(Vec::new());
    };
    let point = |row| json::read_vector2(row).map(|[x, y]| (x, y));
    rows.as_array()?.iter().map(point).collect()
}

fn option_flag(options: &Value, key: &str, default: bool) -> Option<bool> {
    options.get(key).map_or(Some(default), Value::as_bool)
}

fn option_number(options: &Value, key: &str, default: f64) -> Option<f64> {
    options.get(key).map_or(Some(default), Value::as_f64)
}

/// The result of a ChUtilsJSON function for the text `document`, or None. The options:
/// - `compiled_quirks` of `ReadJointTypeJSON` and `ChMapData`;
/// - `data_path` of `ReadBodyGeometryJSON`, by default that of [DataPaths];
/// - `samples`, a list of `[length or angle, speed]`, of the two functors, which gives `forces` or `torques`;
/// - `x_factor`, `y_factor`, `map` and `pairs` of `ChMapData`, whose document is a list of tables that one
///   object reads: the scaled points are added to the points `map` of a function and to the list `pairs`.
pub fn read_json(name: &str, options: &Value, document: &str) -> Option<Value> {
    if name == "ReadFileJSON" {
        return json::read_file_json(document);
    }
    if document.len() > json::MAX_BYTES {
        return None;
    }
    let a = &Value::parse(document)?;
    let quirks = option_flag(options, "compiled_quirks", false)?;
    let samples = || option_pairs(options, "samples");
    Some(match name {
        "ReadVectorJSON" => vec3(json::read_vector(a)?),
        "ReadVector2JSON" => list(&json::read_vector2(a)?),
        "ReadQuaternionJSON" => quat(json::read_quaternion(a)?),
        "ReadCoordinateSystemJSON" => frame(json::read_coordinate_system(a)?),
        "ReadFrameJSON" => frame(json::read_frame(a)?),
        "ReadColorJSON" => rgb(json::read_color(a)?),
        "ReadMaterialInfoJSON" => material(&json::read_material_info(a)?),
        "ReadBushingDataJSON" => {
            let b = json::read_bushing_data(a)?;
            Value::object(vec![
                ("k_lin", num(b.k_lin)),
                ("d_lin", num(b.d_lin)),
                ("k_rot", num(b.k_rot)),
                ("d_rot", num(b.d_rot)),
                ("k_lin_dof", num(b.k_lin_dof)),
                ("d_lin_dof", num(b.d_lin_dof)),
                ("k_rot_dof", num(b.k_rot_dof)),
                ("d_rot_dof", num(b.d_rot_dof)),
            ])
        }
        "ReadJointTypeJSON" => text(json::read_joint_type(a, quirks)?.name()),
        "ReadBodyGeometryJSON" => {
            let mut paths = DataPaths::default();
            if let Some(path) = options.get("data_path") {
                paths.set_data_path(path.as_str()?).then_some(())?;
            }
            body_geometry(&json::read_body_geometry(a, &paths)?)
        }
        "ReadTSDAGeometryJSON" => match json::read_tsda_geometry(a)?.map(|s| s.kind()) {
            None => Value::Null,
            Some(PointPointKind::Segment) => Value::object(vec![("type", text("SEGMENT"))]),
            Some(PointPointKind::Spring {
                radius,
                resolution,
                turns,
                ..
            }) => Value::object(vec![
                ("type", text("SPRING")),
                ("radius", num(radius)),
                ("resolution", Value::Int(resolution as i64)),
                ("turns", num(turns)),
            ]),
        },
        "ReadTSDAFunctorJSON" => {
            let law = json::read_tsda_functor(a)?;
            let forces: Vec<f64> = samples()?.iter().map(|&(l, v)| law.force(l, v)).collect();
            Value::object(vec![
                ("free_length", num(law.rest_length)),
                ("forces", list(&forces)),
            ])
        }
        "ReadRSDAFunctorJSON" => {
            let (law, angle) = json::read_rsda_functor(a)?;
            let torque = |&(a, v): &(f64, f64)| law.evaluate(0., angle, a, v);
            let torques: Vec<f64> = samples()?.iter().map(torque).collect();
            Value::object(vec![
                ("free_angle", num(angle)),
                ("torques", list(&torques)),
            ])
        }
        "ChMapData" => {
            let mut data = json::MapData::new();
            for table in a.as_array()? {
                data.read(table, quirks)?;
            }
            let x = option_number(options, "x_factor", 1.)?;
            let y = option_number(options, "y_factor", 1.)?;
            let mut map = Interpolator::new(option_pairs(options, "map")?, false)?;
            let mut list = option_pairs(options, "pairs")?;
            data.set(&mut map, x, y)?;
            data.set_pairs(&mut list, x, y)?;
            Value::object(vec![
                ("map", pairs(map.table().iter().copied())),
                ("pairs", pairs(list)),
            ])
        }
        _ => return None,
    })
}

fn handler(h: &YamlFileHandler, options: &Value, exists: &dyn Fn(&str) -> bool) -> Value {
    let kind = match h.path_type() {
        PathType::Abs => "ABS",
        PathType::Rel => "REL",
    };
    let file = options.get("file").and_then(Value::as_str);
    let full = file.map_or(Ok(None), |name| h.filename(name, exists).map(Some));
    let mut fields = vec![
        ("type", text(kind)),
        ("reference", text(h.reference_directory())),
        ("relative", text(h.relative_path())),
        ("info", text(&h.info())),
    ];
    match full {
        Ok(name) => fields.push(("filename", name.map_or(Value::Null, |n| text(&n)))),
        Err(e) => fields.push(("error", text(&e.to_string()))),
    }
    Value::object(fields)
}

/// The result of a ChUtilsYAML function for the node `path` of the text `document`, or the error. The options:
/// - `path`, by default the whole document;
/// - `degrees` of the functions with angles, by default true;
/// - `visualization`, `collision`, `materials` and `compiled_quirks` of `ReadBodyGeometry`;
/// - the file handler: `type` (`ABS` or `REL`), `reference_file` or `reference_directory`, and `relative`;
/// - `files`, the names of the files that exist; without it every file does;
/// - `file` of `ChYamlFileHandler` and `ChYamlFileHandler::Read`, the name to resolve.
pub fn read_yaml(name: &str, options: &Value, document: &str) -> Result<Value, String> {
    let bad = || "invalid options".to_owned();
    let string = |key: &str| match options.get(key) {
        None => Ok(None),
        Some(v) => v.as_str().map(Some).ok_or_else(bad),
    };
    let flag = |key, default| option_flag(options, key, default).ok_or_else(bad);
    let path = string("path")?.unwrap_or("");
    let degrees = flag("degrees", true)?;
    let mut files = YamlFileHandler::new();
    match string("type")? {
        None => {}
        Some("ABS") => files.set_type(PathType::Abs),
        Some("REL") => files.set_type(PathType::Rel),
        Some(_) => return Err(bad()),
    }
    let message = |e: crate::mbs_yaml::YamlError| e.to_string();
    for (key, kind) in [
        ("reference_file", PathKind::File),
        ("reference_directory", PathKind::Directory),
    ] {
        if let Some(path) = string(key)? {
            files
                .set_reference_directory(path, Some(kind))
                .map_err(message)?;
        }
    }
    if let Some(relative) = string("relative")? {
        files.set_relative_path(relative);
    }
    let existing = match options.get("files") {
        None => None,
        Some(v) => {
            let names: Option<std::collections::BTreeSet<&str>> = v
                .as_array()
                .ok_or_else(bad)?
                .iter()
                .map(Value::as_str)
                .collect();
            Some(names.ok_or_else(bad)?)
        }
    };
    let exists = |file: &str| existing.as_ref().is_none_or(|set| set.contains(file));
    if name == "ChYamlFileHandler" {
        return Ok(handler(&files, options, &exists));
    }
    let doc = YamlDocument::parse(document).map_err(message)?;
    match name {
        "ChYamlFileHandler::Read" => files
            .read(&doc, path)
            .map(|()| handler(&files, options, &exists)),
        "CheckVersion" => doc.check_version(path).map(|()| Value::Bool(true)),
        "ReadVector" => doc.read_vector(path).map(vec3),
        "ReadVector2" => doc.read_vector2(path).map(|v| list(&v)),
        "ReadQuaternion" => doc.read_quaternion(path).map(quat),
        "ReadCardanAngles" => doc.read_cardan_angles(path, degrees).map(quat),
        "ReadRotation" => doc.read_rotation(path, degrees).map(quat),
        "ReadCoordinateSystem" => doc.read_coordinate_system(path, degrees).map(frame),
        "ReadFunction" => doc.read_function(path, degrees).map(|f| function(&f)),
        "ReadContactMaterialData" => doc.read_contact_material_data(path).map(|m| material(&m)),
        "ReadBodyGeometry" => {
            let o = GeometryOptions {
                use_degrees: degrees,
                read_visualization: flag("visualization", true)?,
                read_collision: flag("collision", true)?,
                read_contact_materials: flag("materials", true)?,
                compiled_quirks: flag("compiled_quirks", false)?,
            };
            doc.read_body_geometry(path, &files, o, &exists)
                .map(|g| body_geometry(&g))
        }
        "ReadCollisionGeometry" => doc
            .read_collision_geometry(path, &files, degrees, &exists)
            .map(|g| body_geometry(&g)),
        "ReadColor" => doc.read_color(path).map(rgb),
        "ReadColorMapType" => doc.read_color_map_type(path).map(|c| text(c.type_name())),
        "ReadVisualizationType" => doc.read_visualization_type(path).map(|v| text(v.name())),
        "ReadSolverType" => doc.read_solver_type(path).map(|t| text(t.name())),
        "ReadIntegratorType" => doc.read_integrator_type(path).map(|t| text(t.name())),
        "PrintNodeType" => Ok(text(doc.node_type(path))),
        _ => return Err("unknown function".to_owned()),
    }
    .map_err(message)
}
