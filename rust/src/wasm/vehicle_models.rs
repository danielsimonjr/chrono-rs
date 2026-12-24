//! Descriptions of the chrono_models/vehicle classes, see [crate::vehicle_models].
use super::geometry::INPUT;

// Replace INPUT with the UTF-8 text and return its length, or -1.
fn output(text: Option<String>) -> i32 {
    let Some(text) = text.filter(|t| !t.is_empty() && t.len() <= i32::MAX as usize) else {
        return -1;
    };
    let n = text.len() as i32;
    INPUT.with(|input| input.replace(text.into_bytes()));
    n
}

/// 0: the class names, one `vehicle<TAB>class` line each. 1: the JSON
/// description of the class named in INPUT. 2: the TIR text of the
/// `data/vehicle` file named in INPUT. 3 to 6: the description of the class
/// named in INPUT with the track brake of
/// [crate::vehicle_models::tracked_json]: 3 shafts, 4 simple, 5 shafts with
/// `compiled_quirks`, 6 simple with `compiled_quirks`. 7: the description of
/// [crate::vehicle_models::compiled_json] with `compiled_quirks`. 8: the part data of
/// [crate::vehicle_models::tracked] as a JSON object (`side`, `mesh`, `guidePin`,
/// `treadMeshName` and `armBushing`, the four numbers of `use_bushings`; null where the
/// class has none). 9 to 12: the shapes of
/// [crate::vehicle_models::tracked::part_visuals] for `NONE`, `PRIMITIVES`, `MESH` and
/// `COLLISION` as a JSON array of bodies, each an array of shapes. Replaces INPUT with the
/// UTF-8 result and returns its length in bytes, or -1 for an unknown name or
/// kind.
#[no_mangle]
pub extern "C" fn vehicle_model_get(kind: u32) -> i32 {
    let name = INPUT.with_borrow(|bytes| std::str::from_utf8(bytes).map(str::to_owned).ok());
    output(match (kind, name) {
        (0, _) => Some(
            crate::vehicle_models::classes()
                .iter()
                .map(|(vehicle, class)| format!("{vehicle}\t{class}\n"))
                .collect(),
        ),
        (1, Some(name)) => crate::vehicle_models::json(&name),
        (2, Some(name)) => crate::vehicle_models::tir(&name).map(str::to_owned),
        (3..=6, Some(name)) => {
            use crate::vehicle_models::BrakeType;
            let brake = if kind % 2 == 1 {
                BrakeType::Shafts
            } else {
                BrakeType::Simple
            };
            crate::vehicle_models::tracked_json(&name, brake, kind >= 5)
        }
        (7, Some(name)) => crate::vehicle_models::compiled_json(&name, true),
        (8, Some(name)) => part_info(&name),
        (9..=12, Some(name)) => {
            use crate::mbs_yaml::utils::VisualizationType as V;
            let vis = [V::None, V::Primitives, V::Mesh, V::Collision][kind as usize - 9];
            crate::vehicle_models::tracked::part_visuals(&name, vis).map(|bodies| visuals(&bodies))
        }
        _ => None,
    })
}

// A JSON string of text without quotes or backslashes, or null.
fn quoted(text: Option<&str>) -> String {
    text.filter(|t| !t.contains(['"', '\\']))
        .map_or("null".to_owned(), |t| format!("\"{t}\""))
}

fn part_info(class: &str) -> Option<String> {
    use crate::vehicle_models::{json, tracked};
    json(class)?;
    let side = tracked::vehicle_side(class).map(|s| match s {
        crate::wheel::Side::Left => "LEFT",
        crate::wheel::Side::Right => "RIGHT",
    });
    let pin = tracked::guide_pin_type(class).map(|p| match p {
        tracked::GuidePinType::CentralPin => "CENTRAL_PIN",
        tracked::GuidePinType::LateralPin => "LATERAL_PIN",
    });
    let bushing = tracked::arm_bushing_data(class, true)
        .flatten()
        .map_or("null".to_owned(), |b| {
            format!(
                "[{:?},{:?},{:?},{:?}]",
                b.linear[0], b.linear[1], b.rotational[0], b.rotational[1]
            )
        });
    Some(format!(
        "{{\"side\":{},\"mesh\":{},\"guidePin\":{},\"treadMeshName\":{},\"armBushing\":{bushing}}}",
        quoted(side),
        quoted(tracked::mesh_file(class)),
        quoted(pin),
        quoted(tracked::tread_mesh_name(class)),
    ))
}

fn visuals(bodies: &[Vec<crate::vehicle_models::tracked::ModelShape>]) -> String {
    use crate::driveline::track::VisualShape;
    use crate::math::{Frame, Vec3};
    use crate::vehicle_models::tracked::ModelShape;
    let v3 = |v: Vec3| format!("[{:?},{:?},{:?}]", v.x, v.y, v.z);
    let pose = |f: Frame| {
        let q = f.rotation;
        format!(
            "\"position\":{},\"rotation\":[{:?},{:?},{:?},{:?}]",
            v3(f.position),
            q.w,
            q.x,
            q.y,
            q.z
        )
    };
    let shape = |s: &ModelShape| {
        match s {
        ModelShape::MeshFile { file, name } => format!(
            "{{\"type\":\"meshFile\",\"file\":{},\"name\":{}}}",
            quoted(Some(file)),
            quoted(Some(name))
        ),
        ModelShape::GearMesh {
            radius,
            width,
            delta,
            name,
        } => format!(
            "{{\"type\":\"gearMesh\",\"radius\":{radius:?},\"width\":{width:?},\"delta\":{delta:?},\"name\":{}}}",
            quoted(Some(name))
        ),
        ModelShape::Primitive { shape, name } => {
            let body = match shape {
                VisualShape::Sphere { center, radius } => {
                    format!("\"type\":\"sphere\",\"center\":{},\"radius\":{radius:?}", v3(*center))
                }
                VisualShape::Box { frame, size } => {
                    format!("\"type\":\"box\",{},\"size\":{}", pose(*frame), v3(*size))
                }
                VisualShape::Cylinder { ends, radius } => format!(
                    "\"type\":\"cylinder\",\"ends\":[{},{}],\"radius\":{radius:?}",
                    v3(ends[0]),
                    v3(ends[1])
                ),
                VisualShape::Outline { frame, pieces } => {
                    format!("\"type\":\"outline\",{},\"pieces\":{pieces}", pose(*frame))
                }
                VisualShape::Mesh { vertices, faces } => format!(
                    "\"type\":\"mesh\",\"vertices\":[{}],\"faces\":[{}]",
                    vertices.iter().map(|&v| v3(v)).collect::<Vec<_>>().join(","),
                    faces
                        .iter()
                        .map(|f| format!("[{},{},{}]", f[0], f[1], f[2]))
                        .collect::<Vec<_>>()
                        .join(",")
                ),
            };
            format!("{{{body},\"name\":{}}}", quoted(Some(name)))
        }
    }
    };
    let body =
        |b: &Vec<ModelShape>| format!("[{}]", b.iter().map(shape).collect::<Vec<_>>().join(","));
    format!(
        "[{}]",
        bodies.iter().map(body).collect::<Vec<_>>().join(",")
    )
}
