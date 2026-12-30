//! Descriptions of the chrono_models/vehicle classes, see [crate::vehicle_models].
use super::geometry::INPUT;

// Replace INPUT with the UTF-8 text and return its length, or -1.
pub(super) fn output(text: Option<String>) -> i32 {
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

// The JSON of a shape of [crate::vehicle_models::tracked::ModelShape].
fn shape_json(s: &crate::vehicle_models::tracked::ModelShape) -> String {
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
}

fn visuals(bodies: &[Vec<crate::vehicle_models::tracked::ModelShape>]) -> String {
    let body = |b: &Vec<crate::vehicle_models::tracked::ModelShape>| {
        format!(
            "[{}]",
            b.iter().map(shape_json).collect::<Vec<_>>().join(",")
        )
    };
    format!(
        "[{}]",
        bodies.iter().map(body).collect::<Vec<_>>().join(",")
    )
}

/// The description of the tire class named in INPUT with the contact mesh of
/// `use_mesh`, see [crate::vehicle_models::tire_output::tire_visual]: a JSON
/// `RigidTire` with "Contact Mesh". Replaces INPUT and returns the length in
/// bytes, or -1 for a class without a contact mesh.
#[no_mangle]
pub extern "C" fn vehicle_model_mesh_tire() -> i32 {
    output(INPUT.with_borrow(|bytes| {
        crate::vehicle_models::tire_output::mesh_tire_json(std::str::from_utf8(bytes).ok()?)
    }))
}

/// [crate::vehicle_models::feda::pac02_file]: the index (0 to 3) of the TIR
/// file that `FEDA_Pac02Tire` loads at the inflation `pressure` in Pa, or -1
/// for a pressure that is not finite.
#[no_mangle]
pub extern "C" fn vehicle_model_feda_pac02_file(pressure: f64) -> i32 {
    crate::vehicle_models::feda::pac02_file(pressure).map_or(-1, |i| i as i32)
}

/// [crate::vehicle_models::feda::pac02_json]: replaces INPUT with the
/// description of `FEDA_Pac02Tire` at the inflation `pressure` in Pa and
/// returns its length in bytes, or -1 for a pressure that is not finite.
#[no_mangle]
pub extern "C" fn vehicle_model_feda_pac02_json(pressure: f64) -> i32 {
    output(crate::vehicle_models::feda::pac02_json(pressure))
}

/// [crate::vehicle_models::car_vehicles::hardpoint_locations] of the vehicle class named
/// in INPUT: DATA holds the points xyz of the front, then of the rear axle.
/// Replaces INPUT with their names, one per line, the two axles separated by
/// NUL and an axle without a log empty, and returns the length in bytes, or -1,
/// with INPUT and DATA unchanged, for another class.
#[no_mangle]
pub extern "C" fn vehicle_model_hardpoints() -> i32 {
    let axles = INPUT.with_borrow(|bytes| {
        let class = std::str::from_utf8(bytes).ok()?;
        crate::vehicle_models::car_vehicles::hardpoint_locations(class)
    });
    let Some(axles) = axles else {
        return -1;
    };
    let points = axles.iter().flatten().flatten();
    let values = points.flat_map(|(_, p)| [p.x, p.y, p.z]).collect();
    super::geometry::DATA.set(values);
    let names = axles.map(|axle| {
        let names: Vec<_> = axle.into_iter().flatten().map(|(n, _)| n).collect();
        names.join("\n")
    });
    output(Some(names.join("\0")))
}

/// [crate::vehicle_models::car_wrappers::ArtcarOptions::json]: replaces the class name in INPUT with its description under
/// the motor voltage ratio, the stall torque (N·m) and the rolling resistance coefficient of `artcar::ARTcar` and returns
/// the length in bytes, or -1, with INPUT unchanged, for another name or a value that is refused.
#[no_mangle]
pub extern "C" fn vehicle_model_artcar(
    voltage_ratio: f64,
    stall_torque: f64,
    rolling_resistance: f64,
) -> i32 {
    let options = crate::vehicle_models::car_wrappers::ArtcarOptions {
        voltage_ratio,
        stall_torque,
        rolling_resistance,
    };
    output(INPUT.with_borrow(|bytes| options.json(std::str::from_utf8(bytes).ok()?)))
}

/// [crate::vehicle_models::feda::suspension_json]: replaces INPUT with the description of the front or `rear` double
/// wishbone of the FEDA for a ride height and a damper mode and returns its length in bytes, or -1 for another damper
/// mode than 2 and 3.
#[no_mangle]
pub extern "C" fn vehicle_model_feda_suspension_json(
    rear: bool,
    ride_height: i32,
    damper_mode: i32,
) -> i32 {
    use crate::vehicle_models::feda::{suspension_json, Axle};
    let axle = if rear { Axle::Rear } else { Axle::Front };
    output(suspension_json(axle, ride_height, damper_mode))
}

/// [crate::vehicle_models::plots::characteristic_plots] of the class named in the NUL-separated INPUT, before the
/// directory and the part name. Replaces INPUT with the path, NUL and the script and returns the length in bytes, or -1
/// for another class or invalid input.
#[no_mangle]
pub extern "C" fn vehicle_model_tire_plots(compiled_quirks: bool) -> i32 {
    let input = INPUT.with_borrow(|bytes| {
        // A class name, a directory and a part name of at most 1024 bytes each, and two separators.
        (bytes.len() <= 3 * 1024 + 2).then(|| std::str::from_utf8(bytes).map(str::to_owned).ok())?
    });
    let plot = input.and_then(|input| {
        let mut fields = input.split('\0');
        let (class, directory, part) = (fields.next()?, fields.next()?, fields.next()?);
        if fields.next().is_some() {
            return None;
        }
        crate::vehicle_models::plots::characteristic_plots(class, directory, part, compiled_quirks)
    });
    output(plot.map(|p| format!("{}\0{}", p.path, p.script)))
}

/// [crate::vehicle_models::wrapper::VehicleModel]: build the wrapper named
/// in the NUL-separated INPUT with its options and `Initialize` it in the
/// shared world as the vehicle of the `wheeled_sync_*` calls. INPUT: the
/// name, then `key=value` options, each at most once: `contact` (0 NSC, 1
/// SMC), `fixed` (0, 1), `collision` (0 none, 1 primitives, 2 hulls, 3
/// mesh), `brake` (0 simple, 1 shafts), `drive` (0 FWD, 1 RWD, 2 AWD, 3
/// AWD6, 4 AWD8, 5 simple, 6 simple XWD), `steering` (0 Pitman arm, 1 Pitman
/// arm shafts, 2 rack-pinion, 3 rotary arm), `engine` (0 shafts, 1 simple
/// map, 2 simple), `transmission` (0 automatic shafts, 1 automatic simple
/// map, 2 automatic simple CVT, 3 manual shafts), `tire` (0 rigid, 1 rigid
/// mesh, 2 Fiala, 3 TMeasy, 4 TMsimple, 5 Pac89, 6 Pac02, 7 ANCF, 8 ANCF
/// lumped, 9 Reissner), `operation` (0 road, 1 soil, 2 sand), `pressure`
/// (Pa), `tireStep` (s), `tireCollision` (0
/// single point, 1 four points, 2 envelope), `position` (x, y,
/// z m), `rotation` (unit quaternion), `speed` (m/s), `wheelSpeeds` (rad/s,
/// two per axle), `drag` (cd, area m², air density kg/m³), `brakeLocking` (0
/// or 1), `tierodBodies` (0 or 1), `walkingBeam` (0 or 1, MTV alone),
/// `voltageRatio`, `stallTorque` (N·m) and `rollingResistance` (ARTcar alone) and
/// `quirks` (0 or 1:
/// [VehicleModel::set_compiled_quirks]). Lists are
/// comma-separated. After the options, U+0001 before each path and each text: the
/// Wavefront files of [vehicle_model_contact_files] by their paths in `data/vehicle`. DATA receives the values of `wheeled_sync_add`. Returns
/// their number, or 0 with the system unchanged for an unknown name or option,
/// a `contact` that is not the contact law of the shared world, a value that
/// the setter refuses, an option that the port does not build yet or while the
/// bodies of an installed vehicle are in the world.
///
/// [VehicleModel::set_compiled_quirks]: crate::vehicle_models::wrapper::VehicleModel::set_compiled_quirks
#[no_mangle]
pub extern "C" fn vehicle_model_add() -> usize {
    add_model(None)
}

/// Install an HMMWV with the replacement chassis geometry supplied in DATA.
#[no_mangle]
pub extern "C" fn vehicle_model_add_geometry() -> usize {
    super::body_shapes::vehicle_geometry().map_or(0, |g| add_model(Some(g)))
}

fn add_model(geometry: Option<crate::utils::body_geometry::BodyGeometry>) -> usize {
    let Some(model) = INPUT.with_borrow(|bytes| read_model(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    let given = INPUT.with_borrow(|bytes| {
        let mut fields = bytes.split(|b| *b == 0).skip(1);
        fields.any(|f| f.starts_with(b"contact="))
    });
    super::wheeled_sync::install(|world, train, links| {
        if given && world.contact_method() != Some(model.options().contact_method) {
            return None;
        }
        INPUT.with_borrow(|bytes| {
            let (_, files) = split_files(std::str::from_utf8(bytes).ok()?)?;
            let read = |file: &str| files.get(file).map(|t| (*t).to_owned());
            model
                .initialize_in_with_geometry((world, train, links), &read, geometry.as_ref())
                .ok()
        })
    })
}

/// [VehicleModel::visual_shapes] of the vehicle that [vehicle_model_add]
/// built with the same INPUT, for a visualization type (0 none, 1 primitives,
/// 2 mesh, 3 collision) of the chassis, suspensions, steering mechanisms,
/// wheels, tires, rear chassis, subchassis and the suspensions, wheels and tires of a trailer. Replaces INPUT with JSON and returns its length in bytes:
/// `{"bodies":[...],"links":[...]}`. A shape of a body has `part` (0 chassis,
/// 1 suspension, 2 steering, 3 wheel, 4 tire, 5 rear chassis, 6 anti-roll bar, 7 subchassis, 8 to 10 the
/// suspension, wheel and tire of a trailer), `body`, `type` ("sphere",
/// "box", "cylinder" or "mesh"), `position` and `rotation` in the body, and
/// `radius`, `height`, `size` or `file`; a link has `part`, `type` ("tsda" or
/// "distance"), `id` and `coil` (radius, resolution and turns, or null for a
/// segment). -1, with INPUT unchanged, for a code above 3 and without that vehicle.
///
/// [VehicleModel::visual_shapes]: crate::vehicle_models::wrapper::VehicleModel::visual_shapes
#[no_mangle]
pub extern "C" fn vehicle_model_visuals(
    chassis: u32,
    suspension: u32,
    steering: u32,
    wheel: u32,
    tire: u32,
    chassis_rear: u32,
    subchassis: u32,
    trailer_suspension: u32,
    trailer_wheel: u32,
    trailer_tire: u32,
) -> i32 {
    let types = (|| {
        Some(crate::vehicle_models::wrapper::VehicleVisualization {
            chassis: visualization_type(chassis)?,
            suspension: visualization_type(suspension)?,
            steering: visualization_type(steering)?,
            wheel: visualization_type(wheel)?,
            tire: visualization_type(tire)?,
            chassis_rear: visualization_type(chassis_rear)?,
            subchassis: visualization_type(subchassis)?,
            trailer_suspension: visualization_type(trailer_suspension)?,
            trailer_wheel: visualization_type(trailer_wheel)?,
            trailer_tire: visualization_type(trailer_tire)?,
        })
    })();
    let Some(types) = types else {
        return -1;
    };
    let Some(model) = INPUT.with_borrow(|bytes| read_model(std::str::from_utf8(bytes).ok()?))
    else {
        return -1;
    };
    let shapes = super::wheeled_sync::with_vehicle(|car| {
        super::WORLD.with_borrow(|world| model.visual_shapes(world, car, types).ok())
    });
    output(shapes.flatten().map(|s| shapes_json(&s)))
}

fn visualization_type(code: u32) -> Option<crate::mbs_yaml::utils::VisualizationType> {
    use crate::mbs_yaml::utils::VisualizationType as V;
    [V::None, V::Primitives, V::Mesh, V::Collision]
        .get(code as usize)
        .copied()
}

// The JSON of [vehicle_model_visuals].
pub(super) fn shapes_json(shapes: &crate::vehicle_models::wrapper::VehicleShapes) -> String {
    use crate::axle::{LinkShape, VisualLink};
    use crate::vehicle_core::record::ShapeKind;
    let bodies = shapes.bodies.iter().map(|s| {
        let i = &s.item;
        let (p, q, l) = (i.frame.position, i.frame.rotation, i.lengths);
        let rest = match i.kind {
            ShapeKind::Sphere => format!("\"type\":\"sphere\",\"radius\":{:?}", i.radius),
            ShapeKind::Box => {
                format!("\"type\":\"box\",\"size\":[{:?},{:?},{:?}]", l.x, l.y, l.z)
            }
            ShapeKind::Cylinder => format!(
                "\"type\":\"cylinder\",\"radius\":{:?},\"height\":{:?}",
                i.radius, i.height
            ),
            _ => {
                let mut mesh = String::from("\"type\":\"mesh\",\"file\":");
                match i.name.as_deref() {
                    Some(file) => crate::json::write_string(file, &mut mesh),
                    None => mesh.push_str("null"),
                }
                mesh
            },
        };
        format!(
            "{{\"part\":{},\"body\":{},\"position\":[{:?},{:?},{:?}],\"rotation\":[{:?},{:?},{:?},{:?}],{rest}}}",
            s.part as u8, s.body, p.x, p.y, p.z, q.w, q.x, q.y, q.z
        )
    });
    let links = shapes.links.iter().map(|(part, link)| {
        let (kind, id, shape) = match link {
            VisualLink::Tsda(id, shape) => ("tsda", id, shape),
            VisualLink::Distance(id, shape) => ("distance", id, shape),
        };
        let coil = match shape {
            LinkShape::Segment => "null".to_owned(),
            LinkShape::Spring {
                radius,
                resolution,
                turns,
            } => {
                format!("{{\"radius\":{radius:?},\"resolution\":{resolution},\"turns\":{turns:?}}}")
            }
        };
        format!(
            "{{\"part\":{},\"type\":\"{kind}\",\"id\":{id},\"coil\":{coil}}}",
            *part as u8
        )
    });
    let (bodies, links): (Vec<_>, Vec<_>) = (bodies.collect(), links.collect());
    format!(
        "{{\"bodies\":[{}],\"links\":[{}]}}",
        bodies.join(","),
        links.join(",")
    )
}

/// The classes that the wrapper of `vehicle_model_add` builds with its options, without an installation: INPUT
/// holds the same fields. Replaces INPUT with the vehicle, engine, transmission and tire class (empty where the
/// wrapper builds none), then the largest tire speed in m/s (`mrole::GetMaxTireSpeed`, empty for a wrapper without
/// it), then the options in force as comma-separated numbers: contact, fixed, collision, brake, drive, steering,
/// engine, transmission, tire, operation (codes of `vehicle_model_add`), tire step size, position, rotation, speed,
/// the four wheel speeds, brake locking and 1 where a drag is set; the fields are separated by NUL. Returns the
/// length in bytes, or -1 for options that `vehicle_model_add` cannot read or that no class of the wrapper serves.
#[no_mangle]
pub extern "C" fn vehicle_model_parts() -> i32 {
    output(INPUT.with_borrow(|bytes| {
        let model = read_model(std::str::from_utf8(bytes).ok()?)?;
        let parts = model.parts().ok()?;
        let o = model.options();
        let (p, q) = (o.init_position.position, o.init_position.rotation);
        let mut numbers = vec![
            f64::from(u8::from(
                o.contact_method == crate::physics::contact_material::ContactMethod::Smc,
            )),
            f64::from(u8::from(o.chassis_fixed)),
            f64::from(o.chassis_collision as u8),
            f64::from(u8::from(
                o.brake == crate::vehicle_models::BrakeType::Shafts,
            )),
            f64::from(o.drive as u8),
            f64::from(o.steering as u8),
            f64::from(o.engine as u8),
            f64::from(o.transmission as u8),
            f64::from(o.tire as u8),
            f64::from(o.operation as u8),
            o.tire_step_size,
        ];
        numbers.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z, o.init_fwd_vel]);
        numbers.extend(o.init_wheel_ang_vel);
        numbers.extend([
            f64::from(u8::from(o.brake_locking)),
            f64::from(u8::from(o.aerodynamic_drag.is_some())),
        ]);
        if let Some((height, mode)) = model.feda_settings() {
            numbers.extend([height.into(), f64::from(mode), o.tire_pressure]);
        }
        let numbers: Vec<String> = numbers.iter().map(|v| format!("{v:?}")).collect();
        Some(format!(
            "{}\0{}\0{}\0{}\0{}\0{}",
            parts.vehicle,
            parts.engine.unwrap_or(""),
            parts.transmission.unwrap_or(""),
            parts.tire,
            model
                .max_tire_speed()
                .map_or(String::new(), |v| format!("{v:?}")),
            numbers.join(","),
        ))
    }))
}

/// Friction, restitution, Young modulus (Pa), Poisson ratio, kn, gn, kt and gt; the last six are -1 in an NSC system.
fn material_numbers(m: &crate::physics::contact_material::ContactMaterial) -> [f64; 8] {
    use crate::physics::contact_material::ContactMaterial;
    let (f, rest) = match m {
        ContactMaterial::Nsc(m) => (m.friction, [-1.; 6]),
        ContactMaterial::Smc(m) => (
            m.friction,
            [m.young_modulus, m.poisson_ratio, m.kn, m.gn, m.kt, m.gt],
        ),
    };
    let mut out = [0.; 8];
    out[..2].copy_from_slice(&[f.static_friction, f.restitution]);
    out[2..].copy_from_slice(&rest);
    out.map(f64::from)
}

/// The largest result of the contact functions of the models, 32 MiB of numbers.
const MAX_CONTACT_NUMBERS: usize = 1 << 22;

/// The parts of a shape of a collision model: type, sizes, sweep radius, points and triangles in the layout of
/// [vehicle_model_contact]. None for a shape that no model class makes.
type ShapeParts<'a> = (
    f64,
    crate::math::Vec3,
    f64,
    &'a [crate::math::Vec3],
    &'a [[usize; 3]],
);
fn shape_parts(geometry: &crate::collision::ShapeGeometry) -> Option<ShapeParts<'_>> {
    use crate::{collision::ShapeGeometry, math::Vec3};
    Some(match geometry {
        ShapeGeometry::Sphere(Some(s)) => (4., Vec3::new(s.radius(), 0., 0.), 0., &[], &[]),
        ShapeGeometry::Cone(Some(c)) => (5., Vec3::new(c.radius(), c.height(), 0.), 0., &[], &[]),
        ShapeGeometry::Box(Some(b)) => (0., b.lengths(), 0., &[], &[]),
        ShapeGeometry::ConvexHull(points) => (1., Vec3::ZERO, 0., points, &[]),
        ShapeGeometry::TriangleMesh {
            mesh: Some(m),
            radius,
            ..
        } => (2., Vec3::ZERO, *radius, m.vertices(), m.faces()),
        ShapeGeometry::Cylinder(Some(c)) => {
            (3., Vec3::new(c.radius(), c.height(), 0.), 0., &[], &[])
        }
        _ => return None,
    })
}

type Model = crate::collision::model::CollisionModel;

/// The count of the numbers that [push_collision_model] appends. None for a model that it refuses.
fn collision_model_numbers(model: Option<&Model>) -> Option<usize> {
    let shapes = model.map_or(&[][..], |m| m.shape_instances());
    shapes.iter().try_fold(4, |n, s| {
        s.shape.material()?;
        let (.., points, faces) = shape_parts(s.shape.geometry())?;
        Some(n + 22 + 3 * (points.len() + faces.len()))
    })
}

/// Write the numbers of `write`, at most `count`, into the memory of DATA and return their count, or 0 with DATA
/// unchanged for more than [MAX_CONTACT_NUMBERS]. A second copy of the result would double the memory of a call.
fn contact_output(count: usize, write: impl FnOnce(&mut Vec<f64>) -> Option<()>) -> usize {
    if count > MAX_CONTACT_NUMBERS {
        return 0;
    }
    super::geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        out.reserve_exact(count);
        write(out).map_or(0, |()| out.len())
    })
}

/// Append a collision model in the layout of [vehicle_model_contact]. None for a model that
/// [collision_model_numbers] refuses.
fn push_collision_model(out: &mut Vec<f64>, model: Option<&Model>) -> Option<()> {
    let Some(model) = model else {
        out.extend([0., -1., 0., 0.]);
        return Some(());
    };
    out.extend([
        model.num_shapes() as f64,
        f64::from(model.family()),
        f64::from(model.family_group()),
        f64::from(model.family_mask()),
    ]);
    for s in model.shape_instances() {
        let (code, size, radius, points, faces) = shape_parts(s.shape.geometry())?;
        let (p, q) = (s.frame.position, s.frame.rotation);
        out.extend([code, size.x, size.y, size.z, p.x, p.y, p.z]);
        out.extend([q.w, q.x, q.y, q.z]);
        out.extend(material_numbers(s.shape.material()?));
        out.extend([radius, points.len() as f64, faces.len() as f64]);
        out.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]));
        out.extend(faces.iter().flatten().map(|&i| i as f64));
    }
    Some(())
}

/// The collision models that `Initialize` of the wrapper of INPUT (the fields and files of [vehicle_model_add]) gives
/// its chassis and spindles
/// ([VehicleModel::chassis_collision_models](crate::vehicle_models::wrapper::VehicleModel::chassis_collision_models)
/// and `spindle_collision_models`). DATA receives the contact method (0 NSC, 1 SMC), the number of chassis and a model
/// for each, then the number of axles and the models of the left and right spindle of each.
///
/// A model is its shape count, family (-1 without a model), family group and mask; per shape its type (0 box, 1 convex
/// hull, 2 triangle mesh, 3 cylinder along Z), three sizes (m: the side lengths of a box, the radius and height of a
/// cylinder and 0, else 0), position (m), rotation e0 e1 e2 e3, material (friction, restitution, Young modulus in Pa,
/// Poisson ratio, kn, gn, kt and gt; the last six are -1 in an NSC system), sweep radius (m), point count, triangle
/// count, points (m) and vertex indices of the triangles. Returns the number of values, or 0 with DATA unchanged for
/// refused options and a missing file.
#[no_mangle]
pub extern "C" fn vehicle_model_contact() -> usize {
    model_contact(None)
}

/// As vehicle_model_contact, replacing the HMMWV chassis from the geometry in DATA.
#[no_mangle]
pub extern "C" fn vehicle_model_custom_contact() -> usize {
    super::body_shapes::vehicle_geometry().map_or(0, |geometry| model_contact(Some(geometry)))
}

fn model_contact(geometry: Option<crate::utils::body_geometry::BodyGeometry>) -> usize {
    use crate::physics::contact_material::ContactMethod;
    let models = INPUT.with_borrow(|bytes| {
        let (model, files) = read_model_files(std::str::from_utf8(bytes).ok()?)?;
        let method = model.options().contact_method;
        let read = |file: &str| files.get(file).map(|t| (*t).to_owned());
        let chassis = match &geometry {
            Some(g) => vec![Some(model.chassis_collision_geometry(method, g).ok()?)],
            None => model.chassis_collision_models(method, &read).ok()?,
        };
        let spindles = model.spindle_collision_models(method, &read).ok()?;
        let spindle_models = spindles.iter().flatten();
        let count = chassis
            .iter()
            .chain(spindle_models)
            .try_fold(3, |n, m| Some(n + collision_model_numbers(m.as_ref())?))?;
        Some((method, chassis, spindles, count))
    });
    let Some((method, chassis, spindles, count)) = models else {
        return 0;
    };
    contact_output(count, |out| {
        out.extend([
            f64::from(method == ContactMethod::Smc),
            chassis.len() as f64,
        ]);
        for model in &chassis {
            push_collision_model(out, model.as_ref())?;
        }
        out.push(spindles.len() as f64);
        spindles
            .iter()
            .flatten()
            .try_for_each(|model| push_collision_model(out, model.as_ref()))
    })
}

/// [crate::vehicle_models::contact::chassis_collision_model] of the chassis class that INPUT names, before the files
/// of [vehicle_model_add], for a collision type (0 none, 1 primitives, 2 hulls, 3 mesh) in an SMC or NSC system. DATA
/// receives the model in the layout of [vehicle_model_contact]. Returns the number of values, or 0 with DATA
/// unchanged for another class or type and a missing file.
#[no_mangle]
pub extern "C" fn vehicle_model_chassis_contact(
    collision: u32,
    smc: bool,
    compiled_quirks: bool,
) -> usize {
    use crate::physics::contact_material::ContactMethod;
    let model = INPUT.with_borrow(|bytes| {
        let (class, files) = split_files(std::str::from_utf8(bytes).ok()?)?;
        let method = if smc {
            ContactMethod::Smc
        } else {
            ContactMethod::Nsc
        };
        let read = |file: &str| files.get(file).map(|t| (*t).to_owned());
        let collision = collision_type(collision as usize)?;
        let model = crate::vehicle_models::contact::chassis_collision_model(
            class,
            collision,
            method,
            &read,
            compiled_quirks,
        );
        let model = model.ok()?;
        Some((collision_model_numbers(model.as_ref())?, model))
    });
    let Some((count, model)) = model else {
        return 0;
    };
    contact_output(count, |out| push_collision_model(out, model.as_ref()))
}

/// `VehicleModel::contact_files` of the wrapper of INPUT, whose fields are those of [vehicle_model_add]: replaces INPUT
/// with the paths, separated by NUL, and returns the length in bytes: 0, with INPUT unchanged, for a wrapper that reads
/// no file and -1 for refused options.
#[no_mangle]
pub extern "C" fn vehicle_model_contact_files() -> i32 {
    let files = INPUT.with_borrow(|bytes| {
        let model = read_model(std::str::from_utf8(bytes).ok()?)?;
        model.contact_files().ok()
    });
    match files {
        Some(files) if files.is_empty() => 0,
        files => output(files.map(|f| f.join("\0"))),
    }
}

fn collision_type(code: usize) -> Option<crate::vehicle_models::wrapper::ChassisCollision> {
    use crate::vehicle_models::wrapper::ChassisCollision as C;
    [C::None, C::Primitives, C::Hulls, C::Mesh]
        .get(code)
        .copied()
}

type Files<'a> = std::collections::BTreeMap<&'a str, &'a str>;

// The text before the first U+0001 and the files after it: at most 8 paths of at most 1024 bytes, each with its text.
fn split_files(text: &str) -> Option<(&str, Files<'_>)> {
    let mut parts = text.split('\u{1}');
    let head = parts.next()?;
    let mut files = Files::new();
    while let Some(path) = parts.next() {
        let text = parts.next()?;
        if files.len() == 8
            || path.len() > 1024
            || text.len() > crate::vehicle_models::contact::MAX_FILE_TEXT
            || files.insert(path, text).is_some()
        {
            return None;
        }
    }
    Some((head, files))
}

fn read_model_files(
    text: &str,
) -> Option<(crate::vehicle_models::wrapper::VehicleModel, Files<'_>)> {
    let (head, files) = split_files(text)?;
    Some((read_fields(head)?, files))
}

// The wrapper of INPUT without its files.
fn read_model(text: &str) -> Option<crate::vehicle_models::wrapper::VehicleModel> {
    read_model_files(text).map(|m| m.0)
}

fn read_fields(text: &str) -> Option<crate::vehicle_models::wrapper::VehicleModel> {
    use crate::math::{Quat, Vec3};
    use crate::physics::contact_material::ContactMethod;
    use crate::vehicle_models::wrapper::*;
    let (name, fields) = read_options(text)?;
    let mut model = VehicleModel::new(name)?;
    let mut frame = model.options().init_position;
    let mut artcar = ArtcarOptions::default();
    for (key, numbers) in fields {
        let pick = |n: usize| pick(&numbers, n);
        let ok = match key {
            "contact" => {
                model.set_contact_method([ContactMethod::Nsc, ContactMethod::Smc][pick(2)?]);
                true
            }
            "fixed" => {
                model.set_chassis_fixed(pick(2)? == 1);
                true
            }
            "collision" => {
                model.set_chassis_collision_type(collision_type(pick(4)?)?);
                true
            }
            "brake" => {
                model.set_brake_type([BrakeType::Simple, BrakeType::Shafts][pick(2)?]);
                true
            }
            "drive" => {
                use DriveKind as D;
                let all = [
                    D::Fwd,
                    D::Rwd,
                    D::Awd,
                    D::Awd6,
                    D::Awd8,
                    D::Simple,
                    D::SimpleXwd,
                ];
                model.set_drive_type(all[pick(all.len())?]);
                true
            }
            "steering" => {
                use SteeringKind as S;
                let all = [
                    S::PitmanArm,
                    S::PitmanArmShafts,
                    S::RackPinion,
                    S::RotaryArm,
                ];
                model.set_steering_type(all[pick(all.len())?]);
                true
            }
            "engine" => {
                use EngineKind as E;
                model.set_engine_type([E::Shafts, E::SimpleMap, E::Simple][pick(3)?]);
                true
            }
            "transmission" => {
                use TransmissionKind as T;
                let all = [
                    T::AutomaticShafts,
                    T::AutomaticSimpleMap,
                    T::AutomaticSimpleCvt,
                    T::ManualShafts,
                ];
                model.set_transmission_type(all[pick(all.len())?]);
                true
            }
            "tire" => {
                use TireKind as T;
                let all = [
                    T::Rigid,
                    T::RigidMesh,
                    T::Fiala,
                    T::TMeasy,
                    T::TMsimple,
                    T::Pac89,
                    T::Pac02,
                    T::Ancf,
                    T::Ancf4Lumped,
                    T::Reissner,
                ];
                model.set_tire_type(all[pick(all.len())?]);
                true
            }
            "pressure" => numbers.len() == 1 && model.set_tire_pressure(numbers[0]),
            "tireStep" => numbers.len() == 1 && model.set_tire_step_size(numbers[0]),
            "tireCollision" => {
                use crate::terrain::DiscMethod as D;
                model.set_tire_collision_type([D::Single, D::FourPoints, D::Envelope][pick(3)?]);
                true
            }
            "speed" => numbers.len() == 1 && model.set_init_fwd_vel(numbers[0]),
            "position" => {
                let &[x, y, z] = numbers.as_slice() else {
                    return None;
                };
                frame.position = Vec3::new(x, y, z);
                true
            }
            "rotation" => {
                let &[w, x, y, z] = numbers.as_slice() else {
                    return None;
                };
                frame.rotation = Quat::new(w, x, y, z);
                true
            }
            "wheelSpeeds" => model.set_init_wheel_ang_vels(&numbers),
            "quirks" => {
                model.set_compiled_quirks(pick(2)? == 1);
                true
            }
            "drag" => {
                let &[cd, area, rho] = numbers.as_slice() else {
                    return None;
                };
                model.set_aerodynamic_drag(cd, area, rho)
            }
            "brakeLocking" => {
                model.enable_brake_locking(pick(2)? == 1);
                true
            }
            "rigidSteeringColumn" => model.set_rigid_steering_column(pick(2)? == 1),
            "tierodBodies" => model.use_tierod_bodies(pick(2)? == 1),
            "voltageRatio" | "stallTorque" | "rollingResistance" => {
                let &[x] = numbers.as_slice() else {
                    return None;
                };
                *match key {
                    "voltageRatio" => &mut artcar.voltage_ratio,
                    "stallTorque" => &mut artcar.stall_torque,
                    _ => &mut artcar.rolling_resistance,
                } = x;
                model.set_artcar_options(artcar)
            }
            "rideHeight" => model.set_ride_height(pick(3)? as i32),
            "damperMode" => model.set_damper_mode(pick(4)? as i32),
            "walkingBeam" => model.use_walking_beam_rear_suspension(pick(2)? == 1),
            "operation" => {
                use TireOperation as O;
                model.select_operation([O::Road, O::Soil, O::Sand][pick(3)?]);
                true
            }
            _ => false,
        };
        if !ok {
            return None;
        }
    }
    model.set_init_position(frame).then_some(model)
}

// The most numbers of one option (the wheel speeds of four axles).
const MAX_OPTION_NUMBERS: usize = 8;

// A `key=value` option of a wrapper INPUT with its numbers.
type Setting<'a> = (&'a str, Vec<f64>);

// The name and the `key=value` options of a NUL-separated wrapper INPUT,
// each value a comma-separated list of finite numbers; None for a repeated
// key, more than 32 options, more than eight numbers in one option or a value
// that is not such a list.
fn read_options(text: &str) -> Option<(&str, Vec<Setting<'_>>)> {
    let mut fields = text.split('\0');
    let name = fields.next()?;
    let mut list: Vec<Setting> = Vec::new();
    for field in fields {
        let (key, value) = field.split_once('=')?;
        if list.iter().any(|(k, _)| *k == key) || list.len() >= 32 {
            return None;
        }
        // No option takes more than MAX_OPTION_NUMBERS numbers: refuse a longer
        // list before it is collected.
        if value.split(',').nth(MAX_OPTION_NUMBERS).is_some() {
            return None;
        }
        let numbers = value
            .split(',')
            .map(|v| v.parse::<f64>().ok().filter(|x| x.is_finite()))
            .collect::<Option<Vec<f64>>>()?;
        list.push((key, numbers));
    }
    Some((name, list))
}

// The single whole number of an option below `n`.
fn pick(numbers: &[f64], n: usize) -> Option<usize> {
    let &[x] = numbers else {
        return None;
    };
    (x.fract() == 0. && x >= 0. && x < n as f64).then_some(x as usize)
}

/// [crate::vehicle_models::tracked_model::TrackedModel]: build the tracked
/// wrapper (`M113`, `Marder`) named in the NUL-separated INPUT with its
/// options and `Initialize` it in a system of its own. INPUT: the name, then
/// `key=value` options, each at most once: `contact` (0 NSC, 1 SMC), `fixed`
/// (0, 1), `collision` (0 none, 1 primitives, 2 hulls, 3 mesh), `hulls` (the
/// text of the Wavefront file of the chassis hulls), `brake` (0
/// simple, 1 shafts), `shoe` (0 single pin, 1 double pin, 2 band bushing, 3
/// band ANCF), `connectors` (0 one, 1 two double-pin connectors), `driveline`
/// (0 BDS, 1 simple), `engine` (0 shafts, 1 simple map, 2 simple),
/// `transmission` (0 automatic shafts, 1 automatic simple map, 2 automatic
/// simple CVT, 3 manual shafts), `trackBushings`, `suspensionBushings`,
/// `trackStiffness`, `gyration`, `track` (`CreateTrack`) and `quirks`
/// (`compiled_quirks`) (0, 1), `position` (x, y, z m), `rotation` (unit
/// quaternion), `speed` (m/s) and `drag` (cd, area m², air density kg/m³).
/// DATA receives 21 numbers: the shoe counts left and right, the chassis
/// fixed flag, the chassis velocity xyz in m/s, the driveline (0 simple, 1
/// BDS), the gyration mode, the brakes left and right (0 simple, 1 shafts),
/// the engine and the transmission (0 shafts, 1 simple map, 2 simple, -1
/// none), the track bushings and RSDA flags, the double-pin connectors per
/// shoe (0 for other shoes), the drag force along x in N and of the system the
/// contact method (0 NSC, 1 SMC), the joint solver as the code of
/// `system_joint_solver`, its largest number of iterations, gravity along z in
/// m/s² and the contact recovery speed in m/s (-1 without a limit); then 13
/// numbers per body: side (-1 chassis, 0 left, 1 right), kind (0 chassis, 1
/// sprocket, 2 idler carrier, 3 idler wheel, 4 arm, 5 road wheel, 6 roller,
/// 7 shoe, 8 and 9 the first and second double-pin connector, 10 band web
/// with index shoe·1000 + web), index, mass in kg, position xyz in m,
/// rotation e0 e1 e2 e3, and the friction and restitution of its contact
/// material (-1 for a body without contacts). Returns the number of values, or 0 with DATA
/// unchanged for an unknown name or option, a value that the setter refuses
/// or an option that the port does not build yet.
#[no_mangle]
pub extern "C" fn vehicle_model_tracked() -> usize {
    let Some((model, vis)) =
        INPUT.with_borrow(|bytes| read_tracked(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    if !vis.is_empty() {
        return 0;
    }
    let Ok(v) = model.initialize() else {
        return 0;
    };
    match tracked_numbers(&v) {
        Some(values) => {
            let n = values.len();
            super::geometry::DATA.with(|d| d.replace(values));
            n
        }
        None => 0,
    }
}

/// [crate::vehicle_models::tracked_model::TrackedModel::ancf_belt]: the belt
/// of `side` (0 left, 1 right) of the tracked wrapper of INPUT, whose options
/// are those of [vehicle_model_tracked] and `ancfElement` (0 for 4 nodes, 1 for
/// 8), `ancfElements` (along and across a web) and `ancfCurvature` (0 or 1).
/// Fills DATA with the numbers of
/// [track_ancf_belt](super::track_ancf::track_ancf_belt) and returns their
/// count, or 0 with DATA unchanged for refused options, another shoe type and
/// more than 2^20 numbers.
#[no_mangle]
pub extern "C" fn vehicle_model_tracked_belt(side: u32) -> usize {
    use super::track_ancf::{belt_fits, belt_numbers};
    use crate::driveline::track::TrackShoe;
    let numbers = INPUT.with_borrow(|bytes| {
        let (model, vis) = read_tracked(std::str::from_utf8(bytes).ok()?)?;
        let vehicle = vis.is_empty().then(|| model.vehicle_parts().ok())??;
        let track = vehicle.tracks.get(side as usize)?;
        let TrackShoe::Band(shoe) = &track.shoe else {
            return None;
        };
        // Before the belt takes memory.
        let count = track.description.shoes.count;
        if !belt_fits(shoe.ancf()?, model.ancf_contact(), count) {
            return None;
        }
        let belt = model.ancf_belt(side as usize).ok()?;
        belt_numbers(&belt, &track.description.web?, model.compiled_quirks())
    });
    numbers.map_or(0, |values| {
        let n = values.len();
        super::geometry::DATA.with(|d| d.replace(values));
        n
    })
}

/// The contact setup that `Initialize` of the tracked wrapper of INPUT makes
/// ([crate::vehicle_models::tracked_model::TrackedModel::chassis_collision_model]
/// and `contact_materials`), with the options of [vehicle_model_tracked]. DATA receives the contact method (0 NSC, 1
/// SMC), the collision model of the chassis as [vehicle_model_contact] writes one, then per material of a track the
/// side (0 left, 1 right), the kind (1 sprocket, 3 idler wheel, 5 road wheel, 6 roller, 7 shoe, 8 shoe against the
/// sprocket), the index of the part (of the contact shape for a shoe) and the material. Returns the number of
/// values, or 0 with DATA unchanged for
/// refused options.
#[no_mangle]
pub extern "C" fn vehicle_model_tracked_contact() -> usize {
    use crate::physics::contact_material::ContactMethod;
    let row = INPUT.with_borrow(|bytes| {
        let (model, vis) = read_tracked(std::str::from_utf8(bytes).ok()?)?;
        if !vis.is_empty() {
            return None;
        }
        let method = model.options().contact_method;
        let chassis = model.chassis_collision_model(method).ok()?;
        let mut out = vec![f64::from(method == ContactMethod::Smc)];
        push_collision_model(&mut out, chassis.as_ref())?;
        for side in 0..2 {
            let m = model.contact_materials(side)?;
            let mut add = |kind: f64, list: &[_]| {
                list.iter().enumerate().try_for_each(|(i, m)| {
                    let m: &crate::physics::contact_material::ContactMaterialData = m;
                    out.extend([side as f64, kind, i as f64]);
                    out.extend(material_numbers(&m.create_material(method)?));
                    Some(())
                })
            };
            add(1., &[m.sprocket])?;
            add(3., &[m.idler_wheel])?;
            add(5., &m.road_wheels)?;
            add(6., &m.rollers)?;
            add(7., &m.shoe)?;
            add(8., &[m.shoe_sprocket])?;
        }
        Some(out)
    });
    row.map_or(0, |values| {
        let n = values.len();
        super::geometry::DATA.with(|d| d.replace(values));
        n
    })
}

/// [crate::vehicle_models::tracked_model::InstalledTracked::visual_shapes]:
/// build and `Initialize` the tracked wrapper of INPUT as
/// [vehicle_model_tracked] does, give its subsystems the visualization types
/// of the options `visChassis`, `visSprocket`, `visIdler`, `visSuspension`,
/// `visIdlerWheel`, `visRoadWheel`, `visRoller` and `visTrackShoe` (0 NONE, 1
/// PRIMITIVES, 2 MESH, 3 COLLISION; NONE when not given) and replace INPUT
/// with the JSON array of the shapes: `{side, kind, index, shape}` with the
/// body codes of [vehicle_model_tracked] and the shapes of
/// [vehicle_model_get] kind 9. Returns the length in bytes, or -1 with
/// nothing changed for refused options. The shapes of the chassis are in its
/// reference frame.
#[no_mangle]
pub extern "C" fn vehicle_model_tracked_visuals() -> i32 {
    let Some((model, vis)) =
        INPUT.with_borrow(|bytes| read_tracked(std::str::from_utf8(bytes).ok()?))
    else {
        return -1;
    };
    let Ok(mut v) = model.initialize() else {
        return -1;
    };
    let i = &mut v.installed;
    for (k, t) in vis {
        match k {
            0 => i.set_chassis_visualization_type(t),
            1 => i.set_sprocket_visualization_type(t),
            2 => i.set_idler_visualization_type(t),
            3 => i.set_suspension_visualization_type(t),
            4 => i.set_idler_wheel_visualization_type(t),
            5 => i.set_road_wheel_visualization_type(t),
            6 => i.set_roller_visualization_type(t),
            _ => i.set_track_shoe_visualization_type(t),
        }
    }
    let Some(shapes) = v.installed.visual_shapes() else {
        return -1;
    };
    let codes = tracked_bodies(&v);
    let mut items = Vec::with_capacity(shapes.len());
    for (body, shape) in &shapes {
        let Some(&(side, kind, index, _)) = codes.iter().find(|c| c.3 == *body) else {
            return -1;
        };
        items.push(format!(
            "{{\"side\":{side},\"kind\":{kind},\"index\":{index},\"shape\":{}}}",
            shape_json(shape)
        ));
    }
    output(Some(format!("[{}]", items.join(","))))
}

/// [crate::driveline::track::TrackAssembly::record] of both tracks after
/// `Initialize`: INPUT holds the wrapper as in [vehicle_model_tracked], the
/// byte 1 and the JSON array of the left and right
/// [crate::vehicle_core::record::TrackNames]; it receives the JSON array of
/// the left and right [crate::vehicle_core::record::TrackRecord]. Returns the
/// length in bytes, or -1 with nothing changed for refused options, names that
/// do not cover the parts or a text above 1 MiB.
#[no_mangle]
pub extern "C" fn vehicle_model_tracked_record() -> i32 {
    use crate::{json::Value, vehicle_core::record::TrackNames};
    let answer = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes)
            .ok()
            .filter(|t| t.len() <= 1 << 20)?;
        let (options, names) = text.split_once('\u{1}')?;
        let (model, vis) = read_tracked(options)?;
        let names = Value::parse(names)?;
        let [left, right] = names.as_array()? else {
            return None;
        };
        let names = [
            TrackNames::from_value(left)?,
            TrackNames::from_value(right)?,
        ];
        if !vis.is_empty() {
            return None;
        }
        let v = model.initialize().ok()?;
        let i = &v.installed;
        let tracks = i.tracks.iter().zip(&i.vehicle.tracks).zip(&names);
        let records = tracks.map(|((t, p), n)| Some(t.record(&v.world, p, n)?.to_value()));
        Some(Value::Array(records.collect::<Option<_>>()?).to_text())
    });
    output(answer)
}

// A visualization setting of [vehicle_model_tracked_visuals]: the subsystem
// (0 chassis, 1 sprocket, 2 idler, 3 suspension, 4 idler wheel, 5 road wheel,
// 6 roller, 7 track shoe) and the type.
type VisSetting = (usize, crate::mbs_yaml::utils::VisualizationType);

pub(super) fn read_tracked(
    text: &str,
) -> Option<(
    crate::vehicle_models::tracked_model::TrackedModel,
    Vec<VisSetting>,
)> {
    use crate::driveline::track::DoublePinTopology;
    use crate::math::{Quat, Vec3};
    use crate::mbs_yaml::utils::VisualizationType as V;
    use crate::physics::contact_material::ContactMethod;
    use crate::vehicle_models::tracked_model::*;
    use crate::vehicle_models::wrapper::*;
    const SUBSYSTEMS: [&str; 8] = [
        "visChassis",
        "visSprocket",
        "visIdler",
        "visSuspension",
        "visIdlerWheel",
        "visRoadWheel",
        "visRoller",
        "visTrackShoe",
    ];
    // The Wavefront file with the hulls of the chassis is a text option.
    let (texts, options): (Vec<_>, Vec<_>) = text
        .split('\0')
        .take(64)
        .partition(|field| field.starts_with("hulls="));
    if texts.len() > 1 {
        return None;
    }
    let hulls = texts.first().and_then(|field| field.strip_prefix("hulls="));
    let options = options.join("\0");
    let (name, fields) = read_options(&options)?;
    let mut model = TrackedModel::new(name)?;
    if hulls.is_some_and(|obj| !model.set_chassis_hulls(obj)) {
        return None;
    }
    let mut frame = model.options().init_position;
    let mut vis = Vec::new();
    for (key, numbers) in fields {
        let pick = |n: usize| pick(&numbers, n);
        let flag = || pick(2).map(|x| x == 1);
        if let Some(k) = SUBSYSTEMS.iter().position(|s| *s == key) {
            vis.push((k, [V::None, V::Primitives, V::Mesh, V::Collision][pick(4)?]));
            continue;
        }
        let ok = match key {
            "contact" => {
                model.set_contact_method([ContactMethod::Nsc, ContactMethod::Smc][pick(2)?]);
                true
            }
            "fixed" => {
                model.set_chassis_fixed(flag()?);
                true
            }
            "collision" => {
                model.set_chassis_collision_type(collision_type(pick(4)?)?);
                true
            }
            "brake" => {
                model.set_brake_type([BrakeType::Simple, BrakeType::Shafts][pick(2)?]);
                true
            }
            "shoe" => {
                use TrackShoeType as T;
                model.set_track_shoe_type(
                    [T::SinglePin, T::DoublePin, T::BandBushing, T::BandAncf][pick(4)?],
                )
            }
            "connectors" => model.set_double_pin_track_shoe_type(
                [
                    DoublePinTopology::OneConnector,
                    DoublePinTopology::TwoConnectors,
                ][pick(2)?],
            ),
            "driveline" => {
                model.set_driveline_type([DrivelineTypeTv::Bds, DrivelineTypeTv::Simple][pick(2)?])
            }
            "engine" => {
                use EngineKind as E;
                model.set_engine_type([E::Shafts, E::SimpleMap, E::Simple][pick(3)?]);
                true
            }
            "transmission" => {
                use TransmissionKind as T;
                let all = [
                    T::AutomaticShafts,
                    T::AutomaticSimpleMap,
                    T::AutomaticSimpleCvt,
                    T::ManualShafts,
                ];
                model.set_transmission_type(all[pick(all.len())?]);
                true
            }
            "ancfElement" => {
                use AncfElementType as E;
                model.set_ancf_element_type([E::Ancf4, E::Ancf8][pick(2)?])
            }
            "ancfElements" => {
                let &[length, width] = numbers.as_slice() else {
                    return None;
                };
                let whole =
                    |x: f64| (x.fract() == 0. && (1. ..=1e3).contains(&x)).then_some(x as usize);
                model.set_ancf_num_elements(whole(length)?, whole(width)?)
            }
            "ancfCurvature" => model.set_ancf_curvature_constraints(flag()?),
            "trackBushings" => model.set_track_bushings(flag()?),
            "suspensionBushings" => model.set_suspension_bushings(flag()?),
            "trackStiffness" => model.set_track_stiffness(flag()?),
            "gyration" => model.set_gyration_mode(flag()?),
            "track" => {
                model.create_track(flag()?);
                true
            }
            "quirks" => {
                model.set_compiled_quirks(flag()?);
                true
            }
            "speed" => numbers.len() == 1 && model.set_init_fwd_vel(numbers[0]),
            "position" => {
                let &[x, y, z] = numbers.as_slice() else {
                    return None;
                };
                frame.position = Vec3::new(x, y, z);
                true
            }
            "rotation" => {
                let &[w, x, y, z] = numbers.as_slice() else {
                    return None;
                };
                frame.rotation = Quat::new(w, x, y, z);
                true
            }
            "drag" => {
                let &[cd, area, rho] = numbers.as_slice() else {
                    return None;
                };
                model.set_aerodynamic_drag(cd, area, rho)
            }
            _ => false,
        };
        if !ok {
            return None;
        }
    }
    model.set_init_position(frame).then_some((model, vis))
}

// The bodies of an initialized tracked wrapper in the order and with the
// codes of [vehicle_model_tracked]: side, kind, index and body ID.
fn tracked_bodies(
    v: &crate::vehicle_models::tracked_model::TrackedVehicle,
) -> Vec<(f64, f64, usize, usize)> {
    use crate::driveline::track::TrackShoe;
    let band = matches!(v.installed.vehicle.tracks[0].shoe, TrackShoe::Band(_));
    let mut out = vec![(-1., 0., 0, v.chassis_body())];
    for (s, a) in v.installed.tracks.iter().enumerate() {
        let side = s as f64;
        out.extend([(side, 1., 0, a.sprocket), (side, 2., 0, a.carrier)]);
        out.push((side, 3., 0, a.idler_wheel));
        for (kind, list) in [
            (4., &a.arms),
            (5., &a.road_wheels),
            (6., &a.rollers),
            (7., &a.shoes),
        ] {
            out.extend(list.iter().enumerate().map(|(i, &id)| (side, kind, i, id)));
        }
        for (i, list) in a.connectors.iter().enumerate() {
            for (j, &id) in list.iter().enumerate() {
                out.push(if band {
                    (side, 10., 1000 * i + j, id)
                } else {
                    (side, 8. + j as f64, i, id)
                });
            }
        }
    }
    out
}

// The values of [vehicle_model_tracked] for an initialized vehicle.
fn tracked_numbers(v: &crate::vehicle_models::tracked_model::TrackedVehicle) -> Option<Vec<f64>> {
    use crate::driveline::track::{DoublePinTopology, TrackDriveline, TrackShoe};
    let w = &v.world;
    let tracks = &v.installed.tracks;
    let parts = &v.installed.parts;
    let chassis = w.body(v.chassis_body())?;
    let (driveline, gyration) = v.driveline();
    let code = |name: Option<&str>| {
        name.map_or(-1., |n| {
            if n.ends_with("SimpleMap") {
                1.
            } else if n.ends_with("Simple") {
                2.
            } else {
                0.
            }
        })
    };
    let brake = |s: usize| {
        f64::from(v.installed.vehicle.tracks[s].brake.template_name() == "TrackBrakeShafts")
    };
    let shoes = &v.installed.vehicle.tracks[0].description.shoes;
    let connectors = match &v.installed.vehicle.tracks[0].shoe {
        TrackShoe::DoublePin(s) => match s.shoe.topology {
            DoublePinTopology::OneConnector => 1.,
            DoublePinTopology::TwoConnectors => 2.,
        },
        _ => 0.,
    };
    let mut out = vec![
        tracks[0].shoes.len() as f64,
        tracks[1].shoes.len() as f64,
        f64::from(chassis.fixed),
        chassis.velocity.x,
        chassis.velocity.y,
        chassis.velocity.z,
        f64::from(matches!(driveline, TrackDriveline::Bds(_))),
        f64::from(gyration),
        brake(0),
        brake(1),
        code(parts.engine),
        code(parts.transmission),
        f64::from(shoes.bushing.is_some()),
        f64::from(shoes.rsda.is_some()),
        connectors,
        v.drag_force().map_or(0., |f| f.x),
        f64::from(w.smc().is_some()),
        f64::from(super::joint_solver_code(w.joint_solver)),
        w.bb_contact_settings().max_iterations as f64,
        w.gravity.z,
        w.max_penetration_recovery_speed().unwrap_or(-1.),
    ];
    for (side, kind, index, id) in tracked_bodies(v) {
        let b = w.body(id)?;
        let (p, q) = (b.position, b.orientation);
        out.extend([side, kind, index as f64, b.mass(), p.x, p.y, p.z]);
        out.extend([q.w, q.x, q.y, q.z]);
        let m = b.material;
        out.extend([m.friction, m.restitution].map(|v| v.unwrap_or(-1.)));
    }
    Some(out)
}

/// Initialize the HMMWV's four FEA tires. INPUT is the wrapper and its files.
/// DATA per tire: surface, size, requested family, pressure, node/element/rim/face
/// counts, each node's position and velocity, rim node indices, triangle indices.
#[no_mangle]
pub extern "C" fn vehicle_model_deformable(surface: i32, size: f64, family: i32) -> usize {
    use crate::tire_fea::links::{ContactSettings, ContactSurface, ContactSurfaceType};
    let tires = INPUT.with_borrow(|bytes| {
        let (mut model, files) = read_model_files(std::str::from_utf8(bytes).ok()?)?;
        if surface != -1 {
            let settings = ContactSettings {
                surface: match surface {
                    0 => ContactSurfaceType::NodeCloud,
                    1 => ContactSurfaceType::TriangleMesh,
                    _ => return None,
                },
                size,
                family: family.try_into().ok()?,
            };
            model
                .set_tire_contact_surface_type(settings)
                .then_some(())?;
        }
        model
            .initialize_deformable_tires(&|file| files.get(file).map(|t| (*t).to_owned()))
            .ok()
    });
    let Some(tires) = tires else { return 0 };
    let faces = |i: usize| match &tires[i].assembly.contact {
        Some(ContactSurface::Faces(triangles, _)) => triangles.as_slice(),
        _ => &[],
    };
    let count = tires
        .iter()
        .enumerate()
        .map(|(i, t)| {
            8 + 6 * t.assembly.mesh.nodes.len() + t.assembly.rim.len() + 3 * faces(i).len()
        })
        .sum();
    contact_output(count, |out| {
        for (i, tire) in tires.iter().enumerate() {
            let a = &tire.assembly;
            let triangles = faces(i);
            let (surface, radius) = match a.contact.as_ref()? {
                ContactSurface::Nodes(r) => (0., *r),
                ContactSurface::Faces(_, r) => (1., *r),
            };
            out.extend([
                surface,
                radius,
                tire.contact.family as f64,
                a.pressure?,
                a.mesh.nodes.len() as f64,
                a.mesh.elements.len() as f64,
                a.rim.len() as f64,
                triangles.len() as f64,
            ]);
            for node in &a.mesh.nodes {
                let (p, v) = (node.position, node.velocity);
                out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
            }
            out.extend(a.rim.iter().map(|c| c.node as f64));
            out.extend(triangles.iter().flatten().map(|&n| n as f64));
        }
        Some(())
    })
}

/// HMMWV coupled ANCF4 test on a stationary box, with default driver commands.
/// DATA per step and wheel: contact count, ground force, hub position and velocity,
/// then each tire node's position and velocity.
#[no_mangle]
pub extern "C" fn vehicle_model_lumped_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
) -> usize {
    vehicle_model_lumped_surface_steps(
        circ, bead, side, tread, size, family, cx, cy, cz, lx, ly, lz, dt, steps, 0,
    )
}

/// As `vehicle_model_lumped_steps`, selecting node clouds (0) or swept triangles (1).
#[no_mangle]
pub extern "C" fn vehicle_model_lumped_surface_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
) -> usize {
    vehicle_model_ancf4_steps(
        circ, bead, side, tread, size, family, cx, cy, cz, lx, ly, lz, dt, steps, surface, true,
    )
}

/// Coupled ANCF4 steps with the selected tire. Legacy callers require the lumped class.
#[no_mangle]
pub extern "C" fn vehicle_model_ancf4_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
    lumped_only: bool,
) -> usize {
    let class = if lumped_only {
        TireClass::Lumped
    } else {
        TireClass::Ancf4
    };
    coupled_tire_steps(
        class,
        [circ, bead, side, tread],
        (size, family, surface),
        ([cx, cy, cz], [lx, ly, lz]),
        None,
        dt,
        steps,
    )
}

/// As `vehicle_model_lumped_surface_steps`, requiring the Reissner tire.
#[no_mangle]
pub extern "C" fn vehicle_model_reissner_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
) -> usize {
    coupled_tire_steps(
        TireClass::Reissner,
        [circ, bead, side, tread],
        (size, family, surface),
        ([cx, cy, cz], [lx, ly, lz]),
        None,
        dt,
        steps,
    )
}

/// A coupled run with one family excluded on the fixed box. Keep the
/// original exports for callers without a ground filter.
#[no_mangle]
pub extern "C" fn vehicle_model_filtered_tire_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
    class: u32,
    excluded: u32,
) -> usize {
    let class = match class {
        0 => TireClass::Lumped,
        1 => TireClass::Ancf4,
        2 => TireClass::Reissner,
        _ => return 0,
    };
    let Ok(family_on_box) = u8::try_from(excluded) else {
        return 0;
    };
    coupled_tire_steps(
        class,
        [circ, bead, side, tread],
        (size, family, surface),
        ([cx, cy, cz], [lx, ly, lz]),
        Some(family_on_box),
        dt,
        steps,
    )
}

/// Front and rear lumped grid sizes. Prefix the usual tire records with
/// the number of nodes per front tire and per rear tire, respectively.
#[no_mangle]
pub extern "C" fn vehicle_model_lumped_axle_steps(
    circ: usize,
    bead: usize,
    side: usize,
    tread: usize,
    rear_circ: usize,
    rear_bead: usize,
    rear_side: usize,
    rear_tread: usize,
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
    excluded: i32,
) -> usize {
    let excluded = match excluded {
        -1 => None,
        0..=14 => Some(excluded as u8),
        _ => return 0,
    };
    coupled_tire_steps(
        TireClass::LumpedAxles([rear_circ, rear_bead, rear_side, rear_tread]),
        [circ, bead, side, tread],
        (size, family, surface),
        ([cx, cy, cz], [lx, ly, lz]),
        excluded,
        dt,
        steps,
    )
}

/// Four unmodified Reduced lumped tires on a fixed ground box.
#[no_mangle]
pub extern "C" fn vehicle_model_stock_lumped_steps(
    size: f64,
    family: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    dt: f64,
    steps: usize,
    surface: u32,
    excluded: i32,
) -> usize {
    let excluded = match excluded {
        -1 => None,
        0..=14 => Some(excluded as u8),
        _ => return 0,
    };
    coupled_tire_steps(
        TireClass::StockLumped,
        [40, 1, 2, 2],
        (size, family, surface),
        ([cx, cy, cz], [lx, ly, lz]),
        excluded,
        dt,
        steps,
    )
}

enum TireClass {
    StockLumped,
    Lumped,
    LumpedAxles([usize; 4]),
    Ancf4,
    Reissner,
}

fn configure_tire_box(
    model: &mut crate::vehicle_models::wrapper::VehicleModel,
    (size, family, surface): (f64, u32, u32),
    excluded: Option<u8>,
) -> Option<()> {
    use crate::tire_fea::links::{ContactSettings, ContactSurfaceType};
    let surface = match surface {
        0 => ContactSurfaceType::NodeCloud,
        1 => ContactSurfaceType::TriangleMesh,
        _ => return None,
    };
    model
        .set_tire_contact_surface_type(ContactSettings {
            size,
            family: family.try_into().ok()?,
            surface,
        })
        .then_some(())?;
    model.set_tire_ground_exclusion(excluded).then_some(())
}

/// Initial stock SMC contacts without stepping. DATA per wheel: count and
/// force on the box in world axes. Exclusion -1 permits all families.
#[no_mangle]
pub extern "C" fn vehicle_model_initial_tire_contacts(
    size: f64,
    family: u32,
    surface: u32,
    excluded: i32,
    cx: f64,
    cy: f64,
    cz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
) -> usize {
    use crate::math::Vec3;
    let result = INPUT.with_borrow(|bytes| {
        let (mut model, files) = read_model_files(std::str::from_utf8(bytes).ok()?)?;
        let excluded = if excluded == -1 {
            None
        } else {
            Some(excluded.try_into().ok()?)
        };
        configure_tire_box(&mut model, (size, family, surface), excluded)?;
        let load = |file: &str| files.get(file).map(|t| (*t).to_owned());
        model
            .initial_tire_contacts(&load, (Vec3::new(cx, cy, cz), Vec3::new(lx, ly, lz)))
            .ok()
    });
    let Some(tires) = result else { return 0 };
    contact_output(16, |out| {
        for tire in tires {
            out.push(tire.contacts as f64);
            out.extend(tire.ground_force);
        }
        Some(())
    })
}

fn coupled_tire_steps(
    class: TireClass,
    resolution: [usize; 4],
    (size, family, surface): (f64, u32, u32),
    ([cx, cy, cz], [lx, ly, lz]): ([f64; 3], [f64; 3]),
    excluded: Option<u8>,
    dt: f64,
    steps: usize,
) -> usize {
    use crate::{math::Vec3, wheel::Side};
    if !(1..=64).contains(&steps) || !(dt.is_finite() && dt > 0.) {
        return 0;
    }
    let installed = INPUT.with_borrow(|bytes| {
        let (mut model, files) = read_model_files(std::str::from_utf8(bytes).ok()?)?;
        configure_tire_box(&mut model, (size, family, surface), excluded)?;
        let load = |file: &str| files.get(file).map(|t| (*t).to_owned());
        let ground = (Vec3::new(cx, cy, cz), Vec3::new(lx, ly, lz));
        match class {
            TireClass::StockLumped => model.initialize_stock_lumped_tires(&load, ground),
            TireClass::Lumped => model.initialize_lumped_tires(&load, resolution, ground),
            TireClass::LumpedAxles(rear) => {
                model.initialize_lumped_tires_by_axle(&load, [resolution, rear], ground)
            }
            TireClass::Ancf4 => model.initialize_ancf4_tires(&load, resolution, ground),
            TireClass::Reissner => model.initialize_reissner_tires(&load, resolution, ground),
        }
        .ok()
    });
    let Some((mut m, tires)) = installed else {
        return 0;
    };
    let split = matches!(class, TireClass::LumpedAxles(_));
    let stride = tires.iter().map(|t| 10 + 6 * t.ground_node).sum::<usize>();
    contact_output(steps * stride + if split { 2 } else { 0 }, |out| {
        if split {
            out.extend([tires[0].ground_node as f64, tires[2].ground_node as f64]);
        }
        for _ in 0..steps {
            m.synchronize(&Default::default())?;
            m.advance(dt)?;
            for (i, t) in tires.iter().enumerate() {
                let mesh = m.world.mesh(t.mesh)?;
                let hub = m.vehicle.spindle(
                    &m.world,
                    i / 2,
                    if i % 2 == 0 { Side::Left } else { Side::Right },
                )?;
                out.push(mesh.contacts().len() as f64);
                out.extend(mesh.contact_force(t.ground_node)?.0);
                for v in [hub.frame.position, hub.velocity] {
                    out.extend([v.x, v.y, v.z]);
                }
                for n in 0..t.ground_node {
                    let (p, v) = mesh.node(n)?;
                    out.extend_from_slice(&p[..3]);
                    out.extend_from_slice(&v[..3]);
                }
            }
        }
        Some(())
    })
}
