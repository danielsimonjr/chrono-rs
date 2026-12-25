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

/// [crate::vehicle_models::characteristic_plot]: INPUT holds the tire class, the
/// folder and the part name, separated by NUL. Replaces INPUT with the path of
/// the plot file, NUL and its text and returns the length in bytes, or -1,
/// with INPUT unchanged, for a class without plots or an input that is refused.
#[no_mangle]
pub extern "C" fn vehicle_model_plot(compiled_quirks: bool) -> i32 {
    let plot = INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let (class, folder, name) = (fields.next()?, fields.next()?, fields.next()?);
        if fields.next().is_some() {
            return None;
        }
        crate::vehicle_models::characteristic_plot(class, folder, name, compiled_quirks)
    });
    output(plot.map(|(file, text)| format!("{file}\0{text}")))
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
/// lumped, 9 Reissner), `pressure` (Pa), `tireStep` (s), `tireCollision` (0
/// single point, 1 four points, 2 envelope), `position` (x, y,
/// z m), `rotation` (unit quaternion), `speed` (m/s), `wheelSpeeds` (rad/s,
/// two per axle), `drag` (cd, area m², air density kg/m³), `brakeLocking` (0
/// or 1) and `quirks` (0 or 1: [VehicleModel::set_compiled_quirks]). Lists are
/// comma-separated. DATA receives the values of `wheeled_sync_add`. Returns
/// their number, or 0 with the system unchanged for an unknown name or option,
/// a `contact` that is not the contact law of the shared world, a value that
/// the setter refuses, an option that the port does not build yet or while the
/// bodies of an installed vehicle are in the world.
///
/// [VehicleModel::set_compiled_quirks]: crate::vehicle_models::wrapper::VehicleModel::set_compiled_quirks
#[no_mangle]
pub extern "C" fn vehicle_model_add() -> usize {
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
        model.initialize_in(world, train, links).ok()
    })
}

/// [VehicleModel::visual_shapes] of the vehicle that [vehicle_model_add]
/// built with the same INPUT, for a visualization type (0 none, 1 primitives,
/// 2 mesh, 3 collision) of the chassis, suspensions, steering mechanisms,
/// wheels and tires. Replaces INPUT with JSON and returns its length in bytes:
/// `{"bodies":[...],"links":[...]}`. A shape of a body has `part` (0 chassis,
/// 1 suspension, 2 steering, 3 wheel, 4 tire), `body`, `type` ("sphere",
/// "box", "cylinder" or "mesh"), `position` and `rotation` in the body, and
/// `radius`, `height`, `size` or `file`; a link has `part`, `type` ("tsda" or
/// "distance"), `id` and `coil` (radius, resolution and turns, or null for a
/// segment). -1, with INPUT unchanged, for a code above 3, without that
/// vehicle and for data that the descriptions do not hold.
///
/// [VehicleModel::visual_shapes]: crate::vehicle_models::wrapper::VehicleModel::visual_shapes
#[no_mangle]
pub extern "C" fn vehicle_model_visuals(
    chassis: u32,
    suspension: u32,
    steering: u32,
    wheel: u32,
    tire: u32,
) -> i32 {
    let types = (|| {
        Some(crate::vehicle_models::wrapper::VehicleVisualization {
            chassis: visualization_type(chassis)?,
            suspension: visualization_type(suspension)?,
            steering: visualization_type(steering)?,
            wheel: visualization_type(wheel)?,
            tire: visualization_type(tire)?,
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
fn shapes_json(shapes: &crate::vehicle_models::wrapper::VehicleShapes) -> String {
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
            _ => format!("\"type\":\"mesh\",\"file\":{}", quoted(i.name.as_deref())),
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

fn read_model(text: &str) -> Option<crate::vehicle_models::wrapper::VehicleModel> {
    use crate::math::{Quat, Vec3};
    use crate::physics::contact_material::ContactMethod;
    use crate::vehicle_models::wrapper::*;
    let (name, fields) = read_options(text)?;
    let mut model = VehicleModel::new(name)?;
    let mut frame = model.options().init_position;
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
                use ChassisCollision as C;
                model.set_chassis_collision_type(
                    [C::None, C::Primitives, C::Hulls, C::Mesh][pick(4)?],
                );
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
/// (0, 1), `collision` (0 none, 1 primitives, 2 hulls, 3 mesh), `brake` (0
/// simple, 1 shafts), `shoe` (0 single pin, 1 double pin, 2 band bushing, 3
/// band ANCF), `connectors` (0 one, 1 two double-pin connectors), `driveline`
/// (0 BDS, 1 simple), `engine` (0 shafts, 1 simple map, 2 simple),
/// `transmission` (0 automatic shafts, 1 automatic simple map, 2 automatic
/// simple CVT, 3 manual shafts), `trackBushings`, `suspensionBushings`,
/// `trackStiffness`, `gyration`, `track` (`CreateTrack`) and `quirks`
/// (`compiled_quirks`) (0, 1), `position` (x, y, z m), `rotation` (unit
/// quaternion), `speed` (m/s) and `drag` (cd, area m², air density kg/m³).
/// DATA receives 16 numbers: the shoe counts left and right, the chassis
/// fixed flag, the chassis velocity xyz in m/s, the driveline (0 simple, 1
/// BDS), the gyration mode, the brakes left and right (0 simple, 1 shafts),
/// the engine and the transmission (0 shafts, 1 simple map, 2 simple, -1
/// none), the track bushings and RSDA flags, the double-pin connectors per
/// shoe (0 for other shoes) and the drag force along x in N; then 11
/// numbers per body: side (-1 chassis, 0 left, 1 right), kind (0 chassis, 1
/// sprocket, 2 idler carrier, 3 idler wheel, 4 arm, 5 road wheel, 6 roller,
/// 7 shoe, 8 and 9 the first and second double-pin connector, 10 band web
/// with index shoe·1000 + web), index, mass in kg, position xyz in m and
/// rotation e0 e1 e2 e3. Returns the number of values, or 0 with DATA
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

/// [crate::vehicle_models::tracked_model::InstalledTracked::visual_shapes]:
/// build and `Initialize` the tracked wrapper of INPUT as
/// [vehicle_model_tracked] does, give its subsystems the visualization types
/// of the options `visChassis`, `visSprocket`, `visIdler`, `visSuspension`,
/// `visIdlerWheel`, `visRoadWheel`, `visRoller` and `visTrackShoe` (0 NONE, 1
/// PRIMITIVES, 2 MESH, 3 COLLISION; NONE when not given) and replace INPUT
/// with the JSON array of the shapes: `{side, kind, index, shape}` with the
/// body codes of [vehicle_model_tracked] and the shapes of
/// [vehicle_model_get] kind 9. Returns the length in bytes, or -1 with
/// nothing changed for refused options or a type that the setter refuses
/// (the chassis and single-pin or double-pin shoes take only NONE).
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
        let ok = match k {
            0 => i.set_chassis_visualization_type(t),
            7 => i.set_track_shoe_visualization_type(t),
            _ => {
                match k {
                    1 => i.set_sprocket_visualization_type(t),
                    2 => i.set_idler_visualization_type(t),
                    3 => i.set_suspension_visualization_type(t),
                    4 => i.set_idler_wheel_visualization_type(t),
                    5 => i.set_road_wheel_visualization_type(t),
                    _ => i.set_roller_visualization_type(t),
                }
                true
            }
        };
        if !ok {
            return -1;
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

// A visualization setting of [vehicle_model_tracked_visuals]: the subsystem
// (0 chassis, 1 sprocket, 2 idler, 3 suspension, 4 idler wheel, 5 road wheel,
// 6 roller, 7 track shoe) and the type.
type VisSetting = (usize, crate::mbs_yaml::utils::VisualizationType);

fn read_tracked(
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
    let (name, fields) = read_options(text)?;
    let mut model = TrackedModel::new(name)?;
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
                use ChassisCollision as C;
                model.set_chassis_collision_type(
                    [C::None, C::Primitives, C::Hulls, C::Mesh][pick(4)?],
                );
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
    ];
    for (side, kind, index, id) in tracked_bodies(v) {
        let b = w.body(id)?;
        let (p, q) = (b.position, b.orientation);
        out.extend([side, kind, index as f64, b.mass(), p.x, p.y, p.z]);
        out.extend([q.w, q.x, q.y, q.z]);
    }
    Some(out)
}
