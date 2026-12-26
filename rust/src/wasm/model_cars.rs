//! `FEDA_Vehicle` and `Generic_Vehicle` ([crate::vehicle_models::cars]) in the coupled scene.
use super::{
    coupled::COUPLINGS, geometry::DATA, geometry::INPUT, shafts::TRAIN, world_source, WORLD,
};
use crate::{
    axle::NamedViolation,
    json::Value,
    math::{Frame, Quat, Vec3},
    vehicle_models::{
        self,
        cars::{fit_tires, Car, CarLog, CarSpec, LogSection},
        feda::FedaVehicle,
        generic::{self, GenericVehicle, SuspensionKind},
        wrapper::{DriveKind, EngineKind, SteeringKind, TireKind, TransmissionKind},
        BrakeType,
    },
};
use std::cell::RefCell;

/// Largest number of vehicles that [model_car_add] keeps for one world.
pub const MAX_CARS: usize = 64;

/// Largest Wavefront text in bytes that [model_car_fit_tires] reads; the mesh of the class has 32082 bytes.
pub const MAX_MESH_BYTES: usize = 1 << 20;

thread_local! {
    // The vehicles of model_car_add with the number of their world (super::world_source). An add in another world drops
    // those of the earlier worlds.
    static CARS: RefCell<Vec<(u64, Car)>> = const { RefCell::new(Vec::new()) };
}

const SUSPENSIONS: [SuspensionKind; 8] = [
    SuspensionKind::DoubleWishbone,
    SuspensionKind::DoubleWishboneReduced,
    SuspensionKind::SolidAxle,
    SuspensionKind::MultiLink,
    SuspensionKind::HendricksonPrimaxx,
    SuspensionKind::MacPhersonStrut,
    SuspensionKind::RigidSuspension,
    SuspensionKind::RigidPinned,
];
const STEERINGS: [SteeringKind; 4] = [
    SteeringKind::PitmanArm,
    SteeringKind::PitmanArmShafts,
    SteeringKind::RackPinion,
    SteeringKind::RotaryArm,
];
const DRIVES: [DriveKind; 7] = [
    DriveKind::Fwd,
    DriveKind::Rwd,
    DriveKind::Awd,
    DriveKind::Awd6,
    DriveKind::Awd8,
    DriveKind::Simple,
    DriveKind::SimpleXwd,
];
const TIRES: [TireKind; 10] = [
    TireKind::Rigid,
    TireKind::RigidMesh,
    TireKind::Fiala,
    TireKind::TMeasy,
    TireKind::TMsimple,
    TireKind::Pac89,
    TireKind::Pac02,
    TireKind::Ancf,
    TireKind::Ancf4Lumped,
    TireKind::Reissner,
];
const ENGINES: [EngineKind; 3] = [
    EngineKind::Shafts,
    EngineKind::SimpleMap,
    EngineKind::Simple,
];
const TRANSMISSIONS: [TransmissionKind; 4] = [
    TransmissionKind::AutomaticShafts,
    TransmissionKind::AutomaticSimpleMap,
    TransmissionKind::AutomaticSimpleCvt,
    TransmissionKind::ManualShafts,
];

fn pick<T: Copy>(list: &[T], code: i32) -> Option<T> {
    list.get(usize::try_from(code).ok()?).copied()
}

const FLAGS: [bool; 2] = [false, true];

fn feda(o: [i32; 8]) -> Option<FedaVehicle> {
    let [brake, ride_height, set, height, damper_mode, fixed, quirks, 0] = o else {
        return None;
    };
    let brake = pick(&[BrakeType::Shafts, BrakeType::Simple], brake)?;
    let mut v = FedaVehicle::new(brake, ride_height, damper_mode);
    v.fixed = pick(&FLAGS, fixed)?;
    v.compiled_quirks = pick(&FLAGS, quirks)?;
    if pick(&FLAGS, set)? {
        v.set_ride_height(height);
    }
    Some(v)
}

// The vehicle of the codes that model_car_add documents.
fn spec(model: u32, o: [i32; 8]) -> Option<CarSpec> {
    match model {
        0 => feda(o)?.spec(),
        1 => {
            let mut v = GenericVehicle::new(
                pick(&SUSPENSIONS, o[0])?,
                pick(&SUSPENSIONS, o[1])?,
                pick(&STEERINGS, o[2])?,
                pick(&DRIVES, o[3])?,
                pick(&[BrakeType::Shafts, BrakeType::Simple], o[4])?,
            );
            v.tierod_bodies = pick(&FLAGS, o[5])?;
            v.antiroll_bar = pick(&FLAGS, o[6])?;
            (v.fixed, v.compiled_quirks) = pick(
                &[(false, false), (true, false), (false, true), (true, true)],
                o[7],
            )?;
            v.spec()
        }
        _ => None,
    }
}

// Replace INPUT with the text and return its length in bytes, or -1.
fn output(text: Option<String>) -> i32 {
    let Some(text) = text.filter(|t| !t.is_empty()) else {
        return -1;
    };
    let Ok(n) = i32::try_from(text.len()) else {
        return -1;
    };
    INPUT.with(|input| input.replace(text.into_bytes()));
    n
}

/// The description of a vehicle class for its constructor arguments (the codes of [model_car_add]): replaces INPUT with
/// the WheeledVehicle description, then the name and the text of each part file, separated by NUL. Returns the length in
/// bytes, or -1 for arguments that the class cannot build.
#[no_mangle]
pub extern "C" fn model_car_files(
    model: u32,
    o0: i32,
    o1: i32,
    o2: i32,
    o3: i32,
    o4: i32,
    o5: i32,
    o6: i32,
    o7: i32,
) -> i32 {
    output(spec(model, [o0, o1, o2, o3, o4, o5, o6, o7]).map(|s| {
        let mut text = s.manifest().to_owned();
        for (name, part) in s.files() {
            for field in [name, part] {
                text.push('\0');
                text.push_str(field);
            }
        }
        text
    }))
}

/// Install a vehicle class with [CarSpec::install]. `model` 0 is `FEDA_Vehicle`: `o0` the brake (0 shafts, 1 simple),
/// `o1` the ride height, `o2` whether `SetRideHeight(o3)` follows, `o4` the damper mode, `o5` a fixed chassis and `o6`
/// `compiled_quirks`; `o7` is 0. `model` 1 is `Generic_Vehicle`: `o0` and `o1` the front and rear suspension (0 double wishbone, 1
/// reduced double wishbone, 2 solid axle, 3 multi-link, 4 Hendrickson PRIMAXX, 5 MacPherson strut, 6 rigid suspension, 7
/// rigid pinned axle), `o2` the steering (0 Pitman arm, 2 rack and pinion), `o3` the driveline (0 front, 1 rear, 2 all
/// wheels, 5 simple), `o4` the brake, `o5` tierod bodies, `o6` the anti-roll bar and `o7` 1 for a fixed chassis plus 2 for
/// `compiled_quirks`. Then the
/// position (m) and unit quaternion of the reference frame, the forward speed (m/s) and the wheel speeds (rad/s) from
/// front left to rear right. DATA: the body count, the index of the vehicle for the other functions here, the chassis
/// body, the steering link and its actuator, four spindles, four wheels, the number of axles, the wheelbase (m), the
/// minimum turning radius (m), the maximum steering angle (rad), then the driven axles. Returns the DATA length, or 0
/// with the scene unchanged for arguments the class cannot build, invalid values or a world with [MAX_CARS] vehicles.
#[no_mangle]
pub extern "C" fn model_car_add(
    model: u32,
    o0: i32,
    o1: i32,
    o2: i32,
    o3: i32,
    o4: i32,
    o5: i32,
    o6: i32,
    o7: i32,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
) -> usize {
    let source = world_source();
    let full = CARS.with_borrow_mut(|cars| {
        cars.retain(|(s, _)| *s == source);
        cars.len() >= MAX_CARS
    });
    let Some(spec) = spec(model, [o0, o1, o2, o3, o4, o5, o6, o7]).filter(|_| !full) else {
        return 0;
    };
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let installed = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|links| {
                let spin = [fl, fr, rl, rr];
                let car = spec.install((&mut *world, train, links), frame, speed, spin)?;
                Some((car, world.bodies().len()))
            })
        })
    });
    let Some((car, count)) = installed else {
        return 0;
    };
    let index = CARS.with_borrow(Vec::len);
    let n = DATA.with_borrow_mut(|data| {
        data.clear();
        let ids = [
            count,
            index,
            car.chassis.body,
            car.steering.link(),
            car.steering.actuator(),
        ];
        let spindles = car.axles.iter().flat_map(|a| a.spindles());
        data.extend(
            ids.into_iter()
                .chain(spindles)
                .chain(car.wheels)
                .map(|i| i as f64),
        );
        data.extend([
            spec.axle_count() as f64,
            car.wheelbase,
            car.turning_radius,
            car.steering_angle,
        ]);
        data.extend(car.driven.iter().map(|&i| i as f64));
        data.len()
    });
    CARS.with_borrow_mut(|cars| cars.push((source, car)));
    n
}

// Call `f` with the vehicle `index` while its world is the present one.
fn with_car<T>(index: usize, f: impl FnOnce(&Car) -> Option<T>) -> Option<T> {
    CARS.with_borrow(|cars| {
        let (source, car) = cars.get(index)?;
        if *source != world_source() {
            return None;
        }
        f(car)
    })
}

/// [Car::spring_query] and [Car::shock_query] of side `side` (0 left, 1 right) of `axle`: DATA holds the spring length
/// (m), deformation (m) and force (N), then the shock length (m), velocity (m/s) and force (N). Returns 6, or 0 for a
/// vehicle, axle or side out of range, an axle without them or a vehicle of an earlier world.
#[no_mangle]
pub extern "C" fn model_car_suspension(car: usize, axle: usize, side: usize) -> usize {
    let values = with_car(car, |car| {
        WORLD.with_borrow(|world| {
            let spring = car.spring_query(world, axle, side)?;
            let shock = car.shock_query(world, axle, side)?;
            Some([
                spring.length,
                spring.deformation,
                spring.force,
                shock.length,
                shock.velocity,
                shock.force,
            ])
        })
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn log_json(log: &CarLog) -> String {
    let index = |i: usize| Value::Int(i as i64);
    let forces = log.forces.iter().map(|(axle, side, f)| {
        Value::object(vec![
            ("axle", index(*axle)),
            ("side", index(*side)),
            ("name", Value::Str(f.name.clone())),
            ("length", Value::Float(f.length)),
            ("velocity", Value::Float(f.velocity)),
            ("force", Value::Float(f.force)),
        ])
    });
    let row = |section: &LogSection, v: &NamedViolation| {
        let (axle, side) = match *section {
            LogSection::Suspension { axle, side } => (index(axle), index(side)),
            LogSection::Steering => (Value::Null, Value::Null),
        };
        Value::object(vec![
            ("axle", axle),
            ("side", side),
            ("name", Value::Str(v.name.to_string())),
            ("joint", index(v.joint)),
            ("position", Value::Float(v.violation.position)),
            ("rotation", Value::Float(v.violation.rotation)),
        ])
    };
    let constraints = log.constraints.iter().map(|(s, v)| row(s, v));
    let mut text = String::new();
    Value::object(vec![
        ("forces", Value::Array(forces.collect())),
        ("constraints", Value::Array(constraints.collect())),
    ])
    .write(&mut text);
    text
}

/// [Car::debug_log] at the present state: replaces INPUT with a JSON object of two arrays, `forces` (`axle`, `side`,
/// `name`, `length` in m, `velocity` in m/s, `force` in N) and `constraints` (`axle` and `side`, null for the steering,
/// `name`, `joint`, `position` in m, `rotation`). Returns its length in bytes, or -1 for a vehicle that is not in the
/// present world.
#[no_mangle]
pub extern "C" fn model_car_log(car: usize) -> i32 {
    output(with_car(car, |car| {
        WORLD.with_borrow(|world| car.debug_log(world).as_ref().map(log_json))
    }))
}

/// `Generic_Vehicle::CreateAndInitializeTires` on the vehicle `car` of [model_car_add], also for `FEDA_Vehicle`: fit
/// the tires of type `tire` (0 rigid, 1 rigid with a mesh, 2 Fiala, 3 TMeasy, 4 TMsimple, 5 Pac89, 6 Pac02, 7 to 9 the
/// finite element types, which take Pac02) with [fit_tires]. For type 1 INPUT holds the text of
/// `data/vehicle/generic/tire/generic_tire_coarse.obj`. False, with the scene unchanged, for a type or vehicle out of
/// range, an unusable mesh, a mesh text above [MAX_MESH_BYTES] or wheels that have tires.
#[no_mangle]
pub extern "C" fn model_car_fit_tires(car: usize, tire: i32) -> bool {
    with_car(car, |car| {
        let text = generic::tire_json(pick(&TIRES, tire)?)?;
        let mesh = |_: &str| {
            INPUT.with_borrow(|bytes| {
                (bytes.len() <= MAX_MESH_BYTES)
                    .then(|| std::str::from_utf8(bytes).ok().map(str::to_owned))?
            })
        };
        WORLD.with_borrow_mut(|world| fit_tires(world, &car.wheels, &text, mesh))
    })
    .is_some()
}

/// The part classes that `Generic_Vehicle` chooses by type: `kind` 0 the tire class of type `a` ([generic::tire_class]),
/// 1 the engine class of type `a` (0 shafts, 1 maps, 2 simple) and the transmission class of type `b` (0 automatic
/// shafts, 1 automatic maps, 2 continuously variable, 3 manual shafts), separated by NUL ([generic::powertrain_classes]);
/// 2 the description of the tire of type `a` ([generic::tire_json]). Replaces INPUT and returns its length in bytes, or
/// -1.
#[no_mangle]
pub extern "C" fn model_car_part(kind: u32, a: i32, b: i32) -> i32 {
    output((|| match kind {
        0 => Some(generic::tire_class(pick(&TIRES, a)?).to_owned()),
        1 => {
            let classes = generic::powertrain_classes(pick(&ENGINES, a)?, pick(&TRANSMISSIONS, b)?);
            Some(classes.join("\0"))
        }
        2 => generic::tire_json(pick(&TIRES, a)?),
        _ => None,
    })())
}

/// [FedaVehicle::hardpoint_locations] of a `FEDA_Vehicle` with the damper mode `damper_mode`: replaces INPUT with a JSON
/// array of the front and the rear suspension, each an array of `[name, x, y, z]` in m. Returns its length in bytes, or
/// -1 for a mode that the port does not build.
#[no_mangle]
pub extern "C" fn model_car_feda_hardpoints(damper_mode: i32) -> i32 {
    let vehicle = FedaVehicle::new(vehicle_models::BrakeType::Simple, 1, damper_mode);
    output(vehicle.hardpoint_locations().map(|axles| {
        let point = |(name, p): (&str, Vec3)| {
            let mut row = vec![Value::Str(name.to_owned())];
            row.extend([p.x, p.y, p.z].map(Value::Float));
            Value::Array(row)
        };
        let axles = axles.map(|points| Value::Array(points.into_iter().map(point).collect()));
        let mut text = String::new();
        Value::Array(axles.to_vec()).write(&mut text);
        text
    }))
}
