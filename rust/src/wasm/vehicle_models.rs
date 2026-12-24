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
/// [crate::vehicle_models::compiled_json] with `compiled_quirks`. Replaces INPUT with the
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
        _ => None,
    })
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
/// lumped, 9 Reissner), `pressure` (Pa), `tireStep` (s), `position` (x, y,
/// z m), `rotation` (unit quaternion), `speed` (m/s), `wheelSpeeds` (four
/// rad/s), `drag` (cd, area m², air density kg/m³) and `brakeLocking` (0,
/// 1); lists are comma-separated. DATA receives the values of
/// `wheeled_sync_add`. Returns their number, or 0 with the system unchanged
/// for an unknown name or option, a value that the setter refuses, an option
/// that the port does not build yet or while the bodies of an installed
/// vehicle are in the world.
#[no_mangle]
pub extern "C" fn vehicle_model_add() -> usize {
    let Some(model) = INPUT.with_borrow(|bytes| read_model(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    super::wheeled_sync::install(|world, train, links| {
        model.initialize_in(world, train, links).ok()
    })
}

fn read_model(text: &str) -> Option<crate::vehicle_models::wrapper::VehicleModel> {
    use crate::math::{Quat, Vec3};
    use crate::physics::contact_material::ContactMethod;
    use crate::vehicle_models::wrapper::*;
    let mut fields = text.split('\0');
    let mut model = VehicleModel::new(fields.next()?)?;
    let mut seen = Vec::new();
    let mut frame = model.options().init_position;
    for field in fields {
        let (key, value) = field.split_once('=')?;
        if seen.contains(&key) || seen.len() >= 32 {
            return None;
        }
        seen.push(key);
        let numbers = value
            .split(',')
            .map(|v| v.parse::<f64>().ok().filter(|x| x.is_finite()))
            .collect::<Option<Vec<f64>>>()?;
        let pick = |n: usize| -> Option<usize> {
            let &[x] = numbers.as_slice() else {
                return None;
            };
            (x.fract() == 0. && x >= 0. && x < n as f64).then_some(x as usize)
        };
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
            "wheelSpeeds" => {
                let &[a, b, c, d] = numbers.as_slice() else {
                    return None;
                };
                model.set_init_wheel_ang_vel([a, b, c, d])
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
