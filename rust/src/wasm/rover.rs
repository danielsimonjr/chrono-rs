//! `Curiosity` and `Viper` exports. The input array holds the collision
//! meshes separated by NUL bytes in the order of `robot::curiosity::Meshes`
//! or `robot::viper::Meshes`, at most 4 MiB in all. A drive mode code is 0
//! for direct control, 1 for the speed driver and 2 for DC motor control.
//! Part rows have 17 values and link rows 13: kind, body 1, body 2, frame
//! position and rotation, and the second spring point. An update returns the value and two derivatives
//! of each drive motor function (speed motors only), the four steering
//! angles, the four lift angles and the shaft loads. A Viper steps with
//! `Update` in the loop (`rover_step`); its part rows have 18 values and its
//! wheel rows 20.
use super::geometry::{DATA, INPUT};
use crate::{
    math::{Quat, Vec3},
    robot::{
        curiosity::{self, Chassis, Curiosity},
        part::PartState,
        rover::{DriveMode, Link, RoverControl},
        viper::{self, Part, Viper},
    },
};
use std::cell::RefCell;

enum Rover {
    Curiosity(Curiosity),
    Viper(Viper),
}

impl Rover {
    fn parts(&self) -> &[PartState] {
        match self {
            Rover::Curiosity(r) => r.parts(),
            Rover::Viper(r) => r.parts(),
        }
    }

    fn links(&self) -> &[Link] {
        match self {
            Rover::Curiosity(r) => r.links(),
            Rover::Viper(r) => r.links(),
        }
    }

    fn control_mut(&mut self) -> &mut RoverControl {
        match self {
            Rover::Curiosity(r) => r.control_mut(),
            Rover::Viper(r) => r.control_mut(),
        }
    }
}

thread_local! {
    static ROVER: RefCell<Option<(Rover, Vec<f64>)>> = const { RefCell::new(None) };
}

fn mode(code: u32, wheels: usize, ramp: f64, speed: f64) -> Option<DriveMode> {
    match code {
        0 => Some(DriveMode::Direct),
        1 => Some(DriveMode::Speed { ramp, speed }),
        2 => Some(RoverControl::dc_motor_defaults(wheels)),
        _ => None,
    }
}

/// Largest mesh input of one rover in bytes. The real meshes take 1.6 MiB.
/// Faces on few vertices, the densest text, need about 16 bytes of memory per
/// input byte: 3.5 MiB of them take 64 MiB in one call.
const MAX_INPUT: usize = 4 << 20;

/// Runs `build` on the NUL-separated mesh texts of the input array, borrowed
/// in place. Returns `None` for input above [`MAX_INPUT`] or that is not UTF-8.
fn with_meshes<T>(build: impl FnOnce(&[&str]) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_INPUT {
            return None;
        }
        let texts: Vec<&str> = std::str::from_utf8(bytes).ok()?.split('\0').collect();
        build(&texts)
    })
}

fn store(rover: Rover, wheels: usize) -> bool {
    ROVER.with(|state| state.replace(Some((rover, vec![0.; wheels]))));
    true
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn curiosity_init(
    scarecrow: bool,
    drive: u32,
    ramp: f64,
    speed: f64,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    let chassis = if scarecrow {
        Chassis::Scarecrow
    } else {
        Chassis::FullRover
    };
    with_meshes(|texts| {
        let [rocker_left, rocker_right, bogie_left, bogie_right, balancer, bar_left, bar_right] =
            *texts
        else {
            return None;
        };
        let meshes = curiosity::Meshes {
            rocker_left,
            rocker_right,
            bogie_left,
            bogie_right,
            balancer,
            bar_left,
            bar_right,
        };
        let mode = mode(drive, 6, ramp, speed)?;
        Curiosity::new(
            &meshes,
            chassis,
            Vec3::new(x, y, z),
            Quat::new(w, i, j, k),
            mode,
        )
        .ok()
    })
    .is_some_and(|rover| store(Rover::Curiosity(rover), 6))
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn viper_init(
    drive: u32,
    ramp: f64,
    speed: f64,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    with_meshes(|texts| {
        let [chassis, wheel, upper_left, upper_right, lower_left, lower_right, upright_left, upright_right] =
            *texts
        else {
            return None;
        };
        let meshes = viper::Meshes {
            chassis,
            wheel,
            upper_left,
            upper_right,
            lower_left,
            lower_right,
            upright_left,
            upright_right,
        };
        let mode = mode(drive, 4, ramp, speed)?;
        Viper::new(&meshes, Vec3::new(x, y, z), Quat::new(w, i, j, k), mode).ok()
    })
    .is_some_and(|rover| store(Rover::Viper(rover), 4))
}

#[no_mangle]
pub extern "C" fn rover_parts() -> usize {
    ROVER.with_borrow(|state| {
        let Some((rover, _)) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for part in rover.parts() {
                let (p, q, c) = (part.reference.position, part.reference.rotation, part.com);
                out.extend([part.mass, p.x, p.y, p.z, q.w, q.x, q.y, q.z, c.x, c.y, c.z]);
                out.extend(part.inertia);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn rover_links() -> usize {
    ROVER.with_borrow(|state| {
        let Some((rover, _)) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for link in rover.links() {
                let (p, q, e) = (link.frame.position, link.frame.rotation, link.end);
                out.extend([
                    link.kind as usize as f64,
                    link.first as f64,
                    link.second as f64,
                ]);
                out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z, e.x, e.y, e.z]);
            }
            out.len()
        })
    })
}

/// Steering of one steered wheel (Curiosity: 0 to 5 by `CuriosityWheelID`;
/// Viper: 0 to 3), or of all of them for `wheel` = -1.
#[no_mangle]
pub extern "C" fn rover_steering(angle: f64, wheel: i32) -> bool {
    ROVER.with_borrow_mut(|state| {
        let Some((rover, _)) = state.as_mut() else {
            return false;
        };
        if wheel == -1 {
            return rover.control_mut().set_steering(angle);
        }
        match rover {
            Rover::Curiosity(r) => {
                let ids = [
                    curiosity::Wheel::LeftFront,
                    curiosity::Wheel::RightFront,
                    curiosity::Wheel::LeftMiddle,
                    curiosity::Wheel::RightMiddle,
                    curiosity::Wheel::LeftBack,
                    curiosity::Wheel::RightBack,
                ];
                usize::try_from(wheel)
                    .ok()
                    .and_then(|w| ids.get(w))
                    .is_some_and(|&id| r.set_steering(angle, id))
            }
            Rover::Viper(r) => {
                let ids = [
                    viper::Wheel::LeftFront,
                    viper::Wheel::RightFront,
                    viper::Wheel::LeftBack,
                    viper::Wheel::RightBack,
                ];
                usize::try_from(wheel)
                    .ok()
                    .and_then(|w| ids.get(w))
                    .is_some_and(|&id| r.set_steering(angle, id))
            }
        }
    })
}

/// Viper lift angle of all four lift motors.
#[no_mangle]
pub extern "C" fn rover_lifting(angle: f64) -> bool {
    ROVER.with_borrow_mut(|state| match state.as_mut() {
        Some((Rover::Viper(r), _)) => r.set_lifting(angle),
        _ => false,
    })
}

/// Drive speed of one wheel under direct control.
#[no_mangle]
pub extern "C" fn rover_drive_speed(speed: f64, wheel: usize) -> bool {
    ROVER.with_borrow_mut(|state| {
        let Some((rover, _)) = state.as_mut() else {
            return false;
        };
        let control = rover.control_mut();
        if *control.mode() != DriveMode::Direct {
            return false;
        }
        let mut speeds = control.drive_speeds().to_vec();
        let Some(slot) = speeds.get_mut(wheel) else {
            return false;
        };
        *slot = speed;
        control.set_drive_speeds(&speeds)
    })
}

/// `SetMotorStallTorque` (`which` = 0) or `SetMotorNoLoadSpeed` (`which` = 1).
#[no_mangle]
pub extern "C" fn rover_motor(which: u32, value: f64, wheel: usize) -> bool {
    ROVER.with_borrow_mut(|state| {
        let Some((rover, _)) = state.as_mut() else {
            return false;
        };
        match which {
            0 => rover.control_mut().set_stall_torque(value, wheel),
            1 => rover.control_mut().set_no_load_speed(value, wheel),
            _ => false,
        }
    })
}

/// Speed of one drive shaft in rad/s for the next update.
#[no_mangle]
pub extern "C" fn rover_shaft_speed(speed: f64, wheel: usize) -> bool {
    ROVER.with_borrow_mut(|state| {
        let Some((_, shafts)) = state.as_mut() else {
            return false;
        };
        speed.is_finite() && shafts.get_mut(wheel).map(|s| *s = speed).is_some()
    })
}

#[no_mangle]
pub extern "C" fn rover_update(time: f64) -> usize {
    ROVER.with_borrow_mut(|state| {
        let Some((rover, shafts)) = state.as_mut() else {
            return 0;
        };
        let Some(command) = rover.control_mut().update(time, shafts) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(command.drive.iter().flatten());
            out.extend(command.steer);
            out.extend(command.lift);
            out.extend(&command.shaft_load);
            out.len()
        })
    })
}

/// Viper `Update` and `DoStepDynamics(step)` in seconds. False, with the
/// state unchanged, for another rover, a step that is not positive and
/// finite, a motor angle beyond the range or a failed solve.
#[no_mangle]
pub extern "C" fn rover_step(step: f64) -> bool {
    ROVER.with_borrow_mut(|state| match state.as_mut() {
        Some((Rover::Viper(r), _)) => r.step(step).is_ok(),
        _ => false,
    })
}

/// Simulation time of the Viper in seconds, NaN for another rover.
#[no_mangle]
pub extern "C" fn rover_time() -> f64 {
    ROVER.with_borrow(|state| match state {
        Some((Rover::Viper(r), _)) => r.time(),
        _ => f64::NAN,
    })
}

/// Reference frame motion of Viper body `index` (0 to 20 in C++ order: the
/// parts, then the four steering rods): position, rotation wxyz, velocity,
/// angular velocity, acceleration and angular acceleration in the world, 19
/// values. `compiled` gives the part accelerations of the step before, as
/// the C++ getters do. 0 for another rover or an index out of range.
#[no_mangle]
pub extern "C" fn rover_part_motion(index: usize, compiled: bool) -> usize {
    ROVER.with_borrow_mut(|state| {
        let Some((Rover::Viper(r), _)) = state.as_mut() else {
            return 0;
        };
        let wheels = viper::Wheel::ALL;
        let motion = if index == 0 {
            r.set_compiled_quirks(compiled);
            r.part_motion(Part::Chassis)
        } else if index < 17 {
            let wheel = wheels[(index - 1) / 4];
            let part = [
                Part::Wheel(wheel),
                Part::UpperArm(wheel),
                Part::LowerArm(wheel),
                Part::Upright(wheel),
            ][(index - 1) % 4];
            r.set_compiled_quirks(compiled);
            r.part_motion(part)
        } else {
            wheels
                .get(index - 17)
                .and_then(|&w| r.steering_rod_motion(w))
        };
        r.set_compiled_quirks(false);
        let Some(m) = motion else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            let (p, q) = (m.frame.position, m.frame.rotation);
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            for v in [
                m.velocity,
                m.angular_velocity,
                m.acceleration,
                m.angular_acceleration,
            ] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

/// Wheel `wheel` (0 to 3) of the Viper: contact force and torque, applied
/// force and torque, traction torque, drive shaft speed and load, steering
/// motor angle, drive motor angle and rate (NaN under DC motor control),
/// spring length and force; 20 values. 0 for another rover or a wheel out
/// of range.
#[no_mangle]
pub extern "C" fn rover_wheel_state(wheel: usize) -> usize {
    ROVER.with_borrow(|state| {
        let Some((Rover::Viper(r), _)) = state else {
            return 0;
        };
        let Some(&w) = viper::Wheel::ALL.get(wheel) else {
            return 0;
        };
        let (Some(af), Some(at), Some(spring)) = (
            r.wheel_applied_force(w),
            r.wheel_applied_torque(w),
            r.spring_state(w),
        ) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for v in [r.wheel_contact_force(w), r.wheel_contact_torque(w), af, at] {
                out.extend([v.x, v.y, v.z]);
            }
            out.extend([
                r.wheel_traction_torque(w),
                r.shaft_speeds()[wheel],
                r.shaft_load(w),
                r.steer_motor_angle(w),
                r.drive_motor_angle(w).unwrap_or(f64::NAN),
                r.drive_motor_rate(w).unwrap_or(f64::NAN),
                spring.length,
                spring.force,
            ]);
            out.len()
        })
    })
}
