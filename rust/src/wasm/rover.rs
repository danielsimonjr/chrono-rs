//! `Curiosity` and `Viper` exports. The input array holds the collision
//! meshes separated by NUL bytes in the order of `robot::curiosity::Meshes`
//! or `robot::viper::Meshes`, at most 4 MiB in all. A drive mode code is 0
//! for direct control, 1 for the speed driver and 2 for DC motor control.
//! Part rows have 17 values and link rows 13: kind, body 1, body 2, frame
//! position and rotation, and the second spring point. An update returns the value and two derivatives
//! of each drive motor function (speed motors only), the four steering
//! angles, the four lift angles and the shaft loads. A rover steps with
//! `Update` in the loop (`rover_step`); the part switches and floor
//! contacts are the methods of `robot::rover_parts::RoverModel`; its motion rows have 19 values, its
//! wheel rows 20 (Viper) or 17 (Curiosity) and its steering motor rows 2.
use super::{
    geometry::{DATA, INPUT},
    robot_shapes::{contact_material, publish_pairs, publish_text},
};
use crate::{
    math::{Quat, Vec3},
    robot::{
        curiosity::{self, Chassis, Curiosity},
        part::PartState,
        rover::{DriveMode, Link, RoverControl},
        rover_parts::{RoverModel, SoilRays, WheelType},
        shapes::json_shapes,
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

    fn model(&mut self) -> &mut dyn RoverModel {
        match self {
            Rover::Curiosity(r) => r,
            Rover::Viper(r) => r,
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
            Rover::Curiosity(r) => usize::try_from(wheel)
                .ok()
                .and_then(|w| curiosity::Wheel::ALL.get(w))
                .is_some_and(|&id| r.set_steering(angle, id)),
            Rover::Viper(r) => usize::try_from(wheel)
                .ok()
                .and_then(|w| viper::Wheel::ALL.get(w))
                .is_some_and(|&id| r.set_steering(angle, id)),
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

/// `Update` and `DoStepDynamics(step)` of the rover in seconds. False, with
/// the state unchanged, for no rover, a step that is not positive and
/// finite, a motor angle beyond the range or a failed solve.
#[no_mangle]
pub extern "C" fn rover_step(step: f64) -> bool {
    ROVER.with_borrow_mut(|state| match state.as_mut() {
        Some((Rover::Viper(r), _)) => r.step(step).is_ok(),
        Some((Rover::Curiosity(r), _)) => r.step(step).is_ok(),
        None => false,
    })
}

/// Sets the compiled quirks of the rover (`set_compiled_quirks`): the
/// angle motors one step late. False without a rover.
#[no_mangle]
pub extern "C" fn rover_compiled_quirks(quirks: bool) -> bool {
    ROVER.with_borrow_mut(|state| match state.as_mut() {
        Some((Rover::Viper(r), _)) => {
            r.set_compiled_quirks(quirks);
            true
        }
        Some((Rover::Curiosity(r), _)) => {
            r.set_compiled_quirks(quirks);
            true
        }
        None => false,
    })
}

/// Simulation time of the rover in seconds, NaN without a rover.
#[no_mangle]
pub extern "C" fn rover_time() -> f64 {
    ROVER.with_borrow(|state| match state {
        Some((Rover::Viper(r), _)) => r.time(),
        Some((Rover::Curiosity(r), _)) => r.time(),
        None => f64::NAN,
    })
}

/// Reference frame motion of rover body `index` in C++ order (Viper: 0 to
/// 20, the parts, then the four steering rods; Curiosity: 0 to 17):
/// position, rotation wxyz, velocity, angular velocity, acceleration and
/// angular acceleration in the world, 19 values. `compiled` gives the part
/// accelerations of the step before, as the C++ getters do, for this call
/// only. 0 without a
/// rover or for an index out of range.
#[no_mangle]
pub extern "C" fn rover_part_motion(index: usize, compiled: bool) -> usize {
    ROVER.with_borrow_mut(|state| {
        let motion = match state.as_mut() {
            Some((Rover::Viper(r), _)) => {
                let wheels = viper::Wheel::ALL;
                let quirks = r.compiled_quirks();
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
                r.set_compiled_quirks(quirks);
                motion
            }
            Some((Rover::Curiosity(r), _)) => {
                let part = curiosity::Part::from_index(index);
                let quirks = r.compiled_quirks();
                r.set_compiled_quirks(compiled);
                let motion = part.and_then(|p| r.part_motion(p));
                r.set_compiled_quirks(quirks);
                motion
            }
            None => None,
        };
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

/// Wheel `wheel` of the rover: contact force and torque, applied force and
/// torque, traction torque, drive shaft speed and load; then for a Viper
/// (wheels 0 to 3) the steering motor angle, the drive motor angle and rate
/// (NaN under DC motor control) and the spring length and force, 20 values;
/// for a Curiosity (wheels 0 to 5) the drive motor angle and rate (NaN under
/// DC motor control), 17 values. 0 without a rover or for a wheel out of
/// range.
#[no_mangle]
pub extern "C" fn rover_wheel_state(wheel: usize) -> usize {
    ROVER.with_borrow(|state| {
        let values = match state {
            Some((Rover::Viper(r), _)) => viper_wheel(r, wheel),
            Some((Rover::Curiosity(r), _)) => curiosity_wheel(r, wheel),
            None => None,
        };
        let Some(values) = values else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(values);
            out.len()
        })
    })
}

fn loads(loads: [Vec3; 4]) -> impl Iterator<Item = f64> {
    loads.into_iter().flat_map(|v| [v.x, v.y, v.z])
}

fn viper_wheel(r: &Viper, wheel: usize) -> Option<Vec<f64>> {
    let &w = viper::Wheel::ALL.get(wheel)?;
    let (af, at) = (r.wheel_applied_force(w)?, r.wheel_applied_torque(w)?);
    let spring = r.spring_state(w)?;
    let mut out: Vec<f64> =
        loads([r.wheel_contact_force(w), r.wheel_contact_torque(w), af, at]).collect();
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
    Some(out)
}

fn curiosity_wheel(r: &Curiosity, wheel: usize) -> Option<Vec<f64>> {
    let &w = curiosity::Wheel::ALL.get(wheel)?;
    let (af, at) = (r.wheel_applied_force(w)?, r.wheel_applied_torque(w)?);
    let mut out: Vec<f64> =
        loads([r.wheel_contact_force(w), r.wheel_contact_torque(w), af, at]).collect();
    out.extend([
        r.wheel_traction_torque(w),
        r.shaft_speeds()[wheel],
        r.shaft_load(w),
        r.drive_motor_angle(w).unwrap_or(f64::NAN),
        r.drive_motor_rate(w).unwrap_or(f64::NAN),
    ]);
    Some(out)
}

/// Steering motor `motor` of the rover: `GetMotorAngle` and
/// `GetMotorAngleDt`, 2 values. Viper: the steering motor of wheel 0 to 3;
/// Curiosity: 0 and 1 the rocker motors (`GetRockerSteerMotor`), 2 and 3
/// the bogie motors (`GetBogieSteerMotor`), left then right. 0 without a
/// rover or for a motor out of range.
#[no_mangle]
pub extern "C" fn rover_steer_motor(motor: usize) -> usize {
    ROVER.with_borrow(|state| {
        let sides = [curiosity::Side::Left, curiosity::Side::Right];
        let value = match state {
            Some((Rover::Viper(r), _)) => viper::Wheel::ALL
                .get(motor)
                .map(|&w| (r.steer_motor_angle(w), r.steer_motor_rate(w))),
            Some((Rover::Curiosity(r), _)) => match motor {
                0 | 1 => Some(r.rocker_steer_motor(sides[motor])),
                2 | 3 => Some(r.bogie_steer_motor(sides[motor - 2])),
                _ => None,
            },
            None => None,
        };
        let Some((angle, rate)) = value else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([angle, rate]);
            out.len()
        })
    })
}

fn with<T>(run: impl FnOnce(&mut Rover) -> T) -> Option<T> {
    ROVER.with_borrow_mut(|state| state.as_mut().map(|(rover, _)| run(rover)))
}

/// Text of the rover: 0 the visual shapes and 1 the collision shapes as JSON, 2 the
/// name of part `index`. Returns the size of the text, 0 without one.
#[no_mangle]
pub extern "C" fn rover_text(what: u32, index: usize) -> usize {
    publish_text(
        with(|rover| match what {
            0 => Some(json_shapes(&rover.model().visual_shapes())),
            1 => Some(json_shapes(&rover.model().collision_shapes())),
            2 => rover.model().name(index).map(String::from),
            _ => None,
        })
        .flatten(),
    )
}

/// Reads the input array as text for part `index`: 0 its name (`SetName`), 1 its
/// collision mesh, 2 the collision mesh of all wheels. False, with the rover
/// unchanged, for input that the rover does not take or above [`MAX_INPUT`].
#[no_mangle]
pub extern "C" fn rover_set_text(what: u32, index: usize) -> bool {
    with_meshes(|texts| {
        let [text] = *texts else {
            return None;
        };
        with(|rover| match what {
            0 => rover.model().set_name(index, text),
            1 => rover.model().set_part_mesh(index, text),
            2 => rover.model().set_wheel_mesh(text),
            _ => false,
        })
    })
    .unwrap_or(false)
}

/// Switch of part `index`: 0 `SetVisualize`, 1 `EnableCollision`; or of the rover: 2, 3
/// and 4 the visualization of the chassis, wheels and suspension, 5 the fixed
/// chassis, 6 the fixed suspension (Curiosity). False for one that the rover does not have.
#[no_mangle]
pub extern "C" fn rover_switch(what: u32, index: usize, state: bool) -> bool {
    with(|rover| {
        if what == 6 {
            let Rover::Curiosity(curiosity) = rover else {
                return false;
            };
            curiosity.fix_suspension(state);
            return true;
        }
        let model = rover.model();
        match what {
            0 => return model.set_visualize(index, state),
            1 => return model.enable_collision(index, state),
            2 => model.set_chassis_visualization(state),
            3 => model.set_wheel_visualization(state),
            4 => model.set_suspension_visualization(state),
            5 => model.fix_chassis(state),
            _ => return false,
        }
        true
    })
    .unwrap_or(false)
}

/// Wheel type: 0 real, 1 simple, 2 cylindrical.
#[no_mangle]
pub extern "C" fn rover_wheel_type(kind: usize) -> bool {
    let types = [
        WheelType::RealWheel,
        WheelType::SimpleWheel,
        WheelType::CylWheel,
    ];
    let Some(&wheel) = types.get(kind) else {
        return false;
    };
    with(|rover| rover.model().set_wheel_type(wheel)).is_some()
}

#[no_mangle]
pub extern "C" fn rover_wheel_material(friction: f64, restitution: f64) -> bool {
    let material = contact_material(friction, restitution);
    with(|rover| rover.model().set_wheel_contact_material(material)).unwrap_or(false)
}

#[no_mangle]
pub extern "C" fn rover_floor(height: f64, friction: f64, restitution: f64) -> bool {
    let material = contact_material(friction, restitution);
    with(|rover| rover.model().add_floor(height, material)).unwrap_or(false)
}

/// Contacts of each body pair, see `publish_pairs`. -1 without a rover or after a failure.
#[no_mangle]
pub extern "C" fn rover_contacts() -> i32 {
    publish_pairs(with(|rover| rover.model().contacts()).flatten())
}

/// Load on part `index` for the next step: force in N at a world point and torque in N m.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rover_load(
    index: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    x: f64,
    y: f64,
    z: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> bool {
    let (force, point) = (Vec3::new(fx, fy, fz), Vec3::new(x, y, z));
    let torque = Vec3::new(tx, ty, tz);
    with(|rover| rover.model().apply_load(index, force, point, torque)).unwrap_or(false)
}

/// Smooth contacts with the settings of `ChSystemSMC` instead of the non-smooth ones.
#[no_mangle]
pub extern "C" fn rover_smooth() -> bool {
    with(|rover| rover.model().use_smooth_contacts()).unwrap_or(false)
}

/// Largest soil grid of a rover in nodes. A step copies the grid: 2^18 nodes with heights
/// and a soil map take 107 MiB, half of them stay below 96 MiB.
const MAX_SOIL: usize = 1 << 17;

/// Places the wheels on the soil grid of the input values: the layout of `scm_set` (or `scm_set_heights`) without
/// bodies, with active domains that name parts and at most [`MAX_SOIL`] nodes. `reference` selects the double precision reference rays.
#[no_mangle]
pub extern "C" fn rover_soil(columns: usize, rows: usize, heights: bool, reference: bool) -> bool {
    if columns.checked_mul(rows).is_none_or(|n| n > MAX_SOIL) {
        return false;
    }
    let rays = if reference {
        SoilRays::Reference
    } else {
        SoilRays::Bullet
    };
    let grid = DATA.with_borrow(|v| super::scm::bare_grid(v, columns, rows, heights));
    grid.is_some_and(|grid| with(|rover| rover.model().set_soil(grid, rays)).unwrap_or(false))
}

/// Ray casts, hits, contact patches, loaded nodes and erosion nodes of the last step. Empty without a soil.
#[no_mangle]
pub extern "C" fn rover_soil_stats() -> usize {
    let stats = with(|rover| {
        let grid = rover.model().soil()?;
        let s = grid.stats();
        Some([
            s.ray_casts,
            s.hits,
            s.patches,
            s.active,
            grid.erosion_node_count(),
        ])
    });
    publish(stats.flatten().map(|v| v.map(|n| n as f64)))
}

/// Soil force in N and torque in N m about the center of mass of one part in the last step.
#[no_mangle]
pub extern "C" fn rover_soil_load(index: usize) -> usize {
    let load = with(|rover| rover.model().soil_load(index)).flatten();
    publish(load.map(|(f, t)| [f.x, f.y, f.z, t.x, t.y, t.z]))
}

/// Level, plastic sinkage, yield pressure, shear travel, pressure and shear stress of one node.
#[no_mangle]
pub extern "C" fn rover_soil_node(column: usize, row: usize) -> usize {
    let node = with(|rover| rover.model().soil()?.node(column, row)).flatten();
    publish(node.map(|c| {
        [
            c.level,
            c.history.plastic_sinkage,
            c.history.yield_pressure,
            c.history.shear_displacement,
            c.stress.pressure,
            c.stress.shear,
        ]
    }))
}

fn publish<const N: usize>(values: Option<[f64; N]>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values.iter().flatten());
        out.len()
    })
}

/// Iterations of the solver with non-smooth contacts, 1 to 4096.
#[no_mangle]
pub extern "C" fn rover_iterations(iterations: usize) -> bool {
    with(|rover| rover.model().set_solver_iterations(iterations)).unwrap_or(false)
}

/// `GetRoverMass` (0) or `GetWheelMass` (1) in kg, NaN without a rover.
#[no_mangle]
pub extern "C" fn rover_mass(wheel: bool) -> f64 {
    with(|rover| match rover {
        Rover::Viper(r) if wheel => r.wheel_mass(),
        Rover::Viper(r) => r.rover_mass(),
        Rover::Curiosity(r) if wheel => r.wheel_mass(),
        Rover::Curiosity(r) => r.rover_mass(),
    })
    .unwrap_or(f64::NAN)
}

/// Four steering angles, left front, right front, left back and right back.
#[no_mangle]
pub extern "C" fn rover_steering_angles(a: f64, b: f64, c: f64, d: f64) -> bool {
    with(|rover| rover.control_mut().set_steering_angles([a, b, c, d])).unwrap_or(false)
}

/// `ViperDirectControl::SetDirectControl` with 12 values in DATA: drive speeds,
/// steering angles and lift angles.
#[no_mangle]
pub extern "C" fn viper_direct_control() -> bool {
    let rows = DATA.with_borrow(|data| {
        let (rows, rest) = data.as_chunks::<4>();
        <[[f64; 4]; 3]>::try_from(rows)
            .ok()
            .filter(|_| rest.is_empty())
    });
    let Some([drive, steer, lift]) = rows else {
        return false;
    };
    with(|rover| match rover {
        Rover::Viper(r) => r.set_direct_control(drive, steer, lift),
        Rover::Curiosity(_) => false,
    })
    .unwrap_or(false)
}
