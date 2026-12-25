//! `RoboSimianURDF` exports. The rows of bodies, links, motors and states are those of the
//! `RoboSimian` exports. The input array of the constructor holds the URDF text, the bytes of
//! the sled mesh, the motor names and the start, cycle and stop table separated by NUL bytes.
use super::{
    geometry::INPUT,
    robosimian::{
        link_rows, motor_angle_rows, output, part_rows, state_rows, tables_driver, MAX_TABLES,
    },
    robot_shapes::{contact_material, publish_text},
};
use crate::{
    math::{Frame, Quat, Vec3},
    robot::{
        robosimian::{
            urdf::{RoboSimianFiles, RoboSimianUrdf, MAX_CHECKPOINT, MAX_MODEL},
            Limb, LocomotionMode, MAX_NAME,
        },
        shapes::ShapeForm,
        Phase,
    },
};
use std::cell::RefCell;

thread_local! {
    static ROBOT: RefCell<Option<RoboSimianUrdf>> = const { RefCell::new(None) };
}

fn with_robot<T>(f: impl FnOnce(&mut RoboSimianUrdf) -> Option<T>) -> Option<T> {
    ROBOT.with_borrow_mut(|state| state.as_mut().and_then(f))
}

/// `Construct` with the root at (x, y, z) and the rotation (w, i, j, k). The sizes in bytes
/// are those of the URDF text, the mesh and the names in the input array.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn robosimian_urdf_init(
    urdf_size: usize,
    sled_size: usize,
    names_size: usize,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
    quirks: bool,
) -> bool {
    let pose = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    };
    let robot = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TABLES + 2 * MAX_MODEL {
            return None;
        }
        let (urdf, rest) = bytes.split_at_checked(urdf_size)?;
        let (sled, rest) = rest.split_at_checked(sled_size)?;
        let (names, tables) = rest.split_at_checked(names_size)?;
        if urdf.len() > MAX_MODEL || sled.len() > MAX_MODEL {
            return None;
        }
        let files = RoboSimianFiles {
            urdf: std::str::from_utf8(urdf).ok()?,
            sled,
            motor_names: std::str::from_utf8(names).ok()?,
        };
        RoboSimianUrdf::new(files, tables_driver(tables, true)?, pose, quirks).ok()
    });
    let Some(robot) = robot else {
        return false;
    };
    ROBOT.set(Some(robot));
    true
}

/// `SetVerbose`.
#[no_mangle]
pub extern "C" fn robosimian_urdf_verbose(verbose: bool) -> bool {
    with_robot(|robot| {
        robot.set_verbose(verbose);
        Some(())
    })
    .is_some()
}

/// Name of link `index` in the URDF file, for `what` 1 the path of the checkpoint file, or for 2 the
/// line that a verbose object prints for the last update.
/// Returns the size of the text, 0 without one.
#[no_mangle]
pub extern "C" fn robosimian_urdf_text(what: u32, index: usize) -> usize {
    publish_text(with_robot(|robot| match what {
        0 => robot.robot().name(index).map(String::from),
        1 => Some(robot.checkpoint_path()),
        2 => robot.message().map(String::from),
        _ => None,
    }))
}

/// `SetLocomotionMode` for mode 0 to 3 and `SetOutputDirectory` from the input array.
#[no_mangle]
pub extern "C" fn robosimian_urdf_output(mode: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_NAME {
            return false;
        }
        let mode = LocomotionMode::ALL.get(mode).copied();
        with_robot(|robot| {
            let mode = mode?;
            let directory = std::str::from_utf8(bytes).ok()?;
            robot.set_output_directory(directory).then_some(())?;
            robot.set_locomotion_mode(mode);
            Some(())
        })
        .is_some()
    })
}

/// `SetDurationStartPose` and `SetDurationHold` in s.
#[no_mangle]
pub extern "C" fn robosimian_urdf_durations(pose: f64, hold: f64) -> bool {
    with_robot(|robot| robot.set_durations(pose, hold).then_some(())).is_some()
}

/// Rows of the robot: 0 the bodies, 1 the links, 2 the states, 3 the angles and rates of the
/// motors, 4 the motor functions, 5 per limb the position of the wheel (`GetWheelPos`) and its
/// contact force in N, 6 per body the flags fixed and colliding.
#[no_mangle]
pub extern "C" fn robosimian_urdf_rows(what: u32) -> usize {
    with_robot(|urdf| {
        let robot = urdf.robot();
        match what {
            0 => part_rows(robot),
            1 => link_rows(robot),
            2 => state_rows(robot),
            3 => motor_angle_rows(robot),
            4 => Some(output(robot.motor_functions().into_iter().flatten())),
            5 => Some(output(Limb::ALL.into_iter().flat_map(|limb| {
                let p = urdf.wheel_position(limb);
                let load = robot.system().contact_load(robot.wheel_body(limb));
                let f = load.map_or(Vec3::ZERO, |l| l.force);
                [p.x, p.y, p.z, f.x, f.y, f.z]
            }))),
            6 => {
                let bodies = robot.system().bodies().iter();
                let flags = bodies.flat_map(|b| [b.fixed, b.collide]);
                Some(output(flags.map(f64::from)))
            }
            _ => None,
        }
    })
    .unwrap_or(0)
}

/// `GetWheelRadius`, the number of wheel shapes, per shape its kind (0 box, 1 sphere,
/// 2 cylinder), three dimensions (sides, or radius and length) and its position and
/// rotation, then the vertices of the sled mesh.
#[no_mangle]
pub extern "C" fn robosimian_urdf_geometry() -> usize {
    with_robot(|robot| {
        let mut values = vec![robot.wheel_radius(), robot.wheel_geometry().len() as f64];
        for (form, frame) in robot.wheel_geometry() {
            values.extend(match *form {
                ShapeForm::Cuboid(s) => [0., s.x, s.y, s.z],
                ShapeForm::Sphere(radius) => [1., radius, 0., 0.],
                ShapeForm::Cylinder { radius, height } => [2., radius, height, 0.],
                _ => return None,
            });
            let (p, q) = (frame.position, frame.rotation);
            values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        values.extend(robot.sled_geometry().iter().flat_map(|p| [p.x, p.y, p.z]));
        Some(output(values))
    })
    .unwrap_or(0)
}

/// `UpdateActuation(time)`: the phase and the old and new phase of a change, -1 without one.
#[no_mangle]
pub extern "C" fn robosimian_urdf_update(time: f64) -> usize {
    with_robot(|robot| {
        let change = robot.update_actuation(time).ok()?;
        let phase = robot.driver().phase().index() as f64;
        let (old, new) = change.map_or((-1., -1.), |(a, b)| (a.index() as f64, b.index() as f64));
        Some(output([phase, old, new]))
    })
    .unwrap_or(0)
}

/// `SetLocomotionPhase`.
#[no_mangle]
pub extern "C" fn robosimian_urdf_phase(phase: usize) -> bool {
    let set = |phase| {
        with_robot(|robot| {
            robot.set_locomotion_phase(phase);
            Some(())
        })
    };
    Phase::from_index(phase).and_then(set).is_some()
}

/// Sets one motor function, see `robosimian_activate`.
#[no_mangle]
pub extern "C" fn robosimian_urdf_activate(
    limb: usize,
    motor: usize,
    time: f64,
    value: f64,
) -> bool {
    with_robot(|robot| {
        let limb = Limb::from_index(limb)?;
        robot.activate(limb, motor, time, value).ok()
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn robosimian_urdf_step(step: f64) -> bool {
    with_robot(|robot| robot.step(step).ok()).is_some()
}

/// `FixTorso`.
#[no_mangle]
pub extern "C" fn robosimian_urdf_fix(fixed: bool) -> bool {
    with_robot(|robot| {
        robot.fix_torso(fixed);
        Some(())
    })
    .is_some()
}

/// Fixed floor with its top at `height` in m.
#[no_mangle]
pub extern "C" fn robosimian_urdf_floor(height: f64, friction: f64, restitution: f64) -> bool {
    let material = contact_material(friction, restitution);
    with_robot(|robot| robot.add_floor(height, material).then_some(())).is_some()
}

/// `SimulateToStartPose(step)`: the size of the checkpoint text, `wheel_bottom` in the output.
#[no_mangle]
pub extern "C" fn robosimian_urdf_start_pose(step: f64) -> usize {
    publish_text(with_robot(|robot| {
        let end = robot.simulate_to_start_pose(step).ok()?;
        output([end.wheel_bottom]);
        Some(end.checkpoint)
    }))
}

/// Text of a `SYSTEM` checkpoint of the robot.
#[no_mangle]
pub extern "C" fn robosimian_urdf_checkpoint() -> usize {
    publish_text(with_robot(|robot| robot.checkpoint().ok()))
}

/// `LoadCheckpoint` from the text of the input array.
#[no_mangle]
pub extern "C" fn robosimian_urdf_load() -> bool {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_CHECKPOINT {
            return false;
        }
        let text = std::str::from_utf8(bytes).ok();
        text.and_then(|text| with_robot(|robot| robot.load_checkpoint(text).ok()))
            .is_some()
    })
}
