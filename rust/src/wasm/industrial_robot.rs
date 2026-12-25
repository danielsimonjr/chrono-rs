//! `IndustrialRobot` exports. [`industrial_rig_begin`] starts a system, which takes the bodies and markers of an
//! imported assembly, and [`industrial_rig_new`] builds the robot on it. A pose is xyz and wxyz.
use super::{
    geometry::{fields, pose, DATA, INPUT},
    robot_shapes::publish_text,
};
use crate::{
    color::Color,
    constrained_hht::AssemblyExit,
    math::{Frame, Vec3},
    physics::{Body, System},
    robot::{
        industrial::{Architecture, CadMarker, IndustrialRobot},
        shapes::{json_numbers, json_shapes, json_text},
    },
};
use std::cell::RefCell;

/// Largest number of bodies of the system.
pub const MAX_BODIES: usize = 1024;
/// Largest number of markers of an assembly.
pub const MAX_MARKERS: usize = 1024;
/// Largest number of schematic shapes.
pub const MAX_SHAPES: usize = 4096;
/// Largest size of one name in bytes.
pub const MAX_NAME: usize = 256;

enum Rig {
    Assembly(Box<System>, Vec<CadMarker>),
    Robot(Box<IndustrialRobot>),
}

thread_local! {
    static RIG: RefCell<Option<Rig>> = const { RefCell::new(None) };
}

fn with_robot<T>(f: impl FnOnce(&mut IndustrialRobot) -> Option<T>) -> Option<T> {
    RIG.with_borrow_mut(|rig| match rig {
        Some(Rig::Robot(robot)) => f(robot),
        _ => None,
    })
}

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

/// The names of the input bytes, separated by NUL.
fn names<const LIMIT: usize>() -> Option<Vec<String>> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > LIMIT * (MAX_NAME + 1) {
            return None;
        }
        let text = std::str::from_utf8(bytes).ok()?;
        let names: Vec<String> = text.split('\0').map(str::to_string).collect();
        let valid = names.len() <= LIMIT && names.iter().all(|n| (1..=MAX_NAME).contains(&n.len()));
        valid.then_some(names)
    })
}

/// Starts an empty system with a gravity in m/s^2 and drops the robot before it.
#[no_mangle]
pub extern "C" fn industrial_rig_begin(x: f64, y: f64, z: f64) -> bool {
    let gravity = Vec3::new(x, y, z);
    if !gravity.is_finite() {
        return false;
    }
    RIG.set(Some(Rig::Assembly(
        Box::new(System::new(gravity)),
        Vec::new(),
    )));
    true
}

/// Adds the body with the name of the input bytes from 11 values, mass, principal inertia and center of mass pose, to the
/// system or to the system of the robot. Returns its index, or -1.
#[no_mangle]
pub extern "C" fn industrial_rig_add_body(fixed: bool) -> i32 {
    let body = || {
        let [name] = <[String; 1]>::try_from(names::<1>()?).ok()?;
        let values: [f64; 11] = DATA.with_borrow(|v| v.as_slice().try_into().ok())?;
        let [mass, ix, iy, iz, rest @ ..] = values;
        let frame = pose(rest);
        let mut body = Body::new(mass, frame.position).ok()?;
        let positive = |v: f64| v.is_normal() && v > 0. && v.recip().is_finite();
        if ![ix, iy, iz].into_iter().all(positive) || (frame.rotation.norm() - 1.).abs() > 1e-10 {
            return None;
        }
        body.inertia = Vec3::new(ix, iy, iz);
        body.orientation = frame.rotation;
        body.fixed = fixed;
        body.set_name(&name);
        Some(body)
    };
    let index = body().and_then(|body| {
        RIG.with_borrow_mut(|rig| match rig.as_mut()? {
            Rig::Assembly(system, _) if system.bodies().len() < MAX_BODIES => {
                Some(system.add_body(body))
            }
            Rig::Robot(robot) if robot.system().bodies().len() < MAX_BODIES => {
                Some(robot.add_body(body))
            }
            _ => None,
        })
    });
    index.map_or(-1, |i| i as i32)
}

/// Adds the marker with the name of the input bytes at a world pose of seven values to the system.
#[no_mangle]
pub extern "C" fn industrial_rig_marker() -> bool {
    let marker = || {
        let [name] = <[String; 1]>::try_from(names::<1>()?).ok()?;
        let frame = pose(DATA.with_borrow(|v| v.as_slice().try_into().ok())?);
        Some(CadMarker { name, frame })
    };
    marker().is_some_and(|marker| {
        RIG.with_borrow_mut(|rig| match rig {
            Some(Rig::Assembly(_, markers)) if markers.len() < MAX_MARKERS => {
                markers.push(marker);
                true
            }
            _ => false,
        })
    })
}

/// Builds the robot on the system. A procedural robot takes its lengths and the base pose; a CAD robot the base pose and, in
/// the input bytes, the body names separated by NUL. A refused call keeps the system.
#[no_mangle]
pub extern "C" fn industrial_rig_new(scara: bool, cad: bool, id: u32) -> bool {
    let architecture = if scara {
        Architecture::Scara
    } else {
        Architecture::SixAxis
    };
    let build = |system: &System, markers: &[CadMarker]| {
        let values = DATA.with_borrow(|v| if v.len() <= 12 { v.clone() } else { Vec::new() });
        let (lengths, base) = values.split_last_chunk::<7>()?;
        let base = pose(*base);
        let system = system.clone();
        if cad {
            let names = names::<7>()?;
            let names: Vec<&str> = names.iter().map(String::as_str).collect();
            if !lengths.is_empty() {
                return None;
            }
            return IndustrialRobot::from_cad(architecture, system, markers, base, id, &names).ok();
        }
        if scara {
            IndustrialRobot::scara(system, lengths.try_into().ok()?, base).ok()
        } else {
            IndustrialRobot::six_axis(system, lengths.try_into().ok()?, base).ok()
        }
    };
    RIG.with_borrow_mut(|rig| {
        let robot = match rig {
            Some(Rig::Assembly(system, markers)) => build(system, markers),
            _ => None,
        };
        let built = robot.is_some();
        if let Some(robot) = robot {
            *rig = Some(Rig::Robot(Box::new(robot)));
        }
        built
    })
}

/// Makes the empty robot of the default constructors.
#[no_mangle]
pub extern "C" fn industrial_rig_empty(scara: bool) -> bool {
    let architecture = if scara {
        Architecture::Scara
    } else {
        Architecture::SixAxis
    };
    let robot = IndustrialRobot::empty(architecture);
    RIG.set(Some(Rig::Robot(Box::new(robot))));
    true
}

/// The parts of the robot as a JSON text of the returned size.
#[no_mangle]
pub extern "C" fn industrial_rig_text() -> usize {
    publish_text(with_robot(|robot| {
        let list = |items: Vec<String>| format!("[{}]", items.join(","));
        let bodies = robot.system().bodies();
        let kind = robot.architecture();
        let text = |names: &[&str]| list(names.iter().map(|n| json_text(n)).collect());
        let markers = robot.markers().iter();
        let markers =
            markers.map(|m| format!("{{\"name\":{},\"body\":{}}}", json_text(&m.name), m.body));
        let motors = robot.motors().into_iter();
        let motors =
            motors.map(|(a, b, t)| format!("{{\"outer\":{a},\"inner\":{b},\"travel\":{t}}}"));
        let index = |i: Option<usize>| i.map_or("null".to_string(), |i| i.to_string());
        let roles = kind.body_roles().iter().map(|r| index(robot.body(r)));
        Some(format!(
            "{{\"names\":{},\"bodies\":{:?},\"bodyRoles\":{},\"roleBodies\":{},\"markerRoles\":{},\"markers\":{},\
             \"motorRoles\":{},\"motors\":{},\"lengths\":{},\"base\":{},\"endEffector\":{},\"ground\":{},\
             \"attached\":{},\"disabled\":{}}}",
            list(bodies.iter().map(|b| json_text(&b.name())).collect()),
            robot.bodies(),
            text(kind.body_roles()),
            list(roles.collect()),
            text(kind.marker_roles()),
            list(markers.collect()),
            text(kind.motor_roles()),
            list(motors.collect()),
            json_numbers(robot.lengths()),
            index(robot.base()),
            index(robot.end_effector()),
            index(robot.ground()),
            robot.is_body_attached(),
            robot.motors_disabled(),
        ))
    }))
}

/// Time, mass and, for each motor in turn, position, velocity, acceleration, force, encoder, wrapped position, setpoint and
/// setpoint rate, grouped by quantity; then the poses of the tool center point, the base frame and every marker.
#[no_mangle]
pub extern "C" fn industrial_rig_state() -> usize {
    with_robot(|robot| {
        let state = robot.motors_state()?;
        let functions = robot.motion_functions();
        let sample = |k: usize| functions.iter().filter_map(move |f| Some(f.sample(0.)?[k]));
        let mut values = vec![robot.system().time(), robot.mass()];
        values.extend(state.position.iter().chain(&state.velocity));
        values.extend(state.acceleration.iter().chain(&state.force));
        values.extend(robot.encoder_reading());
        values.extend(robot.motors_pos(true));
        values.extend(sample(0));
        values.extend(sample(1));
        let markers = (0..robot.markers().len()).filter_map(|i| robot.marker_frame(i));
        let tool = robot.marker_tcp().unwrap_or(Frame::IDENTITY);
        let frames = [tool, robot.base_frame()].into_iter().chain(markers);
        values.extend(frames.flat_map(fields));
        Some(output(values))
    })
    .unwrap_or(0)
}

/// For every body of the system: mass, pose, velocity, angular velocity in world axes and 1 for a fixed body.
#[no_mangle]
pub extern "C" fn industrial_rig_bodies() -> usize {
    with_robot(|robot| {
        Some(output(robot.system().bodies().iter().flat_map(|b| {
            let (v, w) = (b.velocity, b.angular_velocity);
            let pose = fields(Frame::new(b.position, b.orientation));
            let rates = [v.x, v.y, v.z, w.x, w.y, w.z, f64::from(u8::from(b.fixed))];
            [b.mass()].into_iter().chain(pose).chain(rates)
        })))
    })
    .unwrap_or(0)
}

/// Setpoints of all motors from the data array at the time `t`.
#[no_mangle]
pub extern "C" fn industrial_rig_setpoints(t: f64) -> bool {
    DATA.with_borrow(|v| with_robot(|robot| robot.set_setpoints(v, t).ok()))
        .is_some()
}

/// One setpoint for all motors at the time `t`.
#[no_mangle]
pub extern "C" fn industrial_rig_all_setpoints(value: f64, t: f64) -> bool {
    with_robot(|robot| robot.set_all_setpoints(value, t).ok()).is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_disable(disable: bool) -> bool {
    with_robot(|robot| {
        robot.set_motors_disabled(disable);
        Some(())
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_quirks(on: bool) -> bool {
    with_robot(|robot| robot.set_compiled_quirks(on).then_some(())).is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_mass(body: usize, mass: f64, x: f64, y: f64, z: f64) -> bool {
    with_robot(|robot| {
        robot
            .set_mass_properties(body, mass, Vec3::new(x, y, z))
            .then_some(())
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_gravity(x: f64, y: f64, z: f64) -> bool {
    with_robot(|robot| robot.set_gravity(Vec3::new(x, y, z)).then_some(())).is_some()
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn industrial_rig_base_frame(
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    with_robot(|robot| robot.set_base_frame(pose([x, y, z, w, i, j, k])).ok()).is_some()
}

/// Returns 0 for a refused target and else 1 without convergence, 2 for success, 3 for a small residual and 4 for a small
/// update.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn industrial_rig_pose_tcp(
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
    max_iterations: usize,
) -> u32 {
    let exit = with_robot(|robot| {
        robot
            .set_pose_tcp(pose([x, y, z, w, i, j, k]), max_iterations)
            .ok()
    });
    match exit {
        None => 0,
        Some(AssemblyExit::NotConverged) => 1,
        Some(AssemblyExit::Success) => 2,
        Some(AssemblyExit::AbsTolResidual) => 3,
        Some(_) => 4,
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn industrial_rig_attach(
    body: usize,
    robot_body: usize,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    with_robot(|robot| {
        robot
            .attach_body(body, robot_body, pose([x, y, z, w, i, j, k]))
            .ok()
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_detach(body: usize, fixed: bool) -> bool {
    with_robot(|robot| robot.detach_body(body, fixed).ok()).is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_encoder() -> bool {
    with_robot(|robot| {
        robot.update_encoder();
        Some(())
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_step(dt: f64) -> bool {
    with_robot(|robot| robot.step(dt).ok()).is_some()
}

fn color(r: f32, g: f32, b: f32) -> Option<Color> {
    let valid = [r, g, b].iter().all(|v| (0. ..=1.).contains(v));
    valid.then_some(Color { r, g, b })
}

/// Adds the lines of `Add1dShapes`, or with a radius in m that is not negative the volumes of `Add3dShapes`.
#[no_mangle]
pub extern "C" fn industrial_rig_add_shapes(
    volumes: bool,
    radius: f64,
    r: f32,
    g: f32,
    b: f32,
) -> i32 {
    let done = with_robot(|robot| {
        let color = color(r, g, b)?;
        if robot.visual_shapes().len() + 16 > MAX_SHAPES {
            return None;
        }
        if volumes {
            return robot.add_3d_shapes(radius, color).then_some(());
        }
        robot.add_1d_shapes(color);
        Some(())
    });
    done.map_or(-1, |()| 1)
}

#[no_mangle]
pub extern "C" fn industrial_rig_color(r: f32, g: f32, b: f32) -> bool {
    with_robot(|robot| {
        robot.set_color(color(r, g, b)?);
        Some(())
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn industrial_rig_clear_shapes() -> bool {
    with_robot(|robot| {
        robot.clear_shapes();
        Some(())
    })
    .is_some()
}

/// The visual shapes as a JSON text of the returned size.
#[no_mangle]
pub extern "C" fn industrial_rig_shapes() -> usize {
    publish_text(with_robot(|robot| Some(json_shapes(robot.visual_shapes()))))
}
