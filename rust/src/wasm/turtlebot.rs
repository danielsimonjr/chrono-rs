//! `TurtleBot` exports. The input array holds the eight OBJ meshes separated by
//! NUL bytes in the order of `robot::turtlebot::Meshes`. Part rows have 17
//! values, link rows 10 and a state row 26.
use super::{
    geometry::{DATA, INPUT},
    robot_shapes::{contact_material, publish_pairs, publish_text},
};
use crate::{
    math::{Quat, Vec3},
    robot::{
        shapes::json_shapes,
        turtlebot::{Meshes, Turtlebot, Wheel},
    },
};
use std::cell::RefCell;

thread_local! {
    static ROBOT: RefCell<Option<Turtlebot>> = const { RefCell::new(None) };
}

fn wheel(index: usize) -> Option<Wheel> {
    [Wheel::Left, Wheel::Right].get(index).copied()
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn turtlebot_init(
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
    gravity_z: f64,
) -> bool {
    let Some(robot) = INPUT.with_borrow(|bytes| {
        // The eight meshes of the robot take 1.6 MB; 8 MiB bounds the parse.
        if bytes.len() > 8 << 20 {
            return None;
        }
        let text = std::str::from_utf8(bytes).ok()?;
        let parts: Vec<&str> = text.split('\0').collect();
        let [chassis, active_wheel, passive_wheel, rod_short, rod_long, plate_1, plate_2, plate_3] =
            parts.as_slice()
        else {
            return None;
        };
        let meshes = Meshes {
            chassis,
            active_wheel,
            passive_wheel,
            rod_short,
            rod_long,
            plate_1,
            plate_2,
            plate_3,
        };
        Turtlebot::new(
            &meshes,
            Vec3::new(x, y, z),
            Quat::new(w, i, j, k),
            Vec3::new(0., 0., gravity_z),
        )
        .ok()
    }) else {
        return false;
    };
    ROBOT.with(|state| state.replace(Some(robot)));
    true
}

fn frame_values(out: &mut Vec<f64>, p: Vec3, q: Quat) {
    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

#[no_mangle]
pub extern "C" fn turtlebot_parts() -> usize {
    ROBOT.with_borrow(|state| {
        let Some(robot) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for index in 0..robot.body_count() {
                let Some(part) = robot.part(index) else {
                    return 0;
                };
                out.push(part.mass);
                frame_values(out, part.reference.position, part.reference.rotation);
                out.extend([part.com.x, part.com.y, part.com.z]);
                out.extend(part.inertia);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn turtlebot_links() -> usize {
    ROBOT.with_borrow(|state| {
        let Some(robot) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for link in robot.links() {
                out.extend([
                    link.kind as usize as f64,
                    link.first as f64,
                    link.second as f64,
                ]);
                frame_values(out, link.frame.position, link.frame.rotation);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn turtlebot_motor(speed: f64, side: usize) -> bool {
    ROBOT.with_borrow_mut(|state| {
        let (Some(robot), Some(wheel)) = (state.as_mut(), wheel(side)) else {
            return false;
        };
        robot.set_motor_speed(speed, wheel)
    })
}

#[no_mangle]
pub extern "C" fn turtlebot_sweeps(sweeps: u32) -> bool {
    ROBOT.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|robot| robot.set_solver_sweeps(sweeps as usize))
    })
}

#[no_mangle]
pub extern "C" fn turtlebot_step(dt: f64) -> usize {
    ROBOT.with_borrow_mut(|state| {
        let Some(robot) = state.as_mut() else {
            return 0;
        };
        if robot.step(dt).is_err() {
            return 0;
        }
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(robot.time());
            for side in [Wheel::Left, Wheel::Right] {
                let (v, w) = (robot.wheel_speed(side), robot.wheel_angular_velocity(side));
                out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            }
            let frame = robot.chassis_frame();
            frame_values(out, frame.position, frame.rotation);
            let (v, w) = robot.chassis_velocity();
            out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            out.len()
        })
    })
}

fn with<T>(run: impl FnOnce(&mut Turtlebot) -> T) -> Option<T> {
    ROBOT.with_borrow_mut(|state| state.as_mut().map(run))
}

/// Shapes of the parts as JSON text in the byte buffer: 0 visual, 1 collision. Returns its size.
#[no_mangle]
pub extern "C" fn turtlebot_text(what: u32) -> usize {
    let shapes = with(|robot| match what {
        0 => Some(robot.visual_shapes()),
        1 => Some(robot.collision_shapes()),
        _ => None,
    });
    publish_text(shapes.flatten().map(|s| json_shapes(&s)))
}

/// Family, family mask and collision flag of every part.
#[no_mangle]
pub extern "C" fn turtlebot_filters() -> usize {
    let rows = with(|robot| {
        (0..robot.body_count())
            .filter_map(|i| robot.collision_filter(i))
            .flat_map(|(family, mask, on)| {
                [f64::from(family), f64::from(mask), f64::from(u8::from(on))]
            })
            .collect::<Vec<_>>()
    });
    let Some(rows) = rows else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        *out = rows;
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn turtlebot_enable_collision(part: usize, state: bool) -> bool {
    with(|robot| robot.enable_collision(part, state)).unwrap_or(false)
}

#[no_mangle]
pub extern "C" fn turtlebot_translate(part: usize, x: f64, y: f64, z: f64) -> bool {
    with(|robot| robot.translate(part, Vec3::new(x, y, z))).unwrap_or(false)
}

#[no_mangle]
pub extern "C" fn turtlebot_floor(height: f64, friction: f64, restitution: f64) -> bool {
    with(|robot| robot.add_floor(height, contact_material(friction, restitution))).unwrap_or(false)
}

/// Contacts of each body pair, see `publish_pairs`. -1 without a robot or after a failure.
#[no_mangle]
pub extern "C" fn turtlebot_contacts() -> i32 {
    publish_pairs(with(Turtlebot::contacts).flatten())
}
