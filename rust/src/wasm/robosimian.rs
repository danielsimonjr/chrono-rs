//! `RoboSimian` exports. Part rows have 17 values (mass, reference position
//! and rotation, center of mass, world inertia xx yy zz xy xz yz) and link
//! rows 10 (kind 0 lock, 2 speed motor, 3 angle motor; body 1, body 2;
//! frame position and rotation). The driver input array holds the start,
//! cycle and stop tables separated by NUL bytes, at most [`MAX_TABLES`]
//! bytes and [`MAX_LINES`] lines; an empty start or stop field means that
//! the table does not exist.
//! An update returns the phase, the old and new phase of a change (-1
//! without one) and the value, first and second derivative of the 32 motor
//! functions, eight per limb.
use super::geometry::{DATA, INPUT};
use crate::{
    math::{Quat, Vec3},
    robot::{
        robosimian::{
            default_contact_material, ActuationMode, JointKind, Limb, NscComposite, RoboSimian,
            MOTORS,
        },
        Phase, RobotActuation,
    },
};
use std::cell::RefCell;

thread_local! {
    static ROBOT: RefCell<Option<RoboSimian>> = const { RefCell::new(None) };
}

/// Largest table text of one driver in bytes. The largest RoboSimian data
/// set, sculling with `sculling_cycle2.txt`, takes 12.2 MB.
pub const MAX_TABLES: usize = 16 << 20;
/// Largest number of table lines of one driver. The sculling data set has
/// 33899. The parsed tables take 264 bytes per line, and an update copies
/// them once, so 65536 lines take 35 MB besides the text.
pub const MAX_LINES: usize = 1 << 16;

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn robosimian_init(
    has_sled: bool,
    angle_mode: bool,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    let mode = if angle_mode {
        ActuationMode::Angle
    } else {
        ActuationMode::Speed
    };
    let Ok(robot) = RoboSimian::new(Vec3::new(x, y, z), Quat::new(w, i, j, k), has_sled, mode)
    else {
        return false;
    };
    ROBOT.with(|state| state.replace(Some(robot)));
    true
}

fn with_robot<T>(f: impl FnOnce(&mut RoboSimian) -> Option<T>) -> Option<T> {
    ROBOT.with_borrow_mut(|state| state.as_mut().and_then(f))
}

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn robosimian_parts() -> usize {
    with_robot(|robot| {
        Some(output(robot.parts().iter().flat_map(|part| {
            let (p, q, c) = (part.reference.position, part.reference.rotation, part.com);
            [part.mass, p.x, p.y, p.z, q.w, q.x, q.y, q.z, c.x, c.y, c.z]
                .into_iter()
                .chain(part.inertia)
        })))
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn robosimian_links() -> usize {
    with_robot(|robot| {
        Some(output(robot.joints().iter().flat_map(|joint| {
            let (p, q) = (joint.frame.position, joint.frame.rotation);
            let kind = match joint.kind {
                JointKind::Lock => 0.,
                JointKind::SpeedMotor => 2.,
                JointKind::AngleMotor => 3.,
            };
            [
                kind,
                joint.first as f64,
                joint.second as f64,
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
            ]
        })))
    })
    .unwrap_or(0)
}

/// Robot mass, then the four limb masses in `LimbID` order.
#[no_mangle]
pub extern "C" fn robosimian_masses() -> usize {
    with_robot(|robot| {
        Some(output(
            [robot.mass()]
                .into_iter()
                .chain(Limb::ALL.map(|l| robot.limb_mass(l))),
        ))
    })
    .unwrap_or(0)
}

/// Attaches a driver of 32 motors from the tables of the input array, with
/// the `Pose` and `Hold` durations in seconds, in driving mode when
/// `driving` is true.
#[no_mangle]
pub extern "C" fn robosimian_driver(repeat: bool, driving: bool, pose: f64, hold: f64) -> bool {
    let Some(mut driver) = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TABLES || bytes.iter().filter(|&&b| b == b'\n').count() > MAX_LINES {
            return None;
        }
        let text = std::str::from_utf8(bytes).ok()?;
        let mut fields = text.split('\0');
        let (start, cycle, stop) = (fields.next()?, fields.next()?, fields.next()?);
        if fields.next().is_some() {
            return None;
        }
        RobotActuation::new(
            MOTORS,
            (!start.is_empty()).then_some(start),
            cycle,
            (!stop.is_empty()).then_some(stop),
            repeat,
        )
        .ok()
    }) else {
        return false;
    };
    driver.set_driving_mode(driving);
    driver.set_time_offsets(pose, hold)
        && with_robot(|robot| robot.set_driver(driver).ok()).is_some()
}

#[no_mangle]
pub extern "C" fn robosimian_phase(phase: usize) -> bool {
    Phase::from_index(phase)
        .is_some_and(|phase| with_robot(|robot| robot.set_phase(phase).then_some(())).is_some())
}

#[no_mangle]
pub extern "C" fn robosimian_driving_mode(driven: bool) -> bool {
    with_robot(|robot| robot.set_driving_mode(driven).then_some(())).is_some()
}

#[no_mangle]
pub extern "C" fn robosimian_quirks(quirks: bool) -> bool {
    with_robot(|robot| {
        robot.set_compiled_quirks(quirks);
        Some(())
    })
    .is_some()
}

/// `RS_Limb::Activate(motor_name, time, val)` for motor 0 to 7 of limb 0 to 3.
#[no_mangle]
pub extern "C" fn robosimian_activate(limb: usize, motor: usize, time: f64, value: f64) -> bool {
    with_robot(|robot| {
        robot
            .activate(Limb::from_index(limb)?, motor, time, value)
            .ok()
    })
    .is_some()
}

/// The driver part of `DoStepDynamics` at `time` for a step of `step` seconds.
#[no_mangle]
pub extern "C" fn robosimian_update(time: f64, step: f64) -> usize {
    with_robot(|robot| {
        let change = robot.update_actuation(time, step).ok()?;
        let phase = robot.driver()?.phase().index() as f64;
        let (old, new) = change.map_or((-1., -1.), |(a, b)| (a.index() as f64, b.index() as f64));
        Some(output(
            [phase, old, new]
                .into_iter()
                .chain(robot.motor_functions().into_iter().flatten()),
        ))
    })
    .unwrap_or(0)
}

/// Motor functions without a driver update: value, first and second
/// derivative of the 32 motors.
#[no_mangle]
pub extern "C" fn robosimian_motors() -> usize {
    with_robot(|robot| Some(output(robot.motor_functions().into_iter().flatten()))).unwrap_or(0)
}

/// `GetMotorAngles` of the four limbs in rad (32 values, eight per limb in
/// `LimbID` order), then `GetMotorOmegas` in rad/s (32 values).
#[no_mangle]
pub extern "C" fn robosimian_motor_angles() -> usize {
    with_robot(|robot| {
        let omegas = Limb::ALL.map(|limb| robot.motor_omegas(limb));
        let omegas: Vec<[f64; 8]> = omegas.into_iter().collect::<Option<_>>()?;
        Some(output(
            Limb::ALL
                .into_iter()
                .flat_map(|limb| robot.motor_angles(limb))
                .chain(omegas.into_iter().flatten()),
        ))
    })
    .unwrap_or(0)
}

/// `DoStepDynamics(step)`: the driver update, the motor functions and one
/// step of the robot system.
#[no_mangle]
pub extern "C" fn robosimian_step(step: f64) -> bool {
    with_robot(|robot| robot.step(step).ok()).is_some()
}

/// `SetFixed` on the chassis.
#[no_mangle]
pub extern "C" fn robosimian_fixed(fixed: bool) -> bool {
    with_robot(|robot| {
        robot.set_chassis_fixed(fixed);
        Some(())
    })
    .is_some()
}

/// `Translate`: moves every body of the robot by (x, y, z) in m.
#[no_mangle]
pub extern "C" fn robosimian_translate(x: f64, y: f64, z: f64) -> bool {
    with_robot(|robot| robot.translate(Vec3::new(x, y, z)).then_some(())).is_some()
}

/// Gravity of the robot system in m/s^2.
#[no_mangle]
pub extern "C" fn robosimian_gravity(x: f64, y: f64, z: f64) -> bool {
    with_robot(|robot| robot.set_gravity(Vec3::new(x, y, z)).then_some(())).is_some()
}

/// Time, then per body the reference position and rotation, the center of
/// mass, its velocity and the angular velocity in world axes (16 values).
#[no_mangle]
pub extern "C" fn robosimian_state() -> usize {
    with_robot(|robot| {
        let bodies = robot.system().bodies();
        Some(output([robot.time()].into_iter().chain(
            bodies.iter().flat_map(|b| {
                let r = b.collision_frame();
                let (p, q, c, v, w) = (
                    r.position,
                    r.rotation,
                    b.position,
                    b.velocity,
                    b.angular_velocity,
                );
                [
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, c.x, c.y, c.z, v.x, v.y, v.z, w.x, w.y, w.z,
                ]
            }),
        )))
    })
    .unwrap_or(0)
}

/// `SetFrictionCoefficients(sled, wheel)`.
#[no_mangle]
pub extern "C" fn robosimian_friction(sled: f32, wheel: f32) -> bool {
    with_robot(|robot| robot.set_friction_coefficients(sled, wheel).then_some(())).is_some()
}

/// The NSC composite override for bodies `a` and `b` (-1 for a body outside
/// the robot). The data array holds the 11 composite fields in the order of
/// `NscComposite`; the output is the change flag and the 11 fields after
/// the override.
#[no_mangle]
pub extern "C" fn robosimian_contact(a: i32, b: i32) -> usize {
    let body = |id: i32| usize::try_from(id).ok();
    let Some(fields) = DATA.with_borrow(|v| <[f64; 11]>::try_from(v.as_slice()).ok()) else {
        return 0;
    };
    let [f0, f1, f2, f3, f4, f5, f6, f7, f8, f9, f10] = fields.map(|v| v as f32);
    let mut c = NscComposite {
        static_friction: f0,
        sliding_friction: f1,
        rolling_friction: f2,
        spinning_friction: f3,
        restitution: f4,
        cohesion: f5,
        dampingf: f6,
        compliance: f7,
        compliance_t: f8,
        compliance_roll: f9,
        compliance_spin: f10,
    };
    if (a < -1 || b < -1)
        || ![f0, f1, f2, f3, f4, f5, f6, f7, f8, f9, f10]
            .iter()
            .all(|v| v.is_finite())
    {
        return 0;
    }
    with_robot(|robot| {
        let changed = robot.override_contact(body(a), body(b), &mut c);
        Some(output([
            f64::from(u8::from(changed)),
            c.static_friction.into(),
            c.sliding_friction.into(),
            c.rolling_friction.into(),
            c.spinning_friction.into(),
            c.restitution.into(),
            c.cohesion.into(),
            c.dampingf.into(),
            c.compliance.into(),
            c.compliance_t.into(),
            c.compliance_roll.into(),
            c.compliance_spin.into(),
        ]))
    })
    .unwrap_or(0)
}

/// `DefaultContactMaterial`: friction, restitution and, for SMC, Young's
/// modulus, Poisson ratio, kn, gn, kt and gt.
#[no_mangle]
pub extern "C" fn robosimian_default_material(smc: bool) -> usize {
    let m = default_contact_material();
    let all = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt];
    output(all[..if smc { 8 } else { 2 }].iter().map(|&v| f64::from(v)))
}
