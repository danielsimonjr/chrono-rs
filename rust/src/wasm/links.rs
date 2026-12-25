//! ChLinkForce, ChLinkLimit and the persistent link, motor and mesh loads.
//! A standalone instance of each term lives in a Wasm instance. World exports
//! act on the instance's rigid-body system. Scalars cross the boundary as
//! arguments. Arrays go through the shared f64 buffer (`mesh_values`) and
//! results come back through `output_buffer`.

use super::{
    geometry::{index, DATA},
    Joint, Vec3, WORLD,
};
use crate::{
    drive::Drive,
    links::{LinkForce, LinkLimit},
    loads::{LinkLoad, Modulation},
    shaft::MotorFunction,
};
use std::cell::RefCell;

thread_local! {
    static FORCE: RefCell<LinkForce> = RefCell::new(LinkForce::new());
    static LIMIT: RefCell<LinkLimit> = RefCell::new(LinkLimit::new());
}

pub(super) fn modulation(kind: f64, a: f64, b: f64, c: f64, d: f64) -> Option<Modulation> {
    Modulation::unpack(kind, [a, b, c, d])
}

fn motor_function(kind: f64, a: f64, b: f64, c: f64, d: f64) -> Option<MotorFunction> {
    MotorFunction::unpack(u8::try_from(index(kind)?).ok()?, [a, b, c, d])
}

pub(super) fn publish(values: &[f64]) -> usize {
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend_from_slice(values);
    });
    values.len()
}

// Field 0 is the active flag (0 or 1), 1 the actuator force, 2 the spring
// coefficient and 3 the damping coefficient.
pub(super) fn force_set(f: &mut LinkForce, field: f64, value: f64) -> bool {
    let Some(field) = index(field) else {
        return false;
    };
    match field {
        0 if value == 0. || value == 1. => {
            f.set_active(value == 1.);
            true
        }
        1 => f.set_actuator_force_torque(value),
        2 => f.set_spring_coefficient(value),
        3 => f.set_damping_coefficient(value),
        _ => false,
    }
}

// Target 0 is the actuator modulation, 1 the spring and 2 the damper.
pub(super) fn force_modulate(f: &mut LinkForce, target: f64, value: Option<Modulation>) -> bool {
    let (Some(target), Some(value)) = (index(target), value) else {
        return false;
    };
    match target {
        0 => f.set_actuator_modulation(value),
        1 => f.set_spring_modulation(value),
        2 => f.set_damper_modulation(value),
        _ => false,
    }
}

// Operations: 0 SetMax, 1 SetMin, 2 SetMaxCushion, 3 SetMinCushion, 4 spring
// coefficient max, 5 min, 6 damping coefficient max, 7 min, 8 active flag,
// 9 penalty flag, 10 lower row active, 11 upper row active. Flags take 0 or 1.
pub(super) fn limit_set(l: &mut LinkLimit, op: f64, value: f64) -> bool {
    let Some(op) = index(op) else {
        return false;
    };
    if (8..=11).contains(&op) {
        if value != 0. && value != 1. {
            return false;
        }
        let on = value == 1.;
        match op {
            8 => l.set_active(on),
            9 => l.set_penalty(on),
            10 => l.set_lower_constraint_active(on),
            _ => l.set_upper_constraint_active(on),
        }
        return true;
    }
    match op {
        0 => l.set_max(value),
        1 => l.set_min(value),
        2 => l.set_max_cushion(value),
        3 => l.set_min_cushion(value),
        4 => l.set_spring_coefficient_max(value),
        5 => l.set_spring_coefficient_min(value),
        6 => l.set_damping_coefficient_max(value),
        7 => l.set_damping_coefficient_min(value),
        _ => false,
    }
}

// Targets: 0 spring max, 1 spring min, 2 damper max, 3 damper min, 4 polar angle max.
pub(super) fn limit_modulate(l: &mut LinkLimit, target: f64, value: Option<Modulation>) -> bool {
    let (Some(target), Some(value)) = (index(target), value) else {
        return false;
    };
    match target {
        0 => l.set_spring_modulation_max(value),
        1 => l.set_spring_modulation_min(value),
        2 => l.set_damper_modulation_max(value),
        3 => l.set_damper_modulation_min(value),
        4 => l.set_polar_angle_modulation_max(value),
        _ => false,
    }
}

/// Replace the standalone term by a new inactive ChLinkForce.
#[no_mangle]
pub extern "C" fn link_force_init() {
    FORCE.set(LinkForce::new());
}

/// See `force_set`. Returns false for any invalid input.
#[no_mangle]
pub extern "C" fn link_force_set(field: f64, value: f64) -> bool {
    FORCE.with_borrow_mut(|f| force_set(f, field, value))
}

/// Kinds are 0 constant, 1 ramp, 2 sine and 3 sine step, as for body loads.
#[no_mangle]
pub extern "C" fn link_force_modulation(
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    FORCE.with_borrow_mut(|f| force_modulate(f, target, modulation(kind, a, b, c, d)))
}

fn force_values(f: &LinkForce, x: f64, x_dt: f64, t: f64) -> usize {
    let values = [
        f.current_actuator_force_torque(x, x_dt, t),
        f.current_spring_coefficient(x, x_dt, t),
        f.current_damping_coefficient(x, x_dt, t),
        f.force_torque(x, x_dt, t),
    ];
    values
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .map_or(0, |v| publish(&v))
}

/// Writes actuator term, spring coefficient, damping coefficient and total.
/// Returns the value count, or zero for a non-finite argument.
#[no_mangle]
pub extern "C" fn link_force_eval(x: f64, x_dt: f64, t: f64) -> usize {
    FORCE.with_borrow(|f| force_values(f, x, x_dt, t))
}

/// Writes the settings of the standalone ChLinkForce: the active flag (0 or 1), the actuator force, the spring and the
/// damping coefficient, then the actuator, spring and damper modulations, each as the five values of
/// `Modulation::pack`. Returns the value count (19).
#[no_mangle]
pub extern "C" fn link_force_state() -> usize {
    FORCE.with_borrow(|f| {
        let mut values = vec![
            f64::from(f.is_active()),
            f.actuator_force_torque(),
            f.spring_coefficient(),
            f.damping_coefficient(),
        ];
        for m in [
            f.actuator_modulation(),
            f.spring_modulation(),
            f.damper_modulation(),
        ] {
            values.extend(m.pack());
        }
        publish(&values)
    })
}

/// Replace the standalone limit by a new inactive ChLinkLimit.
#[no_mangle]
pub extern "C" fn link_limit_init() {
    LIMIT.set(LinkLimit::new());
}

/// See `limit_set`.
#[no_mangle]
pub extern "C" fn link_limit_set(op: f64, value: f64) -> bool {
    LIMIT.with_borrow_mut(|l| limit_set(l, op, value))
}

#[no_mangle]
pub extern "C" fn link_limit_modulation(
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    LIMIT.with_borrow_mut(|l| limit_modulate(l, target, modulation(kind, a, b, c, d)))
}

fn limit_state_values(l: &LinkLimit) -> usize {
    publish(&[
        l.min(),
        l.max(),
        l.min_cushion(),
        l.max_cushion(),
        f64::from(l.is_active()),
        f64::from(l.is_penalty()),
        f64::from(l.lower_constraint_active()),
        f64::from(l.upper_constraint_active()),
    ])
}

/// Writes min, max, min cushion, max cushion, then the four flags (active,
/// penalty, lower row, upper row) as 0 or 1.
#[no_mangle]
pub extern "C" fn link_limit_state() -> usize {
    LIMIT.with_borrow(limit_state_values)
}

/// Writes the coefficients of the standalone ChLinkLimit: spring max, spring min, damping max, damping min, then the
/// spring max, spring min, damper max, damper min and polar angle max modulations, each as the five values of
/// `Modulation::pack`. Returns the value count (29).
#[no_mangle]
pub extern "C" fn link_limit_coefficients() -> usize {
    LIMIT.with_borrow(|l| {
        let mut values = vec![
            l.spring_coefficient_max(),
            l.spring_coefficient_min(),
            l.damping_coefficient_max(),
            l.damping_coefficient_min(),
        ];
        for m in [
            l.spring_modulation_max(),
            l.spring_modulation_min(),
            l.damper_modulation_max(),
            l.damper_modulation_min(),
            l.polar_angle_modulation_max(),
        ] {
            values.extend(m.pack());
        }
        publish(&values)
    })
}

/// Writes violation, cushion force, polar angle maximum and polar force.
/// Returns the value count, or zero for a non-finite argument.
#[no_mangle]
pub extern "C" fn link_limit_eval(x: f64, x_dt: f64, polar: f64) -> usize {
    LIMIT.with_borrow(|l| {
        let values = [
            l.violation(x),
            l.force_torque(x, x_dt),
            l.polar_angle_max(polar),
            l.polar_force(x, x_dt, polar),
        ];
        values
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .map_or(0, |v| publish(&v))
    })
}

// World loads. Each export returns an index, or -1 for rejected input.

fn handle(id: Option<usize>) -> i32 {
    id.and_then(|i| i32::try_from(i).ok()).unwrap_or(-1)
}

/// Add the force and cushion terms of the prismatic joint `joint`.
#[no_mangle]
pub extern "C" fn slide_load_add(joint: usize) -> i32 {
    handle(WORLD.with_borrow_mut(|w| w.add_slide_load(joint, LinkForce::new(), LinkLimit::new())))
}

fn edit_slide(id: usize, edit: impl FnOnce(&mut LinkForce, &mut LinkLimit) -> bool) -> bool {
    WORLD.with_borrow_mut(|w| {
        let Some(&LinkLoad::Slide {
            mut force,
            mut limit,
            ..
        }) = w.link_loads().get(id)
        else {
            return false;
        };
        edit(&mut force, &mut limit) && w.set_slide_load(id, force, limit)
    })
}

/// See `force_set`.
#[no_mangle]
pub extern "C" fn slide_load_force(id: usize, field: f64, value: f64) -> bool {
    edit_slide(id, |f, _| force_set(f, field, value))
}

#[no_mangle]
pub extern "C" fn slide_load_force_modulation(
    id: usize,
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    edit_slide(id, |f, _| {
        force_modulate(f, target, modulation(kind, a, b, c, d))
    })
}

/// See `limit_set`.
#[no_mangle]
pub extern "C" fn slide_load_limit(id: usize, op: f64, value: f64) -> bool {
    edit_slide(id, |_, l| limit_set(l, op, value))
}

#[no_mangle]
pub extern "C" fn slide_load_limit_modulation(
    id: usize,
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    edit_slide(id, |_, l| {
        limit_modulate(l, target, modulation(kind, a, b, c, d))
    })
}

/// Writes the force term followed by the limit state: four force fields
/// (active, actuator, spring, damping) then the eight limit values.
#[no_mangle]
pub extern "C" fn slide_load_state(id: usize) -> usize {
    WORLD.with_borrow(|w| {
        let Some(&LinkLoad::Slide { force, limit, .. }) = w.link_loads().get(id) else {
            return 0;
        };
        limit_state_values(&limit);
        let mut values = vec![
            f64::from(force.is_active()),
            force.actuator_force_torque(),
            force.spring_coefficient(),
            force.damping_coefficient(),
        ];
        DATA.with_borrow(|data| values.extend_from_slice(data));
        publish(&values)
    })
}

/// ChLinkMotorLinearForce along the guide axis through `point`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn motor_force_add(
    guide: usize,
    slider: usize,
    px: f64,
    py: f64,
    pz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> i32 {
    let Some(law) = modulation(kind, a, b, c, d) else {
        return -1;
    };
    handle(WORLD.with_borrow_mut(|w| {
        w.add_linear_motor_force(
            guide,
            slider,
            Vec3::new(px, py, pz),
            Vec3::new(ax, ay, az),
            law,
        )
    }))
}

#[no_mangle]
pub extern "C" fn motor_force_law(id: usize, kind: f64, a: f64, b: f64, c: f64, d: f64) -> bool {
    modulation(kind, a, b, c, d)
        .is_some_and(|law| WORLD.with_borrow_mut(|w| w.set_linear_motor_force(id, law)))
}

/// ChLinkMotorLinearPosition with a free guide. Returns the joint index.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn motor_position_add(
    a: usize,
    b: usize,
    px: f64,
    py: f64,
    pz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    kind: f64,
    p0: f64,
    p1: f64,
    p2: f64,
    p3: f64,
    recovery: f64,
) -> i32 {
    let Some(law) = motor_function(kind, p0, p1, p2, p3) else {
        return -1;
    };
    WORLD.with_borrow_mut(|w| {
        let Some(mut drive) = Drive::linear_position(
            a,
            b,
            Vec3::new(px, py, pz),
            Vec3::new(ax, ay, az),
            law,
            recovery,
            w.bodies(),
        ) else {
            return -1;
        };
        // A ChFunctionSetpoint counts its time from zero: a motor added later takes its first rate over that time.
        drive.set_setpoint_time(w.time());
        w.joints.push(Joint::Drive(drive));
        handle(Some(w.joints.len() - 1))
    })
}

/// ChLinkMotorRotationAngle driven by a ChFunctionSetpoint: a ChLinkLockRevolute
/// at the frame (rotation w, x, y, z) and an angle drive about its Z axis whose
/// command in [-1, 1] times `travel` (radians, below 2 pi) is the angle of B
/// relative to A. Returns the joint index of the drive, the hinge is the one
/// before it, or -1 with the world unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn motor_angle_setpoint_add(
    a: usize,
    b: usize,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    travel: f64,
) -> i32 {
    // Frame::new normalizes, which would turn a zero or NaN rotation into a
    // valid one: refuse it before.
    let rotation = crate::math::Quat::new(qw, qx, qy, qz);
    if !rotation.is_finite() || !rotation.norm().is_normal() {
        return -1;
    }
    WORLD.with_borrow_mut(|w| {
        let frame = crate::math::Frame::new(Vec3::new(px, py, pz), rotation);
        let axis = frame.rotation.normalized().rotate(Vec3::Z);
        let (Some(hinge), Some(mut drive)) = (
            Joint::lock_revolute(a, b, frame, w.bodies()),
            Drive::angular_steering(a, b, axis, travel, w.bodies()),
        ) else {
            return -1;
        };
        // A ChFunctionSetpoint counts its time from zero: a motor added later takes its first rate over that time.
        drive.set_setpoint_time(w.time());
        w.joints.extend([hinge, Joint::Drive(drive)]);
        handle(Some(w.joints.len() - 1))
    })
}

/// Command a linear position motor added with a setpoint law (metres).
#[no_mangle]
pub extern "C" fn motor_position_setpoint(id: usize, value: f64) -> bool {
    WORLD.with_borrow_mut(|w| match w.joints.get_mut(id) {
        Some(Joint::Drive(drive)) => drive.set_position_setpoint(value),
        _ => false,
    })
}

/// Command an angle motor added with a setpoint law with the angle in radians (`Drive::set_angle_setpoint`).
#[no_mangle]
pub extern "C" fn motor_angle_setpoint(id: usize, angle: f64) -> bool {
    WORLD.with_borrow_mut(|w| match w.joints.get_mut(id) {
        Some(Joint::Drive(drive)) => drive.set_angle_setpoint(angle),
        _ => false,
    })
}

/// Write the state of the ChFunctionSetpoint of a drive (`Drive::setpoint`) to the shared buffer: value, rate, seconds
/// since the last command, 1 when it stepped and then the value of the last Update (else 0 and 0). Returns 5, or 0 for
/// another joint.
#[no_mangle]
pub extern "C" fn drive_setpoint_state(id: usize) -> usize {
    let state = WORLD.with_borrow(|w| match w.joints.get(id) {
        Some(Joint::Drive(drive)) => drive.setpoint(),
        _ => None,
    });
    let Some(s) = state else {
        return 0;
    };
    let stepped = f64::from(u8::from(s.updated.is_some()));
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([s.value, s.rate, s.since(), stepped, s.updated.unwrap_or(0.)]);
    });
    5
}

/// Load the residual of the last Update (see `Drive::set_stale_residual`).
#[no_mangle]
pub extern "C" fn drive_stale_residual(id: usize, enabled: u32) -> bool {
    WORLD.with_borrow_mut(|w| match (w.joints.get_mut(id), enabled) {
        (Some(Joint::Drive(drive)), 0 | 1) => drive.set_stale_residual(enabled == 1),
        _ => false,
    })
}

/// The mesh in the shared buffer: the vertex count, the triangle count, then 3 coordinates per vertex and 3 indices per
/// triangle.
pub(super) fn read_body_mesh() -> Option<(Vec<Vec3>, Vec<[usize; 3]>)> {
    DATA.with_borrow(|data| {
        // A product of a count from the caller can overflow in 32 bits.
        let (&[nv, nt], rest) = data.split_first_chunk()?;
        let (vertices, triangles) = rest.split_at_checked(index(nv)?.checked_mul(3)?)?;
        if index(nt)?.checked_mul(3)? != triangles.len() {
            return None;
        }
        let vertices: Vec<Vec3> = vertices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Vec3::new(c[0], c[1], c[2]))
            .collect();
        let triangles = triangles
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Some([index(c[0])?, index(c[1])?, index(c[2])?]))
            .collect::<Option<Vec<_>>>()?;
        Some((vertices, triangles))
    })
}

/// Attach the mesh in the shared buffer to a body (ChLoadBodyMesh). The buffer
/// holds the vertex count, the triangle count, then 3 coordinates per vertex and
/// 3 indices per triangle.
#[no_mangle]
pub extern "C" fn body_mesh_add(body: usize) -> i32 {
    let Some((vertices, triangles)) = read_body_mesh() else {
        return -1;
    };
    handle(WORLD.with_borrow_mut(|w| w.add_body_mesh(body, vertices, triangles)))
}

/// Writes vertex positions then vertex velocities (world axes), 3 values each.
#[no_mangle]
pub extern "C" fn body_mesh_state(id: usize) -> usize {
    WORLD.with_borrow(|w| {
        let Some((positions, velocities)) = w.mesh_state(id) else {
            return 0;
        };
        let values: Vec<f64> = positions
            .iter()
            .chain(&velocities)
            .flat_map(|v| [v.x, v.y, v.z])
            .collect();
        publish(&values)
    })
}

/// Reads `n` force triples then `n` vertex indices from the shared buffer.
#[no_mangle]
pub extern "C" fn body_mesh_forces(id: usize, n: usize) -> bool {
    let parsed = DATA.with_borrow(|data| {
        if n.checked_mul(4)? != data.len() {
            return None;
        }
        let forces: Vec<Vec3> = data[..3 * n]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Vec3::new(c[0], c[1], c[2]))
            .collect();
        let indices = data[3 * n..]
            .iter()
            .map(|&i| index(i))
            .collect::<Option<Vec<_>>>()?;
        Some((forces, indices))
    });
    let Some((forces, indices)) = parsed else {
        return false;
    };
    WORLD.with_borrow_mut(|w| w.set_mesh_forces(id, &forces, &indices))
}

/// Writes the triangle indices of a mesh load, 3 values per triangle.
#[no_mangle]
pub extern "C" fn body_mesh_triangles(id: usize) -> usize {
    WORLD.with_borrow(|w| {
        let Some(LinkLoad::Mesh { triangles, .. }) = w.link_loads().get(id) else {
            return 0;
        };
        let values: Vec<f64> = triangles.iter().flatten().map(|&i| i as f64).collect();
        publish(&values)
    })
}
