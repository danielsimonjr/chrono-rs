//! The markers (ChMarker) and forces (ChForce) of the bodies of the instance's system: ChBody AddMarker, AddForce,
//! RemoveMarker, RemoveForce, RemoveAllMarkers, RemoveAllForces, GetMarkers, GetForces, SearchMarker and SearchForce.
//! `step` moves the markers and applies the forces.
use super::{input_name, DATA, WORLD};
use crate::{
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::{AlignmentFrame, Force, ForceType, Marker, MotionType, ReferenceFrame},
};

fn index(id: Option<usize>) -> i32 {
    id.and_then(|i| i32::try_from(i).ok()).unwrap_or(-1)
}

fn write(values: Vec<f64>) -> usize {
    let len = values.len();
    DATA.with(|data| data.replace(values));
    len
}

fn ids(list: Vec<usize>) -> usize {
    write(list.into_iter().map(|i| i as f64).collect())
}

fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn push_q(out: &mut Vec<f64>, q: Quat) {
    out.extend([q.w, q.x, q.y, q.z]);
}

fn push_motion(out: &mut Vec<f64>, m: crate::kinematics::MovingFrame) {
    push(out, m.frame.position);
    push_q(out, m.frame.rotation);
    for v in [
        m.velocity,
        m.angular_velocity,
        m.acceleration,
        m.angular_acceleration,
    ] {
        push(out, v);
    }
}

/// `ChBody::AddMarker`: a marker at the center of mass of body `body` with the 23 data values: the axis, then for x,
/// y, z and the angle the kind and the four parameters of a law of [Modulation::unpack]. `named` takes the name from
/// the UTF-8 input bytes. The index of the marker, or -1 with the system unchanged for a missing body, a full system,
/// another count, an axis without length, a bad law or a name longer than 4096 bytes.
#[no_mangle]
pub extern "C" fn marker_add(body: usize, named: bool) -> i32 {
    let marker = DATA.with_borrow(|data| {
        let (axis, laws) = data.split_first_chunk::<3>()?;
        let (laws, []) = laws.as_chunks::<5>() else {
            return None;
        };
        let mut marker = Marker::new();
        let ok = laws.len() == 4 && marker.set_motion_axis(Vec3::new(axis[0], axis[1], axis[2]));
        ok.then_some(())?;
        for (k, &[kind, a, b, c, d]) in laws.iter().enumerate() {
            let law = Modulation::unpack(kind, [a, b, c, d])?;
            marker.set_motion_law(k, law).then_some(())?;
        }
        if named {
            input_name(|name| marker.set_name(name).then_some(()))?;
        }
        Some(marker)
    });
    index(marker.and_then(|m| WORLD.with_borrow_mut(|world| world.add_marker(body, m))))
}

/// `ChMarker::SetMotionX` (index 0), `Y` (1), `Z` (2) and `SetMotionAngle` (3) of marker `id`, with a law of
/// [Modulation::unpack]: kind 0 constant `a`, 1 ramp (intercept `a`, slope `b`), 2 sine (amplitude `a`, frequency
/// `b` in Hz, phase `c`, shift `d`), 3 sine step. False for a missing marker, index or kind.
#[no_mangle]
pub extern "C" fn marker_set_law(
    id: usize,
    law: usize,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    let Some(modulation) = Modulation::unpack(kind, [a, b, c, d]) else {
        return false;
    };
    let mut ok = false;
    WORLD.with_borrow_mut(|world| world.edit_marker(id, |m| ok = m.set_motion_law(law, modulation)))
        && ok
}

/// `ChMarker::SetMotionAxis` (body axes) of marker `id`; false for a missing marker or an axis without length.
#[no_mangle]
pub extern "C" fn marker_set_axis(id: usize, x: f64, y: f64, z: f64) -> bool {
    let mut ok = false;
    WORLD.with_borrow_mut(|world| {
        world.edit_marker(id, |m| ok = m.set_motion_axis(Vec3::new(x, y, z)))
    }) && ok
}

/// `ChMarker::SetMotionType` of marker `id`: 0 FUNCTIONS, 1 KEYFRAMED, 2 EXTERNAL. False for a missing marker or
/// kind.
#[no_mangle]
pub extern "C" fn marker_set_motion_type(id: usize, kind: u32) -> bool {
    let motion = match kind {
        0 => MotionType::Functions,
        1 => MotionType::Keyframed,
        2 => MotionType::External,
        _ => return false,
    };
    WORLD.with_borrow_mut(|world| world.edit_marker(id, |m| m.set_motion_type(motion)))
}

/// `ChMarker::ImposeAbsoluteTransform` (`absolute`) or `ImposeRelativeTransform` of marker `id` with the position (m)
/// and quaternion of the seven data values. False with the marker unchanged for a missing marker, a count other than
/// seven or a frame that is not finite.
#[no_mangle]
pub extern "C" fn marker_impose(id: usize, absolute: bool) -> bool {
    let Some(v) = DATA.with_borrow(|data| (data.len() == 7).then(|| data.clone())) else {
        return false;
    };
    let pose = Frame {
        position: Vec3::new(v[0], v[1], v[2]),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    };
    WORLD.with_borrow_mut(|world| world.impose_marker_transform(id, pose, absolute))
}

/// `ChMarker::SetAbsCoordsys`, `SetAbsCoordsysDt` and `SetAbsCoordsysDt2` of marker `id` with the 19 data values
/// position (m), quaternion, velocity, angular velocity, acceleration and angular acceleration, in world axes: the
/// absolute frame until the next update. False for a missing marker, another count or a frame that is not finite.
#[no_mangle]
pub extern "C" fn marker_set_abs_frame(id: usize) -> bool {
    let Some(v) = DATA.with_borrow(|data| (data.len() == 19).then(|| data.clone())) else {
        return false;
    };
    let vec = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let frame = crate::kinematics::MovingFrame {
        frame: Frame {
            position: vec(0),
            rotation: Quat::new(v[3], v[4], v[5], v[6]),
        },
        velocity: vec(7),
        angular_velocity: vec(10),
        acceleration: vec(13),
        angular_acceleration: vec(16),
    };
    WORLD.with_borrow_mut(|world| world.set_marker_abs_frame(id, frame))
}

/// `ChMarker::UpdatedExternalTime(prevtime, mtime)` of marker `id`; false for a missing marker.
#[no_mangle]
pub extern "C" fn marker_external_time(id: usize, prevtime: f64, mtime: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.marker_updated_external_time(id, prevtime, mtime))
}

/// `ChMarker::SetBody`: move marker `id` to body `body`; false for a missing marker or body.
#[no_mangle]
pub extern "C" fn marker_set_body(id: usize, body: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.set_marker_body(id, body))
}

/// Write the body, the motion type, the frame relative to the body and the absolute frame (each position,
/// quaternion, velocity, angular velocity, acceleration and angular acceleration: 19 values; the relative rates in
/// body axes, the absolute ones in world axes), the rest frame (position, quaternion), the axis, the identifier
/// (`ChObj::GetIdentifier`) and the laws of x, y, z and the angle (`GetMotionX`, `Y`, `Z` and `GetMotionAngle`, each
/// as [Modulation::pack]) of marker `id`: return 71, or 0 for a missing or removed marker.
#[no_mangle]
pub extern "C" fn marker_read(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(m) = world.marker(id) else {
            return 0;
        };
        let kind = match m.motion_type() {
            MotionType::Functions => 0.,
            MotionType::Keyframed => 1.,
            MotionType::External => 2.,
        };
        let mut out = vec![m.body() as f64, kind];
        push_motion(&mut out, m.local_frame());
        push_motion(&mut out, m.abs_frame());
        let rest = m.rest_coordsys();
        push(&mut out, rest.position);
        push_q(&mut out, rest.rotation);
        push(&mut out, m.motion_axis());
        out.push(f64::from(m.info().identifier()));
        out.extend(m.motion_laws().iter().flat_map(|law| law.pack()));
        write(out)
    })
}

/// `ChBody::RemoveMarker`; false for a missing or removed marker.
#[no_mangle]
pub extern "C" fn marker_remove(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.remove_marker(id))
}

/// `ChBody::RemoveAllMarkers` of body `body`: the number of markers removed.
#[no_mangle]
pub extern "C" fn markers_remove_all(body: usize) -> usize {
    WORLD.with_borrow_mut(|world| world.remove_all_markers(body))
}

/// `ChBody::GetMarkers`: write the indices of the markers of body `body` and return their number.
#[no_mangle]
pub extern "C" fn marker_ids(body: usize) -> usize {
    ids(WORLD.with_borrow(|world| world.body_markers(body)))
}

/// `ChObj::SetName` of marker `id` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn marker_set_name(id: usize) -> bool {
    input_name(|name| {
        let mut ok = false;
        (WORLD.with_borrow_mut(|world| world.edit_marker(id, |m| ok = m.set_name(name))) && ok)
            .then_some(())
    })
    .is_some()
}

/// `ChBody::SearchMarker` of body `body`, or `ChSystem::SearchMarker` over every body for a negative `body`, with
/// the name in the UTF-8 input bytes: the index of the marker, or -1.
#[no_mangle]
pub extern "C" fn marker_search(body: i32) -> i32 {
    let body = usize::try_from(body).ok();
    index(input_name(|name| {
        WORLD.with_borrow(|world| world.search_marker(name, body))
    }))
}

/// `ChBody::SearchMarker(int id)` of body `body`, or `ChSystem::SearchMarker(int id)` over every body for a negative
/// `body`: the index of the marker with this identifier, or -1.
#[no_mangle]
pub extern "C" fn marker_search_id(identifier: u32, body: i32) -> i32 {
    let body = usize::try_from(body).ok();
    index(WORLD.with_borrow(|world| world.search_marker_id(identifier, body)))
}

fn mode(kind: u32) -> Option<ForceType> {
    match kind {
        0 => Some(ForceType::Force),
        1 => Some(ForceType::Torque),
        _ => None,
    }
}

fn frame(kind: u32) -> Option<ReferenceFrame> {
    match kind {
        0 => Some(ReferenceFrame::Body),
        1 => Some(ReferenceFrame::World),
        _ => None,
    }
}

fn align(kind: u32) -> Option<AlignmentFrame> {
    match kind {
        0 => Some(AlignmentFrame::BodyDir),
        1 => Some(AlignmentFrame::WorldDir),
        _ => None,
    }
}

/// `ChBody::AddForce`: a force on body `body` with mode 0 FORCE or 1 TORQUE and alignment 0 BODY_DIR or 1 WORLD_DIR,
/// in the frame BODY, direction x, magnitude 0. `named` takes the name from the UTF-8 input bytes. The index of the
/// force, or -1 with the system unchanged for a missing body, mode or alignment, a full system or a name longer than
/// 4096 bytes.
#[no_mangle]
pub extern "C" fn force_add(body: usize, kind: u32, alignment: u32, named: bool) -> i32 {
    let (Some(kind), Some(alignment)) = (mode(kind), align(alignment)) else {
        return -1;
    };
    let mut force = Force::new();
    force.set_mode(kind);
    force.set_alignment(alignment);
    if named && input_name(|name| force.set_name(name).then_some(())).is_none() {
        return -1;
    }
    index(WORLD.with_borrow_mut(|world| world.add_force(body, force)))
}

/// `ChForce::SetApplicationPointModulationX` (index 0), `Y` (1), `Z` (2), `SetForceModulationX` (3), `Y` (4), `Z`
/// (5) and `SetMagnitudeModulation` (6) of force `id`, with a law of [Modulation::unpack]. False with the force
/// unchanged for a missing force, index or kind or a state that is not finite.
#[no_mangle]
pub extern "C" fn force_set_law(
    id: usize,
    law: usize,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    let Some(modulation) = Modulation::unpack(kind, [a, b, c, d]) else {
        return false;
    };
    let mut ok = false;
    WORLD.with_borrow_mut(|world| world.edit_force(id, |f| ok = f.set_law(law, modulation))) && ok
}

/// `ChForce::SetApplicationPointAbs` (`world`) or `SetApplicationPointRel` of force `id` (m); false with the force
/// unchanged for a missing force or a point that is not finite.
#[no_mangle]
pub extern "C" fn force_set_point(id: usize, x: f64, y: f64, z: f64, world: bool) -> bool {
    WORLD.with_borrow_mut(|w| w.set_force_point(id, Vec3::new(x, y, z), world))
}

/// `ChForce::SetDirAbs` (`world`) or `SetDirRel` of force `id`; false with the force unchanged for a missing force
/// or a direction without length.
#[no_mangle]
pub extern "C" fn force_set_direction(id: usize, x: f64, y: f64, z: f64, world: bool) -> bool {
    WORLD.with_borrow_mut(|w| w.set_force_direction(id, Vec3::new(x, y, z), world))
}

/// `ChForce::SetForceMagnitude` of force `id` (N, or N m for a torque); false for a missing force or a value that
/// is not finite.
#[no_mangle]
pub extern "C" fn force_set_magnitude(id: usize, magnitude: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_force_magnitude(id, magnitude))
}

/// `ChForce::SetMode` (0 FORCE, 1 TORQUE), `SetFrame` (0 BODY, 1 WORLD) and `SetAlignment` (0 BODY_DIR, 1 WORLD_DIR)
/// of force `id`, chosen by `setting` 0, 1 or 2. False for a missing force, setting or value.
#[no_mangle]
pub extern "C" fn force_set_option(id: usize, setting: u32, value: u32) -> bool {
    WORLD.with_borrow_mut(|world| match setting {
        0 => mode(value).is_some_and(|m| world.edit_force(id, |f| f.set_mode(m))),
        1 => frame(value).is_some_and(|r| world.set_force_frame(id, r)),
        2 => align(value).is_some_and(|a| world.edit_force(id, |f| f.set_alignment(a))),
        _ => false,
    })
}

/// `ChForce::SetBody`: move force `id` to body `body`; false for a missing force or body.
#[no_mangle]
pub extern "C" fn force_set_body(id: usize, body: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.set_force_body(id, body))
}

/// Write of force `id` the body, mode, frame and alignment (as in [force_set_option]), magnitude, rest position (m)
/// and stored direction, then GetApplicationPointAbs, GetApplicationPointRel, GetDirAbs, GetDirRel,
/// GetTotalForceAbs, GetTotalForceRel, GetBodyForceTorque (force in world axes, torque in body axes), GetQf and the
/// seven laws in the order of [force_set_law], each as [Modulation::pack]: return 77, or 0 for a missing or removed force.
#[no_mangle]
pub extern "C" fn force_read(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(f) = world.force(id) else {
            return 0;
        };
        let setup = f.setup();
        let mut out = vec![
            f.body() as f64,
            f64::from(u8::from(setup.mode == ForceType::Torque)),
            f64::from(u8::from(setup.frame == ReferenceFrame::World)),
            f64::from(u8::from(setup.align == AlignmentFrame::WorldDir)),
            setup.magnitude,
        ];
        push(&mut out, setup.rest);
        push(&mut out, setup.direction);
        let s = f.state();
        for v in [
            s.point_abs,
            s.point_rel,
            s.dir_abs,
            s.dir_rel,
            s.total_abs,
            s.total_rel,
            s.body_force,
            s.body_torque,
        ] {
            push(&mut out, v);
        }
        out.extend(s.qf);
        out.extend(f.laws().iter().flat_map(|law| law.pack()));
        write(out)
    })
}

/// `ChBody::RemoveForce`; false for a missing or removed force.
#[no_mangle]
pub extern "C" fn force_remove(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.remove_force(id))
}

/// `ChBody::RemoveAllForces` of body `body`: the number of forces removed.
#[no_mangle]
pub extern "C" fn forces_remove_all(body: usize) -> usize {
    WORLD.with_borrow_mut(|world| world.remove_all_forces(body))
}

/// `ChBody::GetForces`: write the indices of the forces of body `body` and return their number.
#[no_mangle]
pub extern "C" fn force_ids(body: usize) -> usize {
    ids(WORLD.with_borrow(|world| world.body_forces(body)))
}

/// `ChObj::SetName` of force `id` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn force_set_name(id: usize) -> bool {
    input_name(|name| {
        let mut ok = false;
        (WORLD.with_borrow_mut(|world| world.edit_force(id, |f| ok = f.set_name(name))) && ok)
            .then_some(())
    })
    .is_some()
}

/// `ChBody::SearchForce` of body `body` with the name in the UTF-8 input bytes: the index of the force, or -1.
#[no_mangle]
pub extern "C" fn force_search(body: usize) -> i32 {
    index(input_name(|name| {
        WORLD.with_borrow(|world| world.search_force(body, name))
    }))
}
